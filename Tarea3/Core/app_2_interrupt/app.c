/* Etapa UART por interrupciones: cada byte llega en segundo plano y se arma una línea de comando. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"
#include "cmd_parser.h"
#include "commands.h"

#define TX_TIMEOUT_MS   100U
#define RX_RING_SIZE    64U     /* Potencia de dos para volver al inicio del buffer mediante una máscara. */
#define LINE_MAX_LEN    63U     /* Máximo de caracteres antes del terminador de cadena. */

static UART_HandleTypeDef huart2;
static uint8_t rx_byte;                     /* La HAL coloca aquí el último byte recibido. */
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head = 0U;      /* La interrupción avanza esta posición al guardar datos. */
static volatile uint16_t rx_tail = 0U;      /* El ciclo principal avanza esta posición al consumirlos. */
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static char line[LINE_MAX_LEN + 1U];
static uint16_t line_len = 0U;
static bool line_too_long = false;

static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_text(const char *text);
static void rx_ring_put(uint8_t byte_to_put);
static bool rx_ring_get(uint8_t *byte_to_get);
static void line_add_byte(uint8_t new_byte);
static void line_execute(void);

/* Prepara USART2, muestra el mensaje inicial y deja solicitada la primera recepción. */
void app_init(void)
{
    uart2_init();
    uart2_send_text("\r\nStage 2: line assembly.\r\n> ");
    uart2_start_rx();
}

/* Vacía los bytes guardados por la interrupción y los usa para formar comandos completos. */
void app_loop(void)
{
    static uint32_t reported_errors = 0U;
    uint8_t byte_aux;
    char msg[64];

    /* Cada byte se interpreta como parte de la línea que escribe el usuario. */
    while (rx_ring_get(&byte_aux)) {
        line_add_byte(byte_aux);
    }

    /* Los errores se detectan en la interrupción, pero se muestran fuera de ella. */
    if (rx_error_count != reported_errors) {
        reported_errors = rx_error_count;
        (void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
                       (unsigned long)rx_last_error);
        uart2_send_text(msg);
    }
}

/* Estas funciones se ejecutan automáticamente cuando USART2 tiene un evento. */

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_ring_put(rx_byte);
        uart2_start_rx();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);
        rx_error_count++;
        uart2_start_rx();
    }
}

/* Funciones internas que organizan la configuración y el manejo de los buffers. */

static void uart2_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* Activamos el reloj de USART2 y el del puerto que contiene sus pines. */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA2 transmite y PA3 recibe; AF7 conecta ambos pines con USART2. */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* La comunicación usa 115200 baudios, 8 bits, sin paridad, un bit de parada y sin control de flujo. */
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200U;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }

    /* NVIC permite atender la llegada de bytes con prioridad mayor que el parpadeo. */
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

static void uart2_start_rx(void)
{
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
}

static void uart2_send_text(const char *text)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
                            (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

static void rx_ring_put(uint8_t byte_to_put)
{
    uint16_t next = (uint16_t)((rx_head + 1U) & (RX_RING_SIZE - 1U));

    if (next != rx_tail) {
        rx_ring[rx_head] = byte_to_put;
        rx_head = next;
    }
}

static bool rx_ring_get(uint8_t *byte_to_get)
{
    if (rx_tail == rx_head) {
        return false;
    }
    *byte_to_get = rx_ring[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) & (RX_RING_SIZE - 1U));
    return true;
}

/* Agrega el byte a la línea actual y lo devuelve al monitor para que el usuario vea lo que escribió. */
static void line_add_byte(uint8_t new_byte)
{
    static uint8_t previous_byte = 0U;

    if ((new_byte == '\n') && (previous_byte == '\r')) {
        previous_byte = new_byte;
        return;
    }
    previous_byte = new_byte;

    if ((new_byte == '\r') || (new_byte == '\n')) {
        uart2_send_text("\r\n");
        line_execute();
        uart2_send_text("> ");
    } else if (line_len < LINE_MAX_LEN) {
        line[line_len] = (char)new_byte;
        line_len++;
        (void)HAL_UART_Transmit(&huart2, &new_byte, 1U, TX_TIMEOUT_MS);
    } else {
        /* Seguimos leyendo para mantener sincronía, pero esta orden ya no será válida. */
        line_too_long = true;
    }
}

/* Convierte la línea terminada en una cadena, la analiza y ejecuta el comando correspondiente. */
static void line_execute(void)
{
    cmd_t cmd;
    char reply[96];

    if (line_too_long) {
        uart2_send_text("error: line too long\r\n");
    } else {
        line[line_len] = '\0';
        if (cmd_parse(line, &cmd)) {
            commands_execute(&cmd, reply, sizeof reply);
            uart2_send_text(reply);
            uart2_send_text("\r\n");
        }
    }
    line_len = 0U;
    line_too_long = false;
}
