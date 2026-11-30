/* Aplicación principal: recibe datos por DMA usando dos buffers, interpreta comandos y responde por UART. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"
#include "cmd_parser.h"
#include "commands.h"
#include "pwm.h"

#define RX_BLOCK_SIZE   32U     /* DMA termina la recepción al llenar estos 32 bytes o al detectar inactividad. */
#define TX_BUF_SIZE     256U    /* Máximo de bytes que se agrupan antes de iniciar una transmisión DMA. */
#define LINE_MAX_LEN    63U     /* Máxima cantidad de caracteres aceptados antes del terminador de cadena. */

typedef struct {
    uint8_t data[RX_BLOCK_SIZE];    /* DMA deposita aquí los bytes que llegan por UART. */
    volatile uint16_t size;         /* Número de bytes válidos cuando ready está activo. */
    volatile bool ready;            /* Indica que el ciclo principal puede procesar este bloque. */
} rx_block_t;

static UART_HandleTypeDef huart2;           /* Estructura HAL con la configuración, registros y estado de USART2. */
static DMA_HandleTypeDef hdma_usart2_rx;    /* Canal que mueve datos desde USART2 hacia la memoria. */
static DMA_HandleTypeDef hdma_usart2_tx;    /* Canal que mueve datos desde la memoria hacia USART2. */
static rx_block_t rx_block[2];              /* Un bloque se procesa mientras DMA puede llenar el otro. */
static volatile uint8_t rx_dma_index = 0U;  /* Índice del bloque que DMA está llenando actualmente. */
static volatile bool rx_paused = false;     /* Se activa si ambos bloques quedaron pendientes de procesar. */
static volatile uint32_t rx_pause_count = 0U;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static uint8_t tx_fill[TX_BUF_SIZE];        /* Respuestas pendientes de enviar cuando el DMA de transmisión quede libre. */
static uint16_t tx_fill_len = 0U;
static uint8_t tx_dma_buf[TX_BUF_SIZE];     /* Buffer que DMA lee mientras transmite; no debe cambiar durante el envío. */
static volatile bool tx_busy = false;       /* Evita iniciar una segunda transmisión mientras la primera sigue activa. */

static char line[LINE_MAX_LEN + 1U];
static uint16_t line_len = 0U;
static bool line_too_long = false;

static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_bytes(const uint8_t *data, uint16_t length);
static void uart2_send_text(const char *text);
static void uart2_flush(void);
static void line_add_byte(uint8_t new_byte);
static void line_execute(void);

/* Se ejecuta una vez al arrancar. Prepara UART, PWM y DMA antes de comenzar a recibir datos. */
void app_init(void)
{
    /* La UART debe estar lista antes de escribir el mensaje inicial o configurar sus canales DMA. */
    uart2_init();
    pwm_init();                                /* La salida PWM inicia apagada, con ciclo útil de 0 %. */
    uart2_send_text("\r\nStage 4: ping-pong reception.\r\n> ");
    uart2_start_rx();
}

/* El ciclo principal procesa bloques completos sin bloquear la llegada de nuevos datos. */
void app_loop(void)
{
    static uint8_t read_index = 0U;
    static uint32_t reported_errors = 0U;
    static uint32_t reported_pauses = 0U;
    char msg[64];

    /* La interrupción solo marca el bloque como listo. Aquí se procesa byte a byte,
       fuera de la interrupción, para no retrasar la llegada de nuevos datos. */
    if (rx_block[read_index].ready) {
        bool restart_aux;

        for (uint16_t i = 0U; i < rx_block[read_index].size; i++) {
            line_add_byte(rx_block[read_index].data[i]);
        }

        /* Protegemos este cambio breve para que la interrupción no reutilice el bloque a medias. */
        __disable_irq();
        rx_block[read_index].ready = false;
        restart_aux = rx_paused;
        rx_paused = false;
        __enable_irq();

        if (restart_aux) {
            rx_dma_index = read_index;
            uart2_start_rx();
        }
        /* Alternamos entre los dos buffers: 0, 1, 0, 1. */
        read_index = (uint8_t)(1U - read_index);
    }

    /* Los errores y pausas se cuentan en interrupciones y se muestran aquí de forma segura. */
    if (rx_error_count != reported_errors) {
        reported_errors = rx_error_count;
        (void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
                       (unsigned long)rx_last_error);
        uart2_send_text(msg);
    }
    if (rx_pause_count != reported_pauses) {
        reported_pauses = rx_pause_count;
        uart2_send_text("\r\n[reception paused: both blocks busy, data lost]\r\n");
    }

    /* Si la transmisión está libre, enviamos las respuestas acumuladas. */
    uart2_flush();
}

/* Las siguientes funciones son llamadas por el hardware cuando ocurren eventos de UART o DMA. */

/* USART2 avisa aquí cuando detecta línea inactiva, recepción completa o un error. */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* DMA1 Stream5 informa que el buffer de recepción terminó o que ocurrió un error. */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* DMA1 Stream6 informa que la transmisión de una respuesta ya terminó. */
void DMA1_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* La HAL llama esta función durante la inicialización para preparar relojes, pines, DMA e interrupciones de USART2. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != USART2) {
        return;
    }

    /* Activamos todos los periféricos que participarán en la comunicación. */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* PA2 transmite y PA3 recibe; AF7 conecta ambos pines internamente a USART2.
       Sin AF7 seguirían siendo GPIO normales y USART2 no tendría acceso físico a ellos. */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Stream5 y canal4 corresponden a USART2_RX. DMA mantiene fija la dirección
       del registro UART y avanza una posición de memoria por cada byte recibido. */
    hdma_usart2_rx.Instance                 = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode                = DMA_NORMAL;
    hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
        Error_Handler();
    }
    /* Vinculamos el DMA al manejador UART para que la HAL pueda usar ambos juntos. */
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

    /* Stream6 y canal4 corresponden a USART2_TX: la memoria avanza por el mensaje,
       mientras la dirección del registro de datos UART permanece fija. */
    hdma_usart2_tx.Instance                 = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode                = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;
    hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);

    /* Registramos en NVIC las interrupciones de los dos streams y de USART2. */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* La HAL ejecuta esta función al terminar un bloque por inactividad o por llenarse.
   IDLE permite procesar comandos cortos sin esperar a completar los 32 bytes. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((huart->Instance == USART2) &&
        (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) {
        uint8_t filled_index = rx_dma_index;
        uint8_t other_index = (uint8_t)(1U - filled_index);

        rx_block[filled_index].size = Size;
        rx_block[filled_index].ready = true;
        if (!rx_block[other_index].ready) {
            rx_dma_index = other_index;
            uart2_start_rx();
        } else {
            /* Si no hay buffer libre, se detiene temporalmente la recepción para no sobrescribir datos. */
            rx_paused = true;
            rx_pause_count++;
        }
    }
}

/* Al salir el último byte, liberamos el canal para poder transmitir la siguiente respuesta. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        tx_busy = false;
    }
}

/* Guarda el error reportado por UART/DMA y vuelve a iniciar la recepción cuando es posible. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);
        rx_error_count++;
        if (huart->gState == HAL_UART_STATE_READY) {
            tx_busy = false;
        }
        if (!rx_paused) {
            uart2_start_rx();
        }
    }
}

/* Funciones auxiliares usadas solamente por esta aplicación. */

/* Completa los parámetros de USART2: 115200 baudios, ocho bits, sin paridad y un bit de parada.
   Es el formato 115200 8N1, por lo que debe coincidir con el monitor serial. */
static void uart2_init(void)
{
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
}

/* Inicia DMA sobre el buffer libre. La recepción finaliza al llenarlo o cuando la línea queda inactiva.
   Se desactiva HT porque la aplicación trabaja con bloques completos, no con medias transferencias. */
static void uart2_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,
                                     RX_BLOCK_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

/* Agrega datos a la cola de transmisión. Si no caben completos se descartan para no enviar mensajes cortados. */
static void uart2_send_bytes(const uint8_t *data, uint16_t length)
{
    if (length > (TX_BUF_SIZE - tx_fill_len)) {
        return;
    }
    memcpy(&tx_fill[tx_fill_len], data, length);
    tx_fill_len = (uint16_t)(tx_fill_len + length);
}

/* Convierte una cadena terminada en '\0' en bytes pendientes de transmisión. */
static void uart2_send_text(const char *text)
{
    uart2_send_bytes((const uint8_t *)text, (uint16_t)strlen(text));
}

/* Copia el mensaje a un buffer exclusivo de DMA y comienza a enviarlo cuando el canal queda disponible.
   La copia evita que el contenido cambie mientras DMA todavía lo está leyendo. */
static void uart2_flush(void)
{
    if ((!tx_busy) && (tx_fill_len > 0U)) {
        memcpy(tx_dma_buf, tx_fill, tx_fill_len);
        tx_busy = true;
        if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) {
            tx_fill_len = 0U;
        } else {
            tx_busy = false;
        }
    }
}

/* Construye una línea de comando byte a byte y devuelve al monitor los caracteres escritos. */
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
        uart2_send_bytes(&new_byte, 1U);
    } else {
        /* Leemos hasta el final para mantener sincronía, pero la orden demasiado larga se rechazará. */
        line_too_long = true;
    }
}

/* Termina la cadena, separa las palabras y ejecuta el comando reconocido antes de limpiar la línea. */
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
