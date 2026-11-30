/* Etapa de recepción UART por DMA: un mensaje termina al llenar el buffer o al quedar la línea inactiva. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"

#define TX_TIMEOUT_MS   100U
#define RX_DMA_SIZE     32U     /* Buffer pequeño para observar fácilmente las transferencias. */

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_usart2_rx;
static uint8_t rx_dma_buf[RX_DMA_SIZE];     /* DMA escribe aquí los datos recibidos. */
static volatile bool rx_event_ready = false;/* La interrupción la activa y el ciclo principal la limpia. */
static volatile uint16_t rx_event_size = 0U;
static volatile uint32_t rx_event_type = 0U;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_text(const char *text);
static void print_block(uint32_t event_type, uint16_t size);
static void event_name(uint32_t event_type, char *name, size_t name_size);

/* Prepara USART2 y el DMA antes de aceptar el primer mensaje. */
void app_init(void)
{
    uart2_init();
    uart2_send_text("\r\nStage 3: DMA reception, ended by IDLE.\r\n");
    uart2_start_rx();
}

/* Procesa bloques completos anunciados por la interrupción y muestra los posibles errores. */
void app_loop(void)
{
    static uint32_t reported_errors = 0U;
    char msg[64];

    if (rx_event_ready) {
        uint16_t size_aux;
        uint32_t type_aux;

        /* Copiamos el estado de forma atómica para que no cambie mientras lo usamos. */
        __disable_irq();
        size_aux = rx_event_size;
        type_aux = rx_event_type;
        rx_event_ready = false;
        __enable_irq();

        print_block(type_aux, size_aux);
    }

    if (rx_error_count != reported_errors) {
        reported_errors = rx_error_count;
        (void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
                       (unsigned long)rx_last_error);
        uart2_send_text(msg);
    }
}

/* Rutinas llamadas automáticamente por las interrupciones de UART y DMA. */

/* USART2 avisa aquí cuando termina un mensaje por inactividad o cuando hay un error. */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* DMA1 Stream5 informa la transferencia completa y los errores de recepción. */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* La HAL invoca esta función para habilitar relojes, pines, DMA e interrupciones de USART2. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != USART2) {
        return;
    }

    /* Activamos los periféricos necesarios antes de escribir su configuración. */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* PA2 transmite y PA3 recibe usando la función alternativa AF7 de USART2. */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Este stream y canal reciben automáticamente los bytes de USART2. */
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
    /* Asociamos el DMA con UART para que la HAL los gestione como una unidad. */
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

    /* NVIC permite que los eventos de UART y DMA interrumpan al programa principal. */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* Al terminar un bloque, guardamos su tamaño y rearmamos DMA para esperar el siguiente mensaje. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART2) {
        rx_event_size = Size;
        rx_event_type = HAL_UARTEx_GetRxEventType(huart);
        rx_event_ready = true;
        uart2_start_rx();
    }
}

/* Registra un error y reinicia la recepción, ya que un error detiene DMA. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);
        rx_error_count++;
        uart2_start_rx();
    }
}

/* Funciones auxiliares privadas de esta etapa. */

/* Define una UART de 115200 baudios, ocho bits, sin paridad y sin control de flujo. */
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

/* Inicia la recepción al buffer; se completa por inactividad o por llenado total. */
static void uart2_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buf, RX_DMA_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

/* Envía una cadena y espera a que todos sus bytes hayan salido por UART. */
static void uart2_send_text(const char *text)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
                            (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

/* Muestra el tipo de evento y los caracteres recibidos; los no imprimibles se representan con punto. */
static void print_block(uint32_t event_type, uint16_t size)
{
    char name[5];
    char text[RX_DMA_SIZE + 1U];
    char msg[RX_DMA_SIZE + 32U];

    if (size > RX_DMA_SIZE) {
        size = RX_DMA_SIZE;
    }
    for (uint16_t i = 0U; i < size; i++) {
        uint8_t byte_aux = rx_dma_buf[i];
        text[i] = ((byte_aux >= 0x20U) && (byte_aux < 0x7FU)) ? (char)byte_aux : '.';
    }
    text[size] = '\0';
    event_name(event_type, name, sizeof name);
    (void)snprintf(msg, sizeof msg, "[%s %2u bytes] '%s'\r\n",
                   name, (unsigned int)size, text);
    uart2_send_text(msg);
}

/* Convierte el código numérico de la HAL en un texto corto para imprimirlo. */
static void event_name(uint32_t event_type, char *name, size_t name_size)
{
    switch (event_type) {
    case HAL_UART_RXEVENT_IDLE:
        (void)snprintf(name, name_size, "IDLE");
        break;
    case HAL_UART_RXEVENT_TC:
        (void)snprintf(name, name_size, "TC");
        break;
    case HAL_UART_RXEVENT_HT:
        (void)snprintf(name, name_size, "HT");
        break;
    default:
        (void)snprintf(name, name_size, "?");
        break;
    }
}
