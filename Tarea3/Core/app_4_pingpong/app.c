/* Core/app_4_pingpong/app.c — Stage 4: ping-pong reception, DMA transmission, commands */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"

#define TX_TIMEOUT_MS   100U
#define RX_DMA_SIZE     32U     /* small on purpose: easy to fill in the experiments */

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_usart2_rx;    /* static: the HAL keeps a pointer to it */
static uint8_t rx_dma_buf[RX_DMA_SIZE];     /* the DMA writes the received bytes here */
static volatile bool rx_event_ready = false;/* set by the callback, cleared by app_loop() */
static volatile uint16_t rx_event_size = 0U;
static volatile uint32_t rx_event_type = 0U;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_text(const char *text);
static void print_block(uint32_t event_type, uint16_t size);
static void event_name(uint32_t event_type, char *name, size_t name_size);

/* Runs once at start-up, after the clock and the heartbeat.
   Configures USART2 and its DMA, prints the banner, starts the first reception. */
void app_init(void)
{
    uart2_init();
    uart2_send_text("\r\nStage 3: DMA reception, ended by IDLE.\r\n");
    uart2_start_rx();
}

/* Runs forever, called from main(). When the callback announces a block,
   it claims the event and prints the block; then it reports any error. */
void app_loop(void)
{
    static uint32_t reported_errors = 0U;
    char msg[64];

    if (rx_event_ready) {
        uint16_t size_aux;
        uint32_t type_aux;

        __disable_irq();                    /* claim the event: no callback in between */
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

/* ---- Interrupt side ---------------------------------------------------- */

/* Interrupt handler of USART2: the IDLE line and reception errors arrive here. */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* Interrupt handler of DMA1 stream 5: "buffer full" (TC) and DMA errors arrive here.
   Without it, the HAL never learns that the DMA has finished. */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* Called by HAL_UART_Init() just before it writes the USART registers.
   We write our own version because the HAL defines this function as __weak.
   It prepares everything around USART2: clocks, pins, DMA stream and NVIC. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != USART2) {
        return;
    }

    /* 1. Clocks: USART2, its pins (GPIOA) and the DMA controller (DMA1) */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 2. Pins: PA2 = TX, PA3 = RX, both handed to USART2 through AF7 */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 3. DMA: stream 5, channel 4 is the request line of USART2_RX */
    hdma_usart2_rx.Instance                 = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;   /* same data register */
    hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;    /* next buffer position */
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode                = DMA_NORMAL;         /* stop when full */
    hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);   /* the UART handle now knows its DMA */

    /* 4. NVIC: the DMA stream (TC) and USART2 (IDLE, errors) */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* Called by the HAL, inside an interrupt, when a block has arrived (IDLE or TC).
   We write our own version because the HAL defines this function as __weak.
   Size = number of bytes in rx_dma_buf. It announces the block and restarts. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART2) {
        rx_event_size = Size;
        rx_event_type = HAL_UARTEx_GetRxEventType(huart);
        rx_event_ready = true;
        uart2_start_rx();           /* the DMA fills the same buffer again, from the start */
    }
}

/* Called by the HAL, inside an interrupt, when USART2 or its DMA reports an error.
   We write our own version because the HAL defines this function as __weak.
   In DMA mode every error stops the reception, so it records the error and restarts. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);
        rx_error_count++;
        uart2_start_rx();
    }
}

/* ---- Private functions ------------------------------------------------- */

/* Fills the USART2 handle and calls HAL_UART_Init(). Clocks, pins, DMA and NVIC
   are now set up by HAL_UART_MspInit(), which HAL_UART_Init() calls by itself. */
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

/* Starts a DMA reception into rx_dma_buf that ends at an IDLE line or when the
   buffer is full. The HAL also turns on the half-transfer event; we turn it off. */
static void uart2_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buf, RX_DMA_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

/* Sends a C string and waits until it has left (blocking, as in Stage 1). */
static void uart2_send_text(const char *text)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
                            (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

/* Prints one received block as [EVENT size bytes] 'text', reading rx_dma_buf
   directly. Bytes that cannot be shown, such as \r, appear as '.'. */
static void print_block(uint32_t event_type, uint16_t size)
{
    char name[5];                           /* room for "IDLE" + '\0' */
    char text[RX_DMA_SIZE + 1U];
    char msg[RX_DMA_SIZE + 32U];

    if (size > RX_DMA_SIZE) {
        size = RX_DMA_SIZE;                 /* never read past the buffer */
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

/* Writes the name of an event from HAL_UARTEx_GetRxEventType() into name[],
   an array that belongs to the caller (the same pattern as rx_ring_get()). */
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