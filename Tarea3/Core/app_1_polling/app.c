/* Prueba de recepción por DMA con dos buffers alternados y transmisión por DMA. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"

#define RX_BLOCK_SIZE   32U     /* Un tamaño pequeño permite observar bloques completos con facilidad. */
#define TX_BUF_SIZE     256U

typedef struct {
    uint8_t data[RX_BLOCK_SIZE];    /* DMA almacena aquí los bytes recibidos. */
    volatile uint16_t size;         /* Cantidad válida de datos cuando ready está activo. */
    volatile bool ready;            /* Indica que el ciclo principal ya puede leer este bloque. */
} rx_block_t;

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_usart2_rx;
static DMA_HandleTypeDef hdma_usart2_tx;
static rx_block_t rx_block[2];              /* Mientras se lee uno, DMA puede llenar el otro. */
static volatile uint8_t rx_dma_index = 0U;  /* Buffer que DMA está usando en este instante. */
static volatile bool rx_paused = false;     /* Ambos buffers estaban ocupados y la recepción se pausó. */
static volatile uint32_t rx_pause_count = 0U;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;

static uint8_t tx_fill[TX_BUF_SIZE];        /* Mensajes pendientes para transmitir. */
static uint16_t tx_fill_len = 0U;
static uint8_t tx_dma_buf[TX_BUF_SIZE];     /* Copia estable que lee DMA durante la transmisión. */
static volatile bool tx_busy = false;       /* Evita comenzar otro envío mientras DMA sigue ocupado. */

static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_bytes(const uint8_t *data, uint16_t length);
static void uart2_send_text(const char *text);
static void uart2_flush(void);
static void print_block(uint8_t block_index);

/* Prepara UART y DMA, informa que inició la etapa y espera el primer bloque. */
void app_init(void)
{
    uart2_init();
    uart2_send_text("\r\nStage 4: ping-pong reception.\r\n");
    uart2_start_rx();
}

/* Consume los bloques que DMA terminó y permite que vuelvan a utilizarse para recibir. */
void app_loop(void)
{
    static uint8_t read_index = 0U;
    static uint32_t reported_errors = 0U;
    static uint32_t reported_pauses = 0U;
    char msg[64];

    /* Si un bloque está listo, se muestra antes de liberarlo. */
    if (rx_block[read_index].ready) {
        bool restart_aux;

        print_block(read_index);

        /* Evitamos que una interrupción modifique este estado durante la entrega del buffer. */
        __disable_irq();
        rx_block[read_index].ready = false;
        restart_aux = rx_paused;
        rx_paused = false;
        __enable_irq();

        if (restart_aux) {
            rx_dma_index = read_index;
            uart2_start_rx();
        }
        read_index = (uint8_t)(1U - read_index);
    }

    /* Mostramos fuera de la interrupción los errores y las pausas registradas. */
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

    /* Si el transmisor queda libre, se inicia el envío de los textos acumulados. */
    uart2_flush();
}

/* Rutinas ejecutadas por los eventos de USART2 y de los dos streams DMA. */

/* USART2 notifica inactividad de línea y errores de comunicación. */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* Stream5 entrega a la HAL los eventos de DMA usados para recibir. */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* Stream6 entrega a la HAL los eventos de DMA usados para transmitir. */
void DMA1_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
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

    /* 3b. DMA for TX: stream 6, channel 4 is the request line of USART2_TX */
    hdma_usart2_tx.Instance                 = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;   /* same data register */
    hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;    /* next buffer position */
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode                = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;
    hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);

    /* 4. NVIC: the DMA stream (TC) and USART2 (IDLE, errors) */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* Called by the HAL, inside an interrupt, when a block has arrived (IDLE or TC).
   We write our own version because the HAL defines this function as __weak.
   It hands the full block to app_loop() and receives into the other one, if free. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((huart->Instance == USART2) &&
        (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) {
        uint8_t filled_index = rx_dma_index;
        uint8_t other_index = (uint8_t)(1U - filled_index);

        rx_block[filled_index].size = Size;
        rx_block[filled_index].ready = true;    /* from now on app_loop() owns it */
        if (!rx_block[other_index].ready) {
            rx_dma_index = other_index;         /* the other block is free: use it */
            uart2_start_rx();
        } else {
            rx_paused = true;                   /* both busy: app_loop() restarts later */
            rx_pause_count++;
        }
    }
}

/* Called by the HAL, inside an interrupt, when the last byte has left USART2.
   We write our own version because the HAL defines this function as __weak.
   It frees the transmission, so uart2_flush() can send the next text. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        tx_busy = false;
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
        if (huart->gState == HAL_UART_STATE_READY) {
            tx_busy = false;                    /* a transmission error also ends here */
        }
        if (!rx_paused) {
            uart2_start_rx();                   /* every error stops the reception */
        }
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

/* Starts a DMA reception into block rx_dma_index, ending at an IDLE line or
   when the block is full. The HAL also turns on HT; we turn it off. */
static void uart2_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,
                                     RX_BLOCK_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

/* Adds bytes to the text waiting to be sent, and returns at once.
   If they do not fit, the whole piece is dropped: nothing waits, nothing is cut. */
static void uart2_send_bytes(const uint8_t *data, uint16_t length)
{
    if (length > (TX_BUF_SIZE - tx_fill_len)) {
        return;
    }
    memcpy(&tx_fill[tx_fill_len], data, length);
    tx_fill_len = (uint16_t)(tx_fill_len + length);
}

/* Adds a C string to the text waiting to be sent (see uart2_send_bytes()). */
static void uart2_send_text(const char *text)
{
    uart2_send_bytes((const uint8_t *)text, (uint16_t)strlen(text));
}

/* Called at the end of every app_loop(). If the DMA is free and text is waiting,
   copies it to tx_dma_buf and starts the DMA, so app_loop() can keep adding text. */
static void uart2_flush(void)
{
    if ((!tx_busy) && (tx_fill_len > 0U)) {
        memcpy(tx_dma_buf, tx_fill, tx_fill_len);
        tx_busy = true;                         /* set first: the callback can be quick */
        if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) {
            tx_fill_len = 0U;
        } else {
            tx_busy = false;                    /* not started: try again next time */
        }
    }
}

/* Prints one block as [A size bytes] 'text', where A or B names the block.
   Bytes that cannot be shown, such as \r, appear as '.'. */
static void print_block(uint8_t block_index)
{
    char text[RX_BLOCK_SIZE + 1U];
    char msg[RX_BLOCK_SIZE + 32U];
    uint16_t size_aux = rx_block[block_index].size;

    if (size_aux > RX_BLOCK_SIZE) {
        size_aux = RX_BLOCK_SIZE;       /* never read past the block */
    }
    for (uint16_t i = 0U; i < size_aux; i++) {
        uint8_t byte_aux = rx_block[block_index].data[i];
        text[i] = ((byte_aux >= 0x20U) && (byte_aux < 0x7FU)) ? (char)byte_aux : '.';
    }
    text[size_aux] = '\0';
    (void)snprintf(msg, sizeof msg, "[%c %2u bytes] '%s'\r\n",
                   (block_index == 0U) ? 'A' : 'B', (unsigned int)size_aux, text);
    uart2_send_text(msg);
}
