/* Core/app_2_interrupt/app.c – Stage 2: interrupt reception and line assembly */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"
#include "cmd_parser.h"
#include "commands.h"

#define TX_TIMEOUT_MS   100U
#define RX_RING_SIZE    64U     /* must be a power of two */
#define LINE_MAX_LEN    63U     /* longest command line, without the '\0' */

static UART_HandleTypeDef huart2;
static uint8_t rx_byte;                     /* the HAL stores each received byte here */
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head = 0U;      /* written only by the interrupt */
static volatile uint16_t rx_tail = 0U;      /* written only by app_loop() */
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

/* Runs once at start-up, after the clock and the heartbeat.
   Configures USART2, prints the banner and starts the first reception. */
void app_init(void)
{
    uart2_init();
    uart2_send_text("\r\nStage 2: line assembly.\r\n> ");
    uart2_start_rx();
}

/* Runs forever, called from main(). Takes out every byte the interrupt
   stored in the ring and feeds it to the line assembler, then reports errors. */
void app_loop(void)
{
    static uint32_t reported_errors = 0U;
    uint8_t byte_aux;
    char msg[64];

    /* 1. Hand every byte to the line instead of printing it */
    while (rx_ring_get(&byte_aux)) {
        line_add_byte(byte_aux);
    }

    /* 2. Report reception errors seen by the interrupt */
    if (rx_error_count != reported_errors) {
        reported_errors = rx_error_count;
        (void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
                       (unsigned long)rx_last_error);
        uart2_send_text(msg);
    }
}

/* ---- Interrupt side ---------------------------------------------------- */

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_ring_put(rx_byte);
        uart2_start_rx();           /* ask the HAL for the next byte */
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);
        rx_error_count++;
        uart2_start_rx();           /* an overrun stops reception: start it again */
    }
}

/* ---- Private functions ------------------------------------------------- */

static void uart2_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 1. Clocks: USART2 (on APB1) and GPIOA (its pins) */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* 2. Pins: PA2 = TX, PA3 = RX, both handed to USART2 through AF7 */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 3. Peripheral: 115200 baud, 8N1, transmit and receive, no flow control */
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

    /* 4. NVIC: accept USART2 requests, above the heartbeat's priority */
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

/* Adds one received byte to the line being typed, and echoes it.
   Enter (\r, \n or \r\n) ends the line and runs line_execute(). */
static void line_add_byte(uint8_t new_byte)
{
    static uint8_t previous_byte = 0U;

    if ((new_byte == '\n') && (previous_byte == '\r')) {
        previous_byte = new_byte;
        return;                     /* second half of "\r\n": already handled */
    }
    previous_byte = new_byte;

    if ((new_byte == '\r') || (new_byte == '\n')) {     /* end of line */
        uart2_send_text("\r\n");
        line_execute();
        uart2_send_text("> ");
    } else if (line_len < LINE_MAX_LEN) {
        line[line_len] = (char)new_byte;
        line_len++;
        (void)HAL_UART_Transmit(&huart2, &new_byte, 1U, TX_TIMEOUT_MS);  /* echo it */
    } else {
        line_too_long = true;       /* keep reading, but reject the line */
    }
}

/* Uses the finished line, then empties it for the next one.
   For now it only prints the line back; Checkpoint 2.D adds the commands. */
static void line_execute(void)
{
    cmd_t cmd;
    char reply[96];

    if (line_too_long) {
        uart2_send_text("error: line too long\r\n");
    } else {
        line[line_len] = '\0';          /* the C string contract */
        if (cmd_parse(line, &cmd)) {    /* false for an empty line */
            commands_execute(&cmd, reply, sizeof reply);
            uart2_send_text(reply);
            uart2_send_text("\r\n");
        }
    }
    line_len = 0U;
    line_too_long = false;
}