/* Core/app_1_polling/app.c – Stage 1: blocking (polling) UART */
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"

  /* one "tick" line per second */
#define RX_TIMEOUT_MS   10U     /* how long app_loop() waits for one byte */
#define TICK_PERIOD_MS  1000U   /* one "tick" line per second */
#define TX_TIMEOUT_MS   100U    /* longest time we accept to wait for a transmission */

static UART_HandleTypeDef huart2;   /* static: only this file uses it */

static void uart2_init(void);
static void uart2_send_text(const char *text);

/* Runs once at start-up, after the clock and the heartbeat.
   Configures USART2 and prints the banner. */
void app_init(void)
{
    uart2_init();
    uart2_send_text("\r\nStage 1: polling. Type something.\r\n");
}

/* Runs forever, called from main(). Empty for now. */

#define RX_TIMEOUT_MS   10U     /* how long app_loop() waits for one byte */
#define TICK_PERIOD_MS  1000U   /* one "tick" line per second */

/* Runs forever, called from main(). Once per second it prints a tick line;
   the rest of the time it waits up to RX_TIMEOUT_MS for one byte and
   describes it. While it waits inside HAL_UART_Receive(), nothing else runs. */
void app_loop(void)
{
    static uint32_t last_tick_ms = 0U;
    static uint32_t tick_count = 0U;
    uint8_t byte_aux;
    char msg[40];

    /* 1. Once per second, show that the loop is alive, and when */
    if ((HAL_GetTick() - last_tick_ms) >= TICK_PERIOD_MS) {
        last_tick_ms = HAL_GetTick();
        tick_count++;
        (void)snprintf(msg, sizeof msg, "tick %lu at %lu ms\r\n",
                       (unsigned long)tick_count, (unsigned long)last_tick_ms);
        uart2_send_text(msg);
    }

    /* 2. Wait up to RX_TIMEOUT_MS for one byte, then describe it */
    if (HAL_UART_Receive(&huart2, &byte_aux, 1U, RX_TIMEOUT_MS) == HAL_OK) {
        char shown = ((byte_aux >= 0x20U) && (byte_aux < 0x7FU)) ? (char)byte_aux : '.';
        (void)snprintf(msg, sizeof msg, "rx: '%c' 0x%02X\r\n", shown, byte_aux);
        uart2_send_text(msg);
    }
}
/* Configures USART2 for 115200 8N1 on PA2/PA3, in the same order as
   heartbeat_init(): clocks, pins, peripheral. No interrupts in this stage. */
static void uart2_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 1. Clocks: USART2 (on APB1) and GPIOA (its pins) */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* 2. Pins: PA2 = TX, PA3 = RX, both handed to USART2 through AF7 */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;        /* an idle UART line is high */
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

    /* 4. NVIC: nothing to do, polling uses no interrupts */
}

/* Sends a C string and waits until it has left (blocking).
   A lost text message is not fatal here, so the status is ignored on purpose. */
static void uart2_send_text(const char *text)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text,
                            (uint16_t)strlen(text), TX_TIMEOUT_MS);
}