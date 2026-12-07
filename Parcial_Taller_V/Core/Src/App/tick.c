/* TIM10 (APB2, 100 MHz) genera una interrupción cada 10 ms. La ISR solo cuenta y levanta banderas;
   el trabajo lo hace la máquina de estados de app.c cuando atiende cada evento. */
#include "stm32f4xx_hal.h"
#include "tick.h"
#include "system.h"

#define TICK_HZ          10000U     /* El contador avanza cada 100 us. */
#define TICK_PERIOD      100U       /* 100 cuentas x 100 us = 10 ms. */
#define LED_TICKS        2U         /* 2 x 10 ms = 20 ms */
#define DISPLAY_TICKS    20U        /* 20 x 10 ms = 200 ms: 5 cuadros por segundo. Cada cuadro tarda
                                       unos 100 ms en enviarse (8 páginas a 100 kHz), así que queda la
                                       mitad del tiempo libre para el resto de la máquina de estados. */
#define RATE_TICKS       100U       /* 100 x 10 ms = 1 s */

static TIM_HandleTypeDef htim_tick;

volatile uint8_t led_flag = 0;
volatile uint8_t display_flag = 0;
volatile uint8_t rate_flag = 0;

void tick_init(void)
{
    __HAL_RCC_TIM10_CLK_ENABLE();

    /* TIM10 está en APB2; con PPRE2 = DIV1 su reloj es PCLK2 = 100 MHz. */
    htim_tick.Instance               = TIM10;
    htim_tick.Init.Prescaler         = (HAL_RCC_GetPCLK2Freq() / TICK_HZ) - 1U;
    htim_tick.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_tick.Init.Period            = TICK_PERIOD - 1U;
    htim_tick.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_tick.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim_tick) != HAL_OK) {
        Error_Handler();
    }

    /* Prioridad 3, la más baja del proyecto: estas tareas pueden esperar un poco. */
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim_tick) != HAL_OK) {
        Error_Handler();
    }
}

/* ISR de TIM10: igual que en la Tarea 2, se revisa la bandera de actualización, se borra
   y se levantan las banderas que correspondan. No se llama a la HAL para no mezclar este
   timer con el callback que ya usa el heartbeat. */
void TIM1_UP_TIM10_IRQHandler(void)
{
    static uint32_t ticks = 0U;

    if (__HAL_TIM_GET_FLAG(&htim_tick, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(&htim_tick, TIM_FLAG_UPDATE);
        ticks++;
        if ((ticks % LED_TICKS) == 0U) {
            led_flag = 1;
        }
        if ((ticks % DISPLAY_TICKS) == 0U) {
            display_flag = 1;
        }
        if ((ticks % RATE_TICKS) == 0U) {
            rate_flag = 1;
        }
    }
}
