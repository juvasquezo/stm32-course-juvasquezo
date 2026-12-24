/* TIM10 (APB2, 100 MHz) genera una interrupción cada 10 ms (enlace) y cuenta 5 para la pantalla (50 ms). La ISR solo cuenta y levanta banderas;
   el trabajo lo hace la máquina de estados de app.c cuando atiende cada evento.
   En el control TIM1 no se usa, así que en este vector (TIM1_UP_TIM10) solo se atiende TIM10. */
#include "stm32f4xx_hal.h"
#include "tick.h"
#include "system.h"

#define TICK_HZ          10000U     /* El contador avanza cada 100 us. */
#define TICK_PERIOD      100U       /* 100 cuentas x 100 us = 10 ms. */
#define DISPLAY_TICKS    5U         /* 5 x 10 ms = 50 ms */

static TIM_HandleTypeDef htim_tick;

volatile uint8_t link_flag = 0;     /* Cada 10 ms: toca mandar un paquete al carro. */
volatile uint8_t display_flag = 0;  /* Cada 50 ms: un paso de la pantalla OLED. */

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
    static uint8_t display_count = 0U;

    if (__HAL_TIM_GET_FLAG(&htim_tick, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(&htim_tick, TIM_FLAG_UPDATE);
        link_flag = 1;
        display_count++;
        if (display_count >= DISPLAY_TICKS) {
            display_count = 0U;
            display_flag = 1;
        }
    }
}
