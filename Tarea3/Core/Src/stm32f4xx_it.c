/*
 * stm32f4xx_it.c
 * Interrupt service routines
 * Author: your name
 */

#include "stm32f4xx_hal.h"

/* Declare the TIM3 handle — defined in main.c */
extern TIM_HandleTypeDef htim3;

/* SysTick handler — required by HAL for HAL_Delay() and timeouts */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* TIM3 update event handler */
void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}
