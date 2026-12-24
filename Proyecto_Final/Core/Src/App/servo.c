/* El SG90 espera un pulso cada 20 ms (50 Hz). El ancho del pulso fija la posición:
   ~1000 us a un lado, 1500 us al centro y ~2000 us al otro (500..2500 us en los extremos).
   TIM2 está en APB1 (50 MHz); como PPRE1 = /2, su reloj es 2 x 50 = 100 MHz.
   Prescaler 100 -> el contador avanza cada 1 us, así CCR1 es directamente el pulso en us.
   PA15 es TIM2_CH1 con AF1 (por defecto es JTDI de JTAG, pero con SWD queda libre). */
#include "stm32f4xx_hal.h"
#include "servo.h"
#include "system.h"

#define SERVO_PERIOD_US  20000U   /* 20 ms = 50 Hz */

static TIM_HandleTypeDef htim_servo;
static uint32_t servo_us = SERVO_CENTER_US;
static uint32_t center_us = SERVO_CENTER_US;

void servo_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_15;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim_servo.Instance               = TIM2;
    htim_servo.Init.Prescaler         = (2U * HAL_RCC_GetPCLK1Freq() / 1000000U) - 1U;
    htim_servo.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_servo.Init.Period            = SERVO_PERIOD_US - 1U;
    htim_servo.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_servo.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim_servo) != HAL_OK) {
        Error_Handler();
    }

    /* Arranca centrado para que las ruedas queden rectas. */
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = SERVO_CENTER_US;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim_servo, &oc, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Start(&htim_servo, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
}

void servo_set_us(uint32_t us)
{
    if (us < SERVO_MIN_US) {
        us = SERVO_MIN_US;
    } else if (us > SERVO_MAX_US) {
        us = SERVO_MAX_US;
    }
    servo_us = us;
    __HAL_TIM_SET_COMPARE(&htim_servo, TIM_CHANNEL_1, us);
}

void servo_set_angle(int32_t deg)
{
    /* 90 grados equivalen a 1000 us: 1500 + deg * 1000 / 90. */
    if (deg > 90) {
        deg = 90;
    } else if (deg < -90) {
        deg = -90;
    }
    servo_set_us((uint32_t)((int32_t)center_us + ((deg * 1000) / 90)));
}

uint32_t servo_get_us(void)
{
    return servo_us;
}

void servo_set_center(uint32_t us)
{
    if (us < 1200U) {
        us = 1200U;
    } else if (us > 1800U) {
        us = 1800U;
    }
    center_us = us;
    servo_set_angle(0);
}

uint32_t servo_get_center(void)
{
    return center_us;
}
