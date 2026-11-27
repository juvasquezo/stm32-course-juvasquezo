/* Core/common/pwm.c — TIM3 channel 1 on PA6 (Arduino D12), 1 kHz, duty 0..100 % */
#include "stm32f4xx_hal.h"
#include "pwm.h"
#include "system.h"

#define PWM_TICK_HZ      1000000U
#define PWM_PERIOD_TICKS 1000U

static TIM_HandleTypeDef htim_pwm;
static bool pwm_started = false;
static uint32_t pwm_duty = 0U;

static uint32_t pwm_timer_clock_hz(void);

void pwm_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef channel = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_6;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim_pwm.Instance               = TIM3;
    htim_pwm.Init.Prescaler         = (pwm_timer_clock_hz() / PWM_TICK_HZ) - 1U;
    htim_pwm.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_pwm.Init.Period            = PWM_PERIOD_TICKS - 1U;
    htim_pwm.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK) {
        Error_Handler();
    }

    channel.OCMode     = TIM_OCMODE_PWM1;
    channel.Pulse      = 0U;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &channel, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim_pwm, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    pwm_started = true;
}

bool pwm_set_duty(uint32_t percent)
{
    if ((!pwm_started) || (percent > 100U)) {
        return false;
    }
    pwm_duty = percent;
    __HAL_TIM_SET_COMPARE(&htim_pwm, TIM_CHANNEL_1, percent * (PWM_PERIOD_TICKS / 100U));
    return true;
}

uint32_t pwm_get_duty(void)
{
    return pwm_duty;
}

static uint32_t pwm_timer_clock_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) {
        return pclk1;
    }
    return 2U * pclk1;
}
