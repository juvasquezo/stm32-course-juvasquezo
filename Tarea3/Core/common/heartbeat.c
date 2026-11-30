/* El heartbeat usa TIM2 para cambiar periódicamente el estado del LED de la placa. */
#include "stm32f411xe.h"
#include "stm32f4xx_hal.h"
#include "heartbeat.h"
#include "system.h"

#define HB_TIM       TIM2
#define HB_TICK_HZ   10000U
#define HB_LED_PORT  GPIOH
#define HB_LED_PIN   GPIO_PIN_1

/* Este manejador guarda la configuración de TIM2 solo para este módulo. */
static TIM_HandleTypeDef htim_hb;
static volatile uint32_t hb_period_ms;

/* TIM2 recibe el reloj de APB1. Con un divisor distinto de uno, los temporizadores usan el doble de PCLK1. */
static uint32_t hb_timer_clock_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) {
        return pclk1;
    }
    return 2U * pclk1;
}

void heartbeat_init(uint32_t toggle_ms)
{
    GPIO_InitTypeDef gpio = {0};

    /* Activamos los relojes del puerto donde está el LED y del temporizador TIM2. */
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    /* El pin del LED se configura como salida digital normal. */
    gpio.Pin   = HB_LED_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(HB_LED_PORT, &gpio);

    /* TIM2 cuenta a 10 kHz; con ese valor es sencillo convertir milisegundos a cuentas. */
    hb_period_ms = toggle_ms;
    htim_hb.Instance               = HB_TIM;
    htim_hb.Init.Prescaler         = (hb_timer_clock_hz() / HB_TICK_HZ) - 1U;
    htim_hb.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_hb.Init.Period            = (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U;
    htim_hb.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_hb.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim_hb) != HAL_OK) {
        Error_Handler();
    }

    /* Habilitamos la interrupción de TIM2 antes de arrancar el temporizador. */
    HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim_hb) != HAL_OK) {
        Error_Handler();
    }
}

bool heartbeat_set_period(uint32_t toggle_ms)
{
    if ((toggle_ms < HEARTBEAT_MIN_MS) || (toggle_ms > HEARTBEAT_MAX_MS)) {
        /* Evitamos periodos demasiado rápidos o lentos para que el LED siga siendo visible. */
        return false;
    }
    hb_period_ms = toggle_ms;
    __HAL_TIM_SET_AUTORELOAD(&htim_hb, (toggle_ms * (HB_TICK_HZ / 1000U)) - 1U);
    return true;
}

uint32_t heartbeat_get_period(void)
{
    return hb_period_ms;
}

/* Esta rutina recibe la interrupción física de TIM2 y la entrega a la HAL. */
void TIM2_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim_hb);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == HB_TIM) {
        /* Cada desbordamiento del temporizador invierte el estado actual del LED. */
        HAL_GPIO_TogglePin(HB_LED_PORT, HB_LED_PIN);
    }
}
