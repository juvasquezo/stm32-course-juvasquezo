/* Driver DRV8833: cada motor se controla con un par de entradas (IN1, IN2).
     adelante : IN1 = PWM, IN2 = 0
     atrás    : IN1 = 0,   IN2 = PWM
     coast    : IN1 = 0,   IN2 = 0   (rueda libre)
     freno    : IN1 = 1,   IN2 = 1
   Las cuatro entradas van a los cuatro canales de TIM1 (AF1):
     AIN1 = PA8 (CH1), AIN2 = PA9 (CH2)   -> motor izquierdo
     BIN1 = PA10 (CH3), BIN2 = PA11 (CH4) -> motor derecho
   STBY = PB12: en alto el driver funciona, en bajo queda dormido. */
#include "stm32f4xx_hal.h"
#include "motor.h"
#include "system.h"

#define PWM_FREQ_HZ   20000U    /* 20 kHz: por encima de lo audible, el motor no chilla. */
#define STBY_PORT     GPIOB
#define STBY_PIN      GPIO_PIN_12

static TIM_HandleTypeDef htim_pwm;
static uint32_t pwm_period;                 /* Valor de ARR + 1: equivale al 100 %. */
static int32_t  motor_percent[MOTOR_COUNT]; /* Último valor pedido, ya limitado. */
static bool     motor_inverted[MOTOR_COUNT];

/* Canales de cada motor: el primero es IN1 y el segundo IN2. */
static const uint32_t ch_in1[MOTOR_COUNT] = { TIM_CHANNEL_1, TIM_CHANNEL_3 };
static const uint32_t ch_in2[MOTOR_COUNT] = { TIM_CHANNEL_2, TIM_CHANNEL_4 };

static void set_inputs(motor_side_t side, uint32_t in1, uint32_t in2);

void motor_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};
    const uint32_t channels[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();

    /* PA8..PA11 en función alterna AF1 para que TIM1 maneje los pines. */
    gpio.Pin       = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* STBY empieza en bajo (driver dormido) hasta que el PWM esté listo. */
    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);
    gpio.Pin       = STBY_PIN;
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Alternate = 0;
    HAL_GPIO_Init(STBY_PORT, &gpio);

    /* TIM1 está en APB2 (100 MHz). Sin prescaler: 100 MHz / 20 kHz = 5000 cuentas por periodo. */
    pwm_period = HAL_RCC_GetPCLK2Freq() / PWM_FREQ_HZ;
    htim_pwm.Instance               = TIM1;
    htim_pwm.Init.Prescaler         = 0U;
    htim_pwm.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_pwm.Init.Period            = pwm_period - 1U;
    htim_pwm.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_pwm.Init.RepetitionCounter = 0U;
    htim_pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim_pwm) != HAL_OK) {
        Error_Handler();
    }

    /* PWM modo 1: la salida está en alto mientras el contador es menor que CCR. CCR = 0 -> siempre bajo. */
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    for (uint8_t i = 0U; i < 4U; i++) {
        if (HAL_TIM_PWM_ConfigChannel(&htim_pwm, &oc, channels[i]) != HAL_OK) {
            Error_Handler();
        }
    }
    /* TIM1 es un timer avanzado: HAL_TIM_PWM_Start también activa MOE para habilitar las salidas. */
    for (uint8_t i = 0U; i < 4U; i++) {
        if (HAL_TIM_PWM_Start(&htim_pwm, channels[i]) != HAL_OK) {
            Error_Handler();
        }
    }

    motor_stop_all();
    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);   /* Driver activo. */
}

void motor_set(motor_side_t side, int32_t percent)
{
    int32_t applied;
    uint32_t duty;

    if (side >= MOTOR_COUNT) {
        return;
    }
    /* Limitamos el valor al rango permitido antes de guardarlo. */
    if (percent > MOTOR_MAX_DUTY) {
        percent = MOTOR_MAX_DUTY;
    } else if (percent < -MOTOR_MAX_DUTY) {
        percent = -MOTOR_MAX_DUTY;
    }
    motor_percent[side] = percent;

    /* Si el motor está invertido, el mismo comando lo hace girar al revés. */
    applied = motor_inverted[side] ? -percent : percent;
    if (applied >= 0) {
        duty = ((uint32_t)applied * pwm_period) / 100U;
        set_inputs(side, duty, 0U);
    } else {
        duty = ((uint32_t)(-applied) * pwm_period) / 100U;
        set_inputs(side, 0U, duty);
    }
}

void motor_stop_all(void)
{
    for (uint8_t i = 0U; i < (uint8_t)MOTOR_COUNT; i++) {
        motor_percent[i] = 0;
        set_inputs((motor_side_t)i, 0U, 0U);
    }
}

void motor_brake_all(void)
{
    /* CCR mayor que ARR deja la salida PWM siempre en alto. */
    for (uint8_t i = 0U; i < (uint8_t)MOTOR_COUNT; i++) {
        motor_percent[i] = 0;
        set_inputs((motor_side_t)i, pwm_period, pwm_period);
    }
}

int32_t motor_get(motor_side_t side)
{
    return (side < MOTOR_COUNT) ? motor_percent[side] : 0;
}

void motor_toggle_invert(motor_side_t side)
{
    if (side < MOTOR_COUNT) {
        motor_inverted[side] = !motor_inverted[side];
        motor_set(side, motor_percent[side]);   /* Se aplica de inmediato al valor actual. */
    }
}

bool motor_is_inverted(motor_side_t side)
{
    return (side < MOTOR_COUNT) ? motor_inverted[side] : false;
}

/* Escribe los registros de comparación de los dos canales de un motor. */
static void set_inputs(motor_side_t side, uint32_t in1, uint32_t in2)
{
    __HAL_TIM_SET_COMPARE(&htim_pwm, ch_in1[side], in1);
    __HAL_TIM_SET_COMPARE(&htim_pwm, ch_in2[side], in2);
}
