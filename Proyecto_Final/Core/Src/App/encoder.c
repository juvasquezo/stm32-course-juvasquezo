/* Encoders de cuadratura de los N20. En modo encoder (TI12) el timer cuenta los 4 flancos de C1 y C2:
   sube si el motor gira en un sentido y baja en el otro, sin usar interrupciones.
     izquierdo: C1 = PA6 (TIM3_CH1), C2 = PA7 (TIM3_CH2), AF2
     derecho  : C1 = PB6 (TIM4_CH1), C2 = PB7 (TIM4_CH2), AF2
   Los contadores son de 16 bits; cada 100 ms se lee la diferencia como int16_t, así el desborde
   (65535 -> 0) no afecta mientras el motor dé menos de 32767 cuentas en 100 ms. */
#include "stm32f4xx_hal.h"
#include "encoder.h"
#include "system.h"

/* Polaridad de cada encoder respecto a su motor. En la prueba del 14/12, con "adelante" al 70 %
   el izquierdo contaba -4150 cuentas/s y el derecho +3700. Con -1 en el izquierdo, una orden
   positiva siempre da velocidad positiva en las dos ruedas (lo necesita el control PI). */
static const int32_t enc_sign[MOTOR_COUNT] = { -1, 1 };

static TIM_HandleTypeDef htim_enc[MOTOR_COUNT];
static uint16_t last_cnt[MOTOR_COUNT];
static int32_t  total[MOTOR_COUNT];
static int32_t  speed_cps[MOTOR_COUNT];

static void encoder_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance);

void encoder_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    /* Pull-up interno por si el encoder tiene salida de colector abierto. */
    gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &gpio);

    encoder_timer_init(&htim_enc[MOTOR_LEFT], TIM3);
    encoder_timer_init(&htim_enc[MOTOR_RIGHT], TIM4);
    encoder_reset();
}

void encoder_update(void)
{
    for (uint8_t i = 0U; i < (uint8_t)MOTOR_COUNT; i++) {
        uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
        int32_t diff = (int16_t)(cnt - last_cnt[i]) * enc_sign[i];

        last_cnt[i] = cnt;
        /* Si el motor está invertido, el encoder también: así "adelante" siempre suma. */
        if (motor_is_inverted((motor_side_t)i)) {
            diff = -diff;
        }
        total[i] += diff;
        speed_cps[i] = diff * (int32_t)(1000U / ENCODER_SAMPLE_MS);
    }
}

int32_t encoder_get_count(motor_side_t side)
{
    return (side < MOTOR_COUNT) ? total[side] : 0;
}

int32_t encoder_get_speed(motor_side_t side)
{
    return (side < MOTOR_COUNT) ? speed_cps[side] : 0;
}

void encoder_reset(void)
{
    for (uint8_t i = 0U; i < (uint8_t)MOTOR_COUNT; i++) {
        last_cnt[i] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
        total[i] = 0;
        speed_cps[i] = 0;
    }
}

/* Configura un timer en modo encoder con las dos entradas y un filtro moderado contra ruido. */
static void encoder_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance)
{
    TIM_Encoder_InitTypeDef enc = {0};

    htim->Instance               = instance;
    htim->Init.Prescaler         = 0U;
    htim->Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim->Init.Period            = 0xFFFFU;
    htim->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    enc.EncoderMode  = TIM_ENCODERMODE_TI12;    /* Cuenta en los flancos de C1 y de C2 (x4). */
    enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter    = 6U;                      /* Exige varias muestras iguales antes de aceptar un flanco. */
    enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter    = 6U;
    if (HAL_TIM_Encoder_Init(htim, &enc) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL) != HAL_OK) {
        Error_Handler();
    }
}
