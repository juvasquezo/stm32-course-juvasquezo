/* Cada joystick son dos potenciómetros (ejes X e Y) alimentados a 3.3 V y un pulsador (SW).
   En reposo cada eje queda cerca de la mitad (~2048 de 4095) y al moverlo va hacia 0 o hacia 4095.

   ADC1 en modo "scan" convierte los 4 canales uno tras otro y en modo continuo vuelve a empezar.
   El DMA2 (Stream0, canal 0 = ADC1) copia cada resultado en adc_raw[] en modo circular, así que
   el arreglo siempre tiene la última lectura de los 4 ejes sin que la CPU haga nada.
   No se habilitan interrupciones: el programa solo lee adc_raw[] cada 20 ms.

   Calibración: al arrancar se promedian varias lecturas con los joysticks quietos y ese valor
   queda como centro. Zona muerta: cerca del centro se manda 0, para que el carro no se mueva
   solo por el ruido o porque el joystick no vuelve exactamente al mismo punto. */
#include "stm32f4xx_hal.h"
#include "joystick.h"
#include "nrf24.h"
#include "system.h"

/* Qué eje se usa para cada cosa y en qué sentido (1 o -1). Si al probar el carro va al revés,
   basta con cambiar el signo aquí. */
#define THROTTLE_AXIS   JOY_L_X     /* Con el joystick en su posición, VRx es adelante/atrás. */
#define THROTTLE_SIGN   (1)
#define STEER_AXIS      JOY_R_Y     /* y VRy es izquierda/derecha. */
#define STEER_SIGN      (1)

#define DEADZONE_PCT    10      /* +-10 % alrededor del centro cuenta como 0. */
#define CAL_SAMPLES     16U
#define CENTER_MIN      1200U   /* Un centro fuera de este rango = joystick mal conectado. */
#define CENTER_MAX      2900U
#define ADC_FULL        4095

#define SW_LEFT_PORT    GPIOB   /* Pulsadores: cierran a GND, pull-up interno -> 0 = presionado. */
#define SW_LEFT_PIN     GPIO_PIN_5
#define SW_RIGHT_PORT   GPIOB
#define SW_RIGHT_PIN    GPIO_PIN_12

static ADC_HandleTypeDef hadc1;
static DMA_HandleTypeDef hdma_adc1;
static volatile uint16_t adc_raw[JOY_AXES];     /* El DMA escribe aquí continuamente. */
static uint16_t center[JOY_AXES];
static bool     axis_ok[JOY_AXES];
static int8_t   throttle = 0;
static int8_t   steer = 0;
static uint8_t  buttons = 0U;

static void   adc_add_channel(uint32_t channel, uint32_t rank);
static int8_t axis_percent(joy_axis_t axis, int32_t sign);

void joystick_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* PA0, PA1, PA6 y PA7 en modo analógico. */
    gpio.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* PB5 (SW izquierdo) y PB12 (SW derecho): entradas con pull-up para los pulsadores. */
    gpio.Pin  = SW_LEFT_PIN | SW_RIGHT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* DMA2 Stream0 canal 0 = ADC1. Periférico fijo (registro DR), memoria avanza, 16 bits,
       circular: al terminar los 4 vuelve a empezar en adc_raw[0]. */
    hdma_adc1.Instance                 = DMA2_Stream0;
    hdma_adc1.Init.Channel             = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_LOW;
    hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    /* ADC a PCLK2/4 = 25 MHz, 12 bits, 4 conversiones en secuencia (scan) que se repiten (continuo)
       y piden DMA cada vez (DMAContinuousRequests). */
    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = ENABLE;
    hadc1.Init.ContinuousConvMode    = ENABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = JOY_AXES;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SEQ_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Handler();
    }

    /* El rango (rank) fija la posición en adc_raw[]: debe coincidir con joy_axis_t. */
    adc_add_channel(ADC_CHANNEL_1,  1U);   /* PA1 izquierdo X */
    adc_add_channel(ADC_CHANNEL_0,  2U);   /* PA0 izquierdo Y */
    adc_add_channel(ADC_CHANNEL_7,  3U);   /* PA7 derecho X */
    adc_add_channel(ADC_CHANNEL_6,  4U);   /* PA6 derecho Y */

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_raw, JOY_AXES) != HAL_OK) {
        Error_Handler();
    }
    /* HAL_ADC_Start_DMA deja activadas interrupciones del DMA que aquí no se usan; se apagan para
       que quede claro que el DMA trabaja solo. */
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE | DMA_IT_DME);
    __HAL_ADC_DISABLE_IT(&hadc1, ADC_IT_OVR);

    /* Calibración: promedio de 16 lecturas, una por milisegundo, con los joysticks quietos. */
    HAL_Delay(10U);
    {
        uint32_t sum[JOY_AXES] = {0U};

        for (uint32_t n = 0U; n < CAL_SAMPLES; n++) {
            for (uint32_t i = 0U; i < (uint32_t)JOY_AXES; i++) {
                sum[i] += adc_raw[i];
            }
            HAL_Delay(1U);
        }
        for (uint32_t i = 0U; i < (uint32_t)JOY_AXES; i++) {
            center[i] = (uint16_t)(sum[i] / CAL_SAMPLES);
            axis_ok[i] = (center[i] >= CENTER_MIN) && (center[i] <= CENTER_MAX);
        }
    }
}

void joystick_update(void)
{
    throttle = axis_percent(THROTTLE_AXIS, THROTTLE_SIGN);
    steer    = axis_percent(STEER_AXIS, STEER_SIGN);

    buttons = 0U;
    if (HAL_GPIO_ReadPin(SW_LEFT_PORT, SW_LEFT_PIN) == GPIO_PIN_RESET) {
        buttons |= LINK_BTN_LEFT;
    }
    if (HAL_GPIO_ReadPin(SW_RIGHT_PORT, SW_RIGHT_PIN) == GPIO_PIN_RESET) {
        buttons |= LINK_BTN_RIGHT;
    }
}

int8_t joystick_throttle(void)
{
    return throttle;
}

int8_t joystick_steer(void)
{
    return steer;
}

uint8_t joystick_buttons(void)
{
    return buttons;
}

uint16_t joystick_raw(joy_axis_t axis)
{
    return (axis < JOY_AXES) ? adc_raw[axis] : 0U;
}

uint16_t joystick_center(joy_axis_t axis)
{
    return (axis < JOY_AXES) ? center[axis] : 0U;
}

bool joystick_axis_ok(joy_axis_t axis)
{
    return (axis < JOY_AXES) && axis_ok[axis];
}

static void adc_add_channel(uint32_t channel, uint32_t rank)
{
    ADC_ChannelConfTypeDef ch = {0};

    /* 480 ciclos de muestreo (~19 us): de sobra para potenciómetros de 10 kOhm. */
    ch.Channel      = channel;
    ch.Rank         = rank;
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK) {
        Error_Handler();
    }
}

/* Convierte la lectura de un eje en -100..100 respecto a su centro:
   1. se resta el centro (queda entre -centro y 4095 - centro),
   2. se pasa a porcentaje de cada lado por separado (el centro casi nunca es exactamente 2048),
   3. dentro de la zona muerta vale 0, y fuera se reescala para que siga llegando a 100. */
static int8_t axis_percent(joy_axis_t axis, int32_t sign)
{
    int32_t diff;
    int32_t pct;

    if (!axis_ok[axis]) {
        return 0;
    }
    diff = (int32_t)adc_raw[axis] - (int32_t)center[axis];
    if (diff >= 0) {
        pct = (diff * 100) / (ADC_FULL - (int32_t)center[axis]);
    } else {
        pct = (diff * 100) / (int32_t)center[axis];
    }

    if ((pct > -DEADZONE_PCT) && (pct < DEADZONE_PCT)) {
        return 0;
    }
    if (pct > 0) {
        pct = ((pct - DEADZONE_PCT) * 100) / (100 - DEADZONE_PCT);
    } else {
        pct = ((pct + DEADZONE_PCT) * 100) / (100 - DEADZONE_PCT);
    }
    if (pct > 100) {
        pct = 100;
    } else if (pct < -100) {
        pct = -100;
    }
    return (int8_t)(pct * sign);
}
