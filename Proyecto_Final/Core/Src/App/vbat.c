/* Divisor de voltaje: VBAT -- 20k -- PA5 -- 6.8k -- GND.
   V(PA5) = VBAT * 6.8 / 26.8, así 8.4 V (batería llena) dan 2.13 V, dentro del rango del ADC (0..3.3 V).
   VBAT = mV en el pin * 26.8 / 6.8 = mV en el pin * 3.941.
   (Comprobado 15/12/2026: con la punta de arriba en el riel de 5 V, PA5 medía 1.253 V = 5 V * 0.254;
   la punta de arriba debe ir al riel VBAT.) */
#include "stm32f4xx_hal.h"
#include "vbat.h"
#include "system.h"

#define VREF_MV        3300U
#define VBAT_SCALE_X1000  3941U   /* (20k + 6.8k) / 6.8k */

static ADC_HandleTypeDef hadc;
static uint32_t last_raw = 0U;

void vbat_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    ADC_ChannelConfTypeDef ch = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    /* PA5 en modo analógico: se desconecta la entrada digital del pin. */
    gpio.Pin  = GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* ADC a PCLK2/4 = 25 MHz (máximo 36 MHz), 12 bits, una sola conversión por software. */
    hadc.Instance                   = ADC1;
    hadc.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc.Init.ScanConvMode          = DISABLE;
    hadc.Init.ContinuousConvMode    = DISABLE;
    hadc.Init.DiscontinuousConvMode = DISABLE;
    hadc.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc.Init.NbrOfConversion       = 1U;
    hadc.Init.DMAContinuousRequests = DISABLE;
    hadc.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc) != HAL_OK) {
        Error_Handler();
    }

    /* Canal 5 = PA5. Muestreo largo porque el divisor tiene impedancia alta (~5 kOhm). */
    ch.Channel      = ADC_CHANNEL_5;
    ch.Rank         = 1U;
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc, &ch) != HAL_OK) {
        Error_Handler();
    }
}

uint32_t vbat_read_mv(void)
{
    uint32_t sum = 0U;
    uint32_t pin_mv;

    /* Se promedian 8 conversiones para reducir el ruido. Cada una tarda unos 20 us. */
    for (uint8_t i = 0U; i < 8U; i++) {
        (void)HAL_ADC_Start(&hadc);
        if (HAL_ADC_PollForConversion(&hadc, 2U) == HAL_OK) {
            sum += HAL_ADC_GetValue(&hadc);
        }
    }
    last_raw = sum / 8U;

    /* Primero los mV en el pin (máximo 3300) y luego se multiplica por el factor del divisor.
       Se hace en dos pasos para que la multiplicación no desborde los 32 bits. */
    pin_mv = (last_raw * VREF_MV) / 4095U;
    return (pin_mv * VBAT_SCALE_X1000) / 1000U;
}

uint32_t vbat_last_raw(void)
{
    return last_raw;
}

/* Porcentaje de carga de la batería 2S (dos celdas de litio en serie, 8.4 V llena).
   El voltaje de una celda de litio no baja en línea recta, así que se usa una tabla de
   voltaje por celda -> % y se interpola en línea recta entre cada par de puntos.
   Es una estimación: con los motores andando el voltaje cae un poco y el % baja. */
uint32_t vbat_percent(uint32_t mv)
{
    static const uint16_t cell_mv[] = { 3300U, 3500U, 3600U, 3700U, 3750U, 3800U, 3900U, 4000U, 4100U, 4200U };
    static const uint8_t  pct[]     = {    0U,    5U,   10U,   20U,   30U,   45U,   60U,   75U,   90U,  100U };
    uint32_t cell = mv / 2U;
    uint32_t n = sizeof cell_mv / sizeof cell_mv[0];

    if (cell <= cell_mv[0]) {
        return 0U;
    }
    if (cell >= cell_mv[n - 1U]) {
        return 100U;
    }
    for (uint32_t i = 1U; i < n; i++) {
        if (cell < cell_mv[i]) {
            return pct[i - 1U] + (((cell - cell_mv[i - 1U]) * (uint32_t)(pct[i] - pct[i - 1U])) /
                                  (uint32_t)(cell_mv[i] - cell_mv[i - 1U]));
        }
    }
    return 100U;
}
