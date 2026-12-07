/* El MCO1 saca por PA8 la señal elegida (HSI, LSE o PLL) dividida por un prescaler de 1 a 5.
   La HAL escribe los bits MCO1[22:21] y MCO1PRE[26:24] del registro RCC->CFGR. */
#include "stm32f4xx_hal.h"
#include "mco.h"
#include "system.h"

/* Estado actual guardado en el módulo para poder informarlo por UART y en la pantalla. */
static mco_src_t mco_source = MCO_SRC_PLL;
static uint32_t  mco_div = 4U;

static void mco_apply(void);

void mco_init(void)
{
    mco_source = MCO_SRC_PLL;
    mco_div = 4U;
    mco_apply();
}

void mco_set_source(mco_src_t source)
{
    mco_source = source;
    mco_apply();
}

bool mco_set_div(uint32_t div)
{
    if ((div < 1U) || (div > 5U)) {
        return false;
    }
    mco_div = div;
    mco_apply();
    return true;
}

mco_src_t mco_get_source(void)
{
    return mco_source;
}

uint32_t mco_get_div(void)
{
    return mco_div;
}

const char *mco_source_name(mco_src_t source)
{
    switch (source) {
    case MCO_SRC_HSI:
        return "hsi";
    case MCO_SRC_LSE:
        return "lse";
    case MCO_SRC_PLL:
    default:
        return "pll";
    }
}

uint32_t mco_get_out_hz(void)
{
    uint32_t in_hz;

    switch (mco_source) {
    case MCO_SRC_HSI:
        in_hz = HSI_VALUE;              /* 16 MHz */
        break;
    case MCO_SRC_LSE:
        in_hz = LSE_VALUE;              /* 32768 Hz */
        break;
    case MCO_SRC_PLL:
    default:
        in_hz = HAL_RCC_GetSysClockFreq(); /* 100 MHz, porque SYSCLK sale del PLL */
        break;
    }
    return in_hz / mco_div;
}

/* Traduce el estado guardado a las constantes de la HAL y lo escribe en RCC->CFGR. */
static void mco_apply(void)
{
    static const uint32_t div_table[5] = {
        RCC_MCODIV_1, RCC_MCODIV_2, RCC_MCODIV_3, RCC_MCODIV_4, RCC_MCODIV_5
    };
    uint32_t source;

    switch (mco_source) {
    case MCO_SRC_HSI:
        source = RCC_MCO1SOURCE_HSI;
        break;
    case MCO_SRC_LSE:
        source = RCC_MCO1SOURCE_LSE;
        break;
    case MCO_SRC_PLL:
    default:
        source = RCC_MCO1SOURCE_PLLCLK;
        break;
    }
    System_ConfigMCO1(source, div_table[mco_div - 1U]);
}
