/* Configuración del reloj principal del STM32 y manejo de errores no recuperables. */
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_flash_ex.h"
#include "stm32f4xx_hal_rcc.h"
#include "system.h"

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 1. Habilitar reloj del controlador de energía y configurar Escala 1 (requerido para 100 MHz) */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* 2. Permitir acceso al Backup Domain para poder encender el cristal externo LSE (32.768 kHz) */
    HAL_PWR_EnableBkUpAccess();

    /* HSI (oscilador interno de 16 MHz, sin cristal) es la fuente del PLL. El LSE se enciende para
       poder verlo en el MCO1. PLL: 16 MHz / M(8) = 2 MHz x N(100) = 200 MHz / P(2) = 100 MHz. */
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSE;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.LSEState            = RCC_LSE_ON;

    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 8;
    RCC_OscInitStruct.PLL.PLLN            = 100;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ            = 4;
        

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /* El PLL (100 MHz) será el reloj del núcleo (SYSCLK). AHB /1 = 100 MHz, APB1 /2 = 50 MHz
       (su máximo) y APB2 /1 = 100 MHz. */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_HCLK   |
                                       RCC_CLOCKTYPE_PCLK1  |
                                       RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    /* A 100 MHz (3.3V) la Flash requiere 3 estados de espera (Wait States) */
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
        Error_Handler();
    }

    /* 5. Activar pin MCO1 (PA8 en AF0) inicialmente con PLL / 4 = 25 MHz */
    HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_PLLCLK, RCC_MCODIV_4);

}


/* Función para ser llamada desde tus comandos UART (Punto 2.2) */
void System_ConfigMCO1(uint32_t source, uint32_t prescaler)
{
    /*
     * source válidos:    RCC_MCO1SOURCE_HSI, RCC_MCO1SOURCE_LSE, RCC_MCO1SOURCE_PLLCLK
     * prescaler válidos: RCC_MCODIV_1, RCC_MCODIV_2, RCC_MCODIV_3, RCC_MCODIV_4, RCC_MCODIV_5
     *
     * Internamente HAL_RCC_MCOConfig:
     *  - Habilita el reloj de GPIOA y configura PA8 como AF0, Push-Pull, Very High Speed.
     *  - Modifica los bits MCO1[22:21] y MCO1PRE[26:24] del registro RCC->CFGR.
     */
    HAL_RCC_MCOConfig(RCC_MCO1, source, prescaler);
}

void Error_Handler(void)
{
    /* Si una inicialización falla, se detienen las interrupciones para no seguir usando hardware incompleto. */
    __disable_irq();
    while (1) {
        /* El programa queda aquí para poder identificar el error con el depurador. */
    }
}