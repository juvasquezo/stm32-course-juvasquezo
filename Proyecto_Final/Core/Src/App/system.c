/* Configuración del reloj principal del STM32 y manejo de errores no recuperables.
   Black Pill: cristal HSE de 25 MHz -> PLL -> 100 MHz (probado con el blink de prueba). */
#include "stm32f4xx_hal.h"
#include "system.h"

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 1. Habilitar reloj del controlador de energía y configurar Escala 1 (requerido para 100 MHz) */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* 2. HSE (cristal de 25 MHz de la Black Pill, no bypass) es la fuente del PLL.
          PLL: 25 MHz / M(25) = 1 MHz x N(200) = 200 MHz / P(2) = 100 MHz. */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 25;
    RCC_OscInitStruct.PLL.PLLN       = 200;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /* 3. El PLL (100 MHz) será el reloj del núcleo (SYSCLK). AHB /1 = 100 MHz, APB1 /2 = 50 MHz
          (su máximo) y APB2 /1 = 100 MHz. */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_HCLK   |
                                       RCC_CLOCKTYPE_PCLK1  |
                                       RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    /* 4. A 100 MHz (3.3V) la Flash requiere 3 estados de espera (Wait States) */
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
        Error_Handler();
    }
    /* PA8 ya no se usa como MCO1: ahora es la salida PWM AIN1 del driver de motores. */
}

void Error_Handler(void)
{
    /* Si una inicialización falla, se detienen las interrupciones para no seguir usando hardware incompleto.
       Primero se apagan los motores (STBY = PB12 en bajo) por seguridad. */
    GPIOB->BSRR = GPIO_BSRR_BR12;
    __disable_irq();
    while (1) {
        /* El programa queda aquí para poder identificar el error con el depurador. */
    }
}
