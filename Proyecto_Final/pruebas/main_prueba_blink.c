/* Código de prueba para la Black Pill (STM32F411CEU6).
   Solo verifica que la tarjeta compila, se programa y corre: el cristal HSE de 25 MHz arranca,
   el PLL lleva el núcleo a 100 MHz y el LED de la placa (PC13) parpadea cada 250 ms.
   El main del parcial (app_init/app_loop) quedó guardado en pruebas/main_parcial.c. */
#include "stm32f4xx_hal.h"

/* En la Black Pill el LED azul está en PC13 y se enciende con un 0 (activo en bajo). */
#define LED_PORT  GPIOC
#define LED_PIN   GPIO_PIN_13

/* Variables para mirar con el depurador: cuántas veces ha parpadeado y a qué frecuencia corre. */
volatile uint32_t blink_count = 0;
volatile uint32_t core_clock_hz = 0;

/* Si algo falla en la prueba se queda aquí con el LED fijo encendido, para distinguirlo del parpadeo. */
static void test_error(void)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    __disable_irq();
    while (1) {
    }
}

/* HSE (cristal de 25 MHz de la Black Pill) como fuente del PLL.
   PLL: 25 MHz / M(25) = 1 MHz x N(200) = 200 MHz / P(2) = 100 MHz. */
static void test_clock_config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;              /* Cristal, no bypass. */
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 25;
    osc.PLL.PLLN       = 200;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 4;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        test_error();                             /* El HSE no arrancó. */
    }

    /* AHB /1 = 100 MHz, APB1 /2 = 50 MHz (su máximo), APB2 /1 = 100 MHz. */
    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) {
        test_error();
    }
}

static void led_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);   /* Empieza apagado. */

    gpio.Pin   = LED_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &gpio);
}

int main(void)
{
    HAL_Init();
    led_init();            /* Primero el LED, para poder señalar un error del reloj. */
    test_clock_config();

    core_clock_hz = SystemCoreClock;   /* Debe valer 100000000. */

    while (1) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        blink_count++;
        HAL_Delay(250);
    }
}
