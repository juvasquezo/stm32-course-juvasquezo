/* Punto de entrada del programa. Aquí se inicia el hardware común antes de ejecutar la aplicación.
   Esta versión es la prueba del carro por monitor serial (Black Pill): motores, servo, batería y radio.
   El main del parcial quedó en pruebas/main_parcial.c y el blink de prueba en pruebas/main_prueba_blink.c. */
#include "stm32f4xx_hal.h"
#include "system.h"
#include "heartbeat.h"
#include "app.h"

int main(void)
{
    /* Prepara la HAL: configura SysTick y deja disponibles sus funciones básicas. */
    HAL_Init();

    /* HSE 25 MHz + PLL = 100 MHz para el núcleo. */
    SystemClock_Config();

    /* TIM11 interrumpe cada 250 ms; la máquina de estados invierte el LED de estado (PC13). */
    heartbeat_init(250U);

    /* UART con DMA, motores (TIM1), encoders (TIM3/TIM4), servo (TIM2), ADC, nRF24 (SPI2) y TIM10. */
    app_init();

    /* El programa embebido no termina: cada vuelta ejecuta un paso de la máquina de estados. */
    while (1) {
        app_loop();
    }
}
