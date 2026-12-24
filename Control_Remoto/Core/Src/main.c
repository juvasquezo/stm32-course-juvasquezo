/* Punto de entrada del programa. Aquí se inicia el hardware común antes de ejecutar la aplicación.
   Control remoto del carro (Nucleo-F411RE): puente entre el monitor serial y el radio nRF24. */
#include "stm32f4xx_hal.h"
#include "system.h"
#include "heartbeat.h"
#include "app.h"

int main(void)
{
    /* Prepara la HAL: configura SysTick y deja disponibles sus funciones básicas. */
    HAL_Init();

    /* HSI 16 MHz + PLL = 100 MHz para el núcleo (igual que en el parcial). */
    SystemClock_Config();

    /* TIM11 interrumpe cada 250 ms; la máquina de estados invierte el LED de PH1 (luego se ajusta a 100 o 500 ms según el enlace). */
    heartbeat_init(250U);

    /* UART con DMA, nRF24 (SPI2) y TIM10. */
    app_init();

    /* El programa embebido no termina: cada vuelta ejecuta un paso de la máquina de estados. */
    while (1) {
        app_loop();
    }
}
