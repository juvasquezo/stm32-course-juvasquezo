/* Punto de entrada del programa. Aquí se inicia el hardware común antes de ejecutar la aplicación.
   El main de prueba de la OLED y el RTC quedó guardado en pruebas/main_prueba_oled_rtc.c. */
#include "stm32f4xx_hal.h"
#include "system.h"
#include "heartbeat.h"
#include "app.h"

int main(void)
{
    /* Prepara la HAL: configura SysTick y deja disponibles sus funciones básicas. */
    HAL_Init();

    /* HSI + PLL = 100 MHz para el núcleo, enciende el LSE y activa MCO1 en PA8. */
    SystemClock_Config();

    /* TIM11 interrumpe cada 250 ms; la máquina de estados invierte el LED de estado (PH1). */
    heartbeat_init(250U);

    /* UART con DMA, buses I2C, RTC, OLED, acelerómetro, tira LED y base de tiempo TIM10. */
    app_init();

    /* El programa embebido no termina: cada vuelta ejecuta un paso de la máquina de estados. */
    while (1) {
        app_loop();
    }
}
