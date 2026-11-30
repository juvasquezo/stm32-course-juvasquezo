/* Punto de entrada del programa. Aquí se inicia el hardware común antes de ejecutar la aplicación elegida. */
#include "stm32f4xx_hal.h"
#include "system.h"
#include "heartbeat.h"
#include "app.h"

int main(void)
{
    /* Prepara la HAL: configura SysTick y deja disponibles sus funciones básicas. */
    HAL_Init();

    /* Selecciona y configura el reloj que utilizarán el núcleo y los periféricos. */
    SystemClock_Config();

    /* El LED cambia de estado cada 250 ms para confirmar que el micro sigue ejecutándose. */
    heartbeat_init(250U);

    /* Cada etapa implementa esta función para preparar UART, DMA u otros recursos propios. */
    app_init();

    /* El programa embebido no termina: atiende su tarea principal de manera continua. */
    while (1) {
        /* La aplicación seleccionada procesa aquí los eventos y datos pendientes. */
        app_loop();
    }
}
