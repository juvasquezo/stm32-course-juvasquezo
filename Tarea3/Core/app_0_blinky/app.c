/* Etapa inicial: solo se usa el LED de heartbeat, sin comunicación serial. */
#include "app.h"
#include "stm32f4xx_hal.h"
#include "heartbeat.h"

void app_init(void)
{
    /* Esperamos unos segundos para distinguir el arranque del parpadeo normal. */
    HAL_Delay(5000U);
    /* El LED cambia de estado cada segundo después de la espera inicial. */
    heartbeat_set_period(1000U);
}

void app_loop(void)
{
    /* En esta etapa no hay tareas adicionales; el temporizador controla el LED. */
}
