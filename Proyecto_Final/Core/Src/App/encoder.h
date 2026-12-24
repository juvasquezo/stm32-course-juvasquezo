/* Lectura de los encoders de los motores N20 con TIM3 (izquierdo) y TIM4 (derecho) en modo encoder. */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include "motor.h"

#define ENCODER_SAMPLE_MS  100U   /* encoder_update() se llama cada 100 ms. */

void    encoder_init(void);
/* Lee los contadores y calcula la velocidad. Se llama cada ENCODER_SAMPLE_MS. */
void    encoder_update(void);
/* Cuentas acumuladas desde el arranque o desde encoder_reset(). */
int32_t encoder_get_count(motor_side_t side);
/* Velocidad en cuentas por segundo, medida en la última ventana de 100 ms. */
int32_t encoder_get_speed(motor_side_t side);
void    encoder_reset(void);

#endif
