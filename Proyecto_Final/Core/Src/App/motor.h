/* Control de los dos motores N20 con el driver DRV8833 (PWM de TIM1 a 20 kHz). */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MOTOR_LEFT = 0,     /* Salidas AO1/AO2 del driver. */
    MOTOR_RIGHT = 1,    /* Salidas BO1/BO2 del driver. */
    MOTOR_COUNT
} motor_side_t;

#define MOTOR_MAX_DUTY  100     /* % máximo: sin límite (N20 de 6 V con batería de 7.4-8.4 V: se calientan más). */

void    motor_init(void);
/* percent va de -100 a 100: positivo adelante, negativo atrás. Se limita a MOTOR_MAX_DUTY. */
void    motor_set(motor_side_t side, int32_t percent);
/* Rueda libre (coast): las dos entradas en bajo. */
void    motor_stop_all(void);
/* Freno: las dos entradas en alto, el driver cortocircuita el motor. */
void    motor_brake_all(void);
int32_t motor_get(motor_side_t side);
/* Invierte el sentido de un motor (y de su encoder), porque están montados en espejo. */
void    motor_toggle_invert(motor_side_t side);
bool    motor_is_inverted(motor_side_t side);

#endif
