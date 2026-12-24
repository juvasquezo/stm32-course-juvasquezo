/* Control PI de velocidad de las ruedas (una instancia por motor). */
#ifndef PI_H
#define PI_H

#include <stdint.h>
#include "motor.h"

#define PI_KP_DEFAULT   0.010f  /* % de PWM por cada cuenta/s de error. */
#define PI_KI_DEFAULT   0.020f  /* % de PWM por cada (cuenta/s x segundo) de error acumulado. */
/* Prueba del 14/12: al 70 % sin carga daba ~3900 cuentas/s (~4150 izq, ~3700 der). Se escala
   al límite actual para que el feedforward siga siendo el mismo PWM por cuenta/s. */
#define PI_FF_CPS_AT_MAX ((3900 * MOTOR_MAX_DUTY) / 70)

#define PI_FF_MIN_PCT    20     /* PWM extra para vencer la fricción al arrancar (en el piso no se
                                   movía con menos de ~50 %). Se suma con el signo del setpoint. */

void  pi_set_gains(float kp, float ki);
float pi_get_kp(void);
float pi_get_ki(void);
/* Borra la parte integral (al arrancar, al parar o al cambiar de modo). */
void  pi_reset(void);
/* Un paso del control: velocidad deseada y medida en cuentas/s, dt en segundos.
   Devuelve el PWM en % (-MOTOR_MAX_DUTY..MOTOR_MAX_DUTY). */
int32_t pi_step(motor_side_t side, int32_t setpoint, int32_t measured, float dt);

#endif
