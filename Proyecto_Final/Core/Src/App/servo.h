/* Servo SG90 de la dirección: PWM de 50 Hz con TIM2 en PA15. */
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

#define SERVO_MIN_US     500U    /* Extremos seguros del pulso del SG90. */
#define SERVO_MAX_US    2500U
#define SERVO_CENTER_US 1465U    /* Ruedas derechas (valor al encender; se ajusta con "center"). */

void     servo_init(void);
/* Ancho del pulso en microsegundos; se limita a SERVO_MIN_US..SERVO_MAX_US. */
void     servo_set_us(uint32_t us);
/* Ángulo de -90 a 90 grados respecto al centro (0 = recto). */
void     servo_set_angle(int32_t deg);
uint32_t servo_get_us(void);
/* Centro (ruedas rectas) en us; se puede cambiar en vivo para calibrar. */
void     servo_set_center(uint32_t us);
uint32_t servo_get_center(void);

#endif
