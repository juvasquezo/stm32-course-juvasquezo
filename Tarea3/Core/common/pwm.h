/* Control de una señal PWM de 1 kHz generada por TIM3 en el pin PA6. */
#ifndef PWM_H
#define PWM_H

#include <stdbool.h>
#include <stdint.h>

/* Prepara el temporizador PWM y comienza con una señal de 0 %. */
void     pwm_init(void);
/* Ajusta el tiempo que la señal permanece en alto, entre 0 y 100 %. */
bool     pwm_set_duty(uint32_t percent);
uint32_t pwm_get_duty(void);

#endif
