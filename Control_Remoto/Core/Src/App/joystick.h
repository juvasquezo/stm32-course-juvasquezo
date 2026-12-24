/* Los dos joysticks del control, leídos con el ADC1 y el DMA.
   Izquierdo = acelerador (adelante/atrás), derecho = dirección (izquierda/derecha). */
#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdbool.h>
#include <stdint.h>

/* Orden de los canales en el arreglo que llena el DMA (es el orden de conversión del ADC). */
typedef enum {
    JOY_L_X = 0,    /* Joystick izquierdo VRx -> PA1 (ADC1_IN1) */
    JOY_L_Y,        /* Joystick izquierdo VRy -> PA0 (ADC1_IN0) */
    JOY_R_X,        /* Joystick derecho  VRx -> PA7 (ADC1_IN7) */
    JOY_R_Y,        /* Joystick derecho  VRy -> PA6 (ADC1_IN6) */
    JOY_AXES
} joy_axis_t;

/* Configura pines, ADC1 y DMA2, arranca la conversión continua y calibra el centro.
   Los joysticks no se deben tocar durante el arranque (~50 ms). */
void    joystick_init(void);
/* Calcula acelerador y dirección (-100..100, con zona muerta) y lee los botones. */
void    joystick_update(void);
int8_t  joystick_throttle(void);
int8_t  joystick_steer(void);
uint8_t joystick_buttons(void);     /* LINK_BTN_LEFT / LINK_BTN_RIGHT */
/* Valor crudo (0..4095) y centro calibrado de un eje, para imprimirlos y depurar. */
uint16_t joystick_raw(joy_axis_t axis);
uint16_t joystick_center(joy_axis_t axis);
/* false si un eje tenía un centro absurdo al calibrar (joystick desconectado): ese eje manda 0. */
bool    joystick_axis_ok(joy_axis_t axis);

#endif
