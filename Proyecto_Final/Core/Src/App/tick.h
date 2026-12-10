/* Base de tiempo de la máquina de estados: TIM10 interrumpe cada 10 ms y levanta banderas
   para las tareas periódicas (tira LED, pantalla y medición de la frecuencia del acelerómetro). */
#ifndef TICK_H
#define TICK_H

#include <stdint.h>

void tick_init(void);

/* Banderas que levanta la ISR de TIM10 (volatile porque las cambia una interrupción). */
extern volatile uint8_t led_flag;       /* Cada 20 ms: actualizar la tira LED. */
extern volatile uint8_t display_flag;   /* Cada 200 ms: redibujar la pantalla. */
extern volatile uint8_t rate_flag;      /* Cada 1 s: medir la frecuencia de muestreo. */

#endif
