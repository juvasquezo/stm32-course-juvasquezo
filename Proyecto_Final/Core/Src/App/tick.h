/* Base de tiempo de la máquina de estados: TIM10 interrumpe cada 10 ms y levanta la bandera
   de la tarea periódica de los motores (encoders, failsafe, prueba y stream). */
#ifndef TICK_H
#define TICK_H

#include <stdint.h>

void tick_init(void);

/* Bandera que levanta la ISR de TIM10 (volatile porque la cambia una interrupción). */
extern volatile uint8_t drive_flag;     /* Cada 100 ms: leer encoders y actualizar la prueba. */

#endif
