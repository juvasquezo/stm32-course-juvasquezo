/* Base de tiempo de la máquina de estados: TIM10 interrumpe cada 10 ms y levanta la bandera
   del enlace: cada 10 ms el control le manda un paquete al carro. */
#ifndef TICK_H
#define TICK_H

#include <stdint.h>

void tick_init(void);

/* Bandera que levanta la ISR de TIM10 (volatile porque la cambia una interrupción). */
extern volatile uint8_t link_flag;
extern volatile uint8_t display_flag;   /* Cada 50 ms: un paso de la pantalla OLED. */

#endif
