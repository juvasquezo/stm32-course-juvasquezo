/* Lectura del voltaje de la batería con el ADC1 en PA5 (divisor 10k / 3.3k). */
#ifndef VBAT_H
#define VBAT_H

#include <stdint.h>

void     vbat_init(void);
/* Hace una conversión y devuelve el voltaje de la batería en milivoltios. */
uint32_t vbat_read_mv(void);
/* Valor crudo del ADC (0..4095) de la última lectura. */
uint32_t vbat_last_raw(void);
/* Porcentaje aproximado de carga (0..100) de la batería 2S de litio a partir de su voltaje. */
uint32_t vbat_percent(uint32_t mv);

#endif
