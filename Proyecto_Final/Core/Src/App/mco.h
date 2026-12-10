/* Control del pin MCO1 (PA8): permite ver por fuera del micro una señal de reloj interna. */
#ifndef MCO_H
#define MCO_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MCO_SRC_HSI,    /* Oscilador interno de 16 MHz. */
    MCO_SRC_LSE,    /* Cristal externo de 32.768 kHz. */
    MCO_SRC_PLL     /* Salida del PLL, 100 MHz. */
} mco_src_t;

/* Deja MCO1 con PLL / 4 = 25 MHz, igual que SystemClock_Config. */
void        mco_init(void);
void        mco_set_source(mco_src_t source);
/* Cambia el prescaler; devuelve false si no está entre 1 y 5. */
bool        mco_set_div(uint32_t div);
mco_src_t   mco_get_source(void);
uint32_t    mco_get_div(void);
const char *mco_source_name(mco_src_t source);
/* Frecuencia esperada en PA8, útil para comparar con el osciloscopio. */
uint32_t    mco_get_out_hz(void);

#endif
