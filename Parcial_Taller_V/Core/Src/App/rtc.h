/* Driver del reloj de tiempo real DS1307 conectado a I2C1 (dirección 0x68). */
#ifndef RTC_H
#define RTC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t s;      /* Segundos 0..59 */
    uint8_t m;      /* Minutos 0..59 */
    uint8_t h;      /* Horas 0..23 (formato de 24 horas) */
    uint8_t dow;    /* Día de la semana 1..7 (1 = domingo) */
    uint8_t d;      /* Día del mes 1..31 */
    uint8_t mo;     /* Mes 1..12 */
    uint8_t y;      /* Año 0..99 (20yy) */
} rtc_t;

/* Verifica que el DS1307 responda. Si su oscilador estaba detenido, lo arranca con la hora de compilación. */
bool rtc_init(void);
/* Lectura bloqueante de los 7 registros (solo al arrancar y al ajustar la hora).
   halted indica si el oscilador está detenido (bit CH). */
bool rtc_read(rtc_t *t, bool *halted);
/* Lee la hora y actualiza la copia guardada (la llama la máquina de estados cada 500 ms). */
void rtc_update(void);
/* Última hora leída correctamente. Devuelve false si el RTC lleva varias lecturas fallidas. */
bool rtc_get_last(rtc_t *t, bool *halted);
/* Diagnóstico: total de lecturas fallidas y código de error de la HAL (0x04 = sin ACK). */
uint32_t rtc_get_errors(void);
uint32_t rtc_get_last_error(void);

/* Cambian solo la hora o solo la fecha; validan los rangos antes de escribir. */
bool rtc_set_time(uint8_t h, uint8_t m, uint8_t s);
bool rtc_set_date(uint8_t d, uint8_t mo, uint8_t y);
const char *rtc_day_name(uint8_t dow);

#endif
