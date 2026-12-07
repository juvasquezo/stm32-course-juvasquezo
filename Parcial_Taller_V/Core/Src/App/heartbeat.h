/* Funciones para controlar el LED que indica que el programa sigue funcionando. */
#ifndef HEARTBEAT_H
#define HEARTBEAT_H

#include <stdbool.h>
#include <stdint.h>

#define HEARTBEAT_MIN_MS    50U
#define HEARTBEAT_MAX_MS  5000U

/* Inicializa el temporizador y hace que el LED cambie de estado cada toggle_ms. */
void     heartbeat_init(uint32_t toggle_ms);
/* Cambia el periodo del parpadeo; devuelve false si el valor no es seguro. */
bool     heartbeat_set_period(uint32_t toggle_ms);
uint32_t heartbeat_get_period(void);
/* Invierte el LED de estado; la llama la máquina de estados en el estado BLINK. */
void     heartbeat_toggle(void);

/* Bandera que levanta la interrupción de TIM11 (volatile porque la cambia una ISR). */
extern volatile uint8_t blink_flag;

#endif