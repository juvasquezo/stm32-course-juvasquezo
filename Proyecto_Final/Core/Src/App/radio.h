/* Enlace por radio del carro (Black Pill = PRX, siempre escuchando). Lo que llega por radio se
   trata igual que lo que llega por la UART (se arma la línea y se ejecuta el comando), y todo lo
   que el carro escribe por la UART también se pone en una cola que viaja de vuelta en los ACK. */
#ifndef RADIO_H
#define RADIO_H

#include <stdbool.h>
#include <stdint.h>

#define RADIO_RX_MAX   96U     /* Hasta 3 paquetes de 32 bytes en el FIFO del nRF. */

/* La interrupción del pin IRQ (PA4, flanco de bajada) la pone en 1. */
extern volatile uint8_t radio_flag;

/* Configura el nRF como receptor y la interrupción de PA4. nrf24_init() debe llamarse antes. */
void    radio_init(void);
/* Estado RADIO: lee los paquetes que llegaron (devuelve cuántos bytes copió en data) y deja
   cargadas en el nRF las siguientes respuestas para que salgan en los próximos ACK. */
uint16_t radio_process(uint8_t *data);
/* Agrega texto a la cola de respuestas. Si el enlace no está activo se descarta. */
void    radio_queue(const uint8_t *data, uint16_t length);
/* Si llegó un paquete de manejo nuevo lo copia (acelerador y dirección -100..100, botones)
   y devuelve true. */
bool    radio_get_drive(int8_t *throttle, int8_t *steer, uint8_t *buttons);
/* Deja lista la telemetría (paquete de LINK_TELEM_LEN bytes, formato en nrf24.h) para el próximo ACK. */
void    radio_set_telemetry(const uint8_t *packet);
/* true si llegó un paquete del control en el último segundo. */
bool    radio_link_up(void);
/* Lo llama la tarea de 100 ms: si el pin IRQ quedó en bajo sin que se viera el flanco, reintenta. */
void    radio_check(void);
/* Cuántas veces se encontró el nRF reiniciado (caída de voltaje) y se reconfiguró. */
uint32_t radio_reinit_count(void);

#endif
