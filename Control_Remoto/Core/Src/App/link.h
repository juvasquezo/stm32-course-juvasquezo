/* Enlace por radio del control (Nucleo = PTX). Cada 10 ms manda al carro lo que se escribió en el
   monitor serial (o un byte 0 de consulta si no hay nada) y recibe en el ACK lo que el carro respondió. */
#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

#define LINK_RX_MAX   96U      /* Hasta 3 ACK de 32 bytes en el FIFO del nRF. */

/* La interrupción del pin IRQ (PA4, flanco de bajada) la pone en 1. */
extern volatile uint8_t radio_flag;

void     link_init(void);
/* Agrega bytes escritos por la usuaria a la cola que va hacia el carro. */
void     link_queue(const uint8_t *data, uint16_t length);
/* Cada 10 ms (EV_LINK): manda el siguiente paquete si el anterior ya terminó. */
void     link_send(void);
/* Manda el paquete de manejo (acelerador y dirección -100..100, botones) si el radio está libre. */
void     link_send_drive(int8_t throttle, int8_t steer, uint8_t buttons);
/* EV_RADIO: revisa cómo terminó el envío y copia en data lo que respondió el carro. */
uint16_t link_process(uint8_t *data);
/* Cambios del estado del enlace para informarlos por la UART: 1 = conectado, 2 = perdido, 0 = nada. */
uint8_t  link_event(void);
bool     link_connected(void);
/* Batería del carro en mV y en %; devuelve false si no hay telemetría reciente. */
bool     link_car_mv(uint16_t *mv, uint8_t *pct);
/* true si el carro informa que su control PI de velocidad está activo. */
bool     link_car_pi(void);
/* true si el carro informa que está volviendo a home. */
bool     link_car_home(void);
/* Última posición del carro (cm), rumbo (grados) y época de la odometría. Devuelve cuántas
   telemetrías han llegado, para saber si la posición es nueva. */
uint32_t link_car_pose(int16_t *x_cm, int16_t *y_cm, int16_t *heading_deg, uint8_t *epoch);
/* true si el carro informa que está obedeciendo al joystick. */
bool     link_car_joystick(void);
/* Velocidad del carro en cm/s (negativa en reversa). Devuelve false si la telemetría no es válida. */
bool     link_car_speed(int16_t *cms);

#endif
