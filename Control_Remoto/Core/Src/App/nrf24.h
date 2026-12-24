/* Radio nRF24L01 por SPI2 (PB13 SCK, PB14 MISO, PB15 MOSI), CSN = PB1, CE = PB0, IRQ = PA4.
   Este mismo archivo se usa en el carro (Black Pill) y en el control (Nucleo): los dos tienen el
   módulo en los mismos pines.

   Enlace: Enhanced ShockBurst con ACK automático, tamaño de paquete dinámico y "ACK payload".
   - La Nucleo es PTX (siempre transmite): manda los bytes que escribe el usuario, o un paquete
     vacío de consulta cuando no hay nada que mandar.
   - La Black Pill es PRX (siempre recibe): su respuesta viaja dentro del ACK del siguiente paquete.
   Así ninguno de los dos tiene que cambiar entre transmitir y recibir. */
#ifndef NRF24_H
#define NRF24_H

#include <stdbool.h>
#include <stdint.h>

/* Registros usados en la prueba. */
#define NRF_REG_CONFIG     0x00U
#define NRF_REG_SETUP_AW   0x03U
#define NRF_REG_RF_CH      0x05U
#define NRF_REG_RF_SETUP   0x06U
#define NRF_REG_STATUS     0x07U
#define NRF_REG_EN_AA      0x01U
#define NRF_REG_EN_RXADDR  0x02U
#define NRF_REG_SETUP_RETR 0x04U
#define NRF_REG_RX_ADDR_P0 0x0AU
#define NRF_REG_TX_ADDR    0x10U
#define NRF_REG_FIFO_STATUS 0x17U
#define NRF_REG_DYNPD      0x1CU
#define NRF_REG_FEATURE    0x1DU

/* Bits del registro STATUS. */
#define NRF_ST_RX_DR       0x40U   /* Llegó un paquete (o un ACK con datos, en PTX). */
#define NRF_ST_TX_DS       0x20U   /* Paquete enviado y confirmado. */
#define NRF_ST_MAX_RT      0x10U   /* Se agotaron los reintentos sin recibir ACK. */
/* Bits de FIFO_STATUS. */
#define NRF_FIFO_TX_FULL   0x20U
#define NRF_FIFO_TX_EMPTY  0x10U
#define NRF_FIFO_RX_EMPTY  0x01U

#define NRF_PAYLOAD_MAX    32U
#define NRF_CHANNEL        76U     /* 2476 MHz, lejos de los canales WiFi más usados. */

/* Paquetes binarios del enlace (los de texto solo llevan letras, así que estos primeros bytes no
   se confunden con un comando escrito).
   - Manejo (control -> carro, cada 20 ms): [0xD1, acelerador, dirección, botones]
       acelerador y dirección son int8_t de -100 a 100; botones: bit 0 = SW izquierdo, bit 1 = SW derecho.
   - Telemetría (carro -> control, en el ACK, cada 200 ms), 14 bytes:
       [0xD2, mV bajo, mV alto, %, estado, época, x bajo, x alto, y bajo, y alto, rumbo bajo, rumbo alto,
        velocidad bajo, velocidad alto]   (velocidad en cm/s, int16_t, negativa en reversa)
       mV y % = batería del carro; estado bit 0 = obedece al joystick, bit 1 = control PI activo, bit 2 = volviendo a home;
       época = cambia cuando se reinicia la odometría; x, y en cm y rumbo en grados (int16_t). */
#define LINK_DRIVE_HDR     0xD1U
#define LINK_DRIVE_LEN     4U
#define LINK_TELEM_HDR     0xD2U
#define LINK_TELEM_LEN     14U
#define LINK_BTN_LEFT      0x01U
#define LINK_BTN_RIGHT     0x02U
#define LINK_ST_JOYSTICK   0x01U
#define LINK_ST_PI         0x02U
#define LINK_ST_HOME       0x04U   /* El carro está volviendo a home. */

/* Configura SPI2 y los pines. Devuelve true si el módulo responde bien a la prueba de escritura y lectura. */
bool    nrf24_init(void);
bool    nrf24_selftest(void);
uint8_t nrf24_read_reg(uint8_t reg);
void    nrf24_write_reg(uint8_t reg, uint8_t value);
/* Nivel del pin IRQ (activo en bajo). */
bool    nrf24_irq_active(void);

/* Configura el enlace: prx = true en el carro (recibe), false en el control (transmite). */
void    nrf24_link_config(bool prx);
uint8_t nrf24_status(void);
void    nrf24_clear_status(uint8_t bits);
/* Lee el paquete más antiguo del FIFO de recepción; devuelve su tamaño (0 si estaba vacío o era inválido). */
uint8_t nrf24_read_payload(uint8_t *data);
/* PTX: carga un paquete y lo envía (pulso en CE). */
void    nrf24_send(const uint8_t *data, uint8_t len);
/* PRX: carga datos que saldrán en el ACK del próximo paquete que llegue. */
void    nrf24_write_ack_payload(const uint8_t *data, uint8_t len);
void    nrf24_flush_tx(void);
void    nrf24_flush_rx(void);
/* Copia los registros del nRF en nrf_regs[] (para el depurador). */
void    nrf24_dump(void);

#endif
