/* Tira de 4 LEDs WS2812 en PB8, controlada con SPI5 (solo MOSI) y DMA. */
#ifndef WS2812_H
#define WS2812_H

#include <stdbool.h>
#include <stdint.h>

#define WS2812_NUM_LEDS  4U

typedef enum {
    LED_MODE_AUTO,      /* Color según la dirección de la aceleración y brillo según su intensidad. */
    LED_MODE_MANUAL,    /* Color fijo elegido con ledcolor. */
    LED_MODE_OFF        /* Tira apagada. */
} led_mode_t;

void        ws2812_init(void);
void        ws2812_set_mode(led_mode_t mode);
led_mode_t  ws2812_get_mode(void);
const char *ws2812_mode_name(led_mode_t mode);
void        ws2812_set_color(uint8_t r, uint8_t g, uint8_t b);
/* Brillo máximo de la tira en porcentaje; devuelve false si es mayor que 100. */
bool        ws2812_set_bright(uint32_t percent);
uint32_t    ws2812_get_bright(void);
/* Color que se envió por última vez y nivel del efecto automático (0..100 %). */
void        ws2812_get_shown(uint8_t *r, uint8_t *g, uint8_t *b);
void        ws2812_get_manual(uint8_t *r, uint8_t *g, uint8_t *b);
uint32_t    ws2812_get_level(void);
/* Brillo real que tiene la tira en este momento, en porcentaje. */
uint32_t    ws2812_get_bright_now(void);
/* La máquina de estados la llama cada 20 ms (evento EV_LED): calcula el color y lo envía. */
void        ws2812_update(void);
/* true mientras el DMA está enviando una trama por SPI (dura unos 180 us). */
bool        ws2812_is_busy(void);

#endif
