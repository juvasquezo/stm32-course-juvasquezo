/* Driver de la pantalla OLED SSD1306 de 128x64 conectada a I2C1 (el mismo del parcial). */
#ifndef OLED_H
#define OLED_H

#include <stdbool.h>
#include <stdint.h>

/* Busca la pantalla en 0x3C o 0x3D y envía la secuencia de arranque. */
bool oled_init(void);
/* Borra la imagen en memoria (no la pantalla todavía). */
void oled_clear(void);
/* Escribe texto en memoria. scale = 1 da letras de 5x7 píxeles, scale = 2 las duplica. */
void oled_text(int x, int y, const char *s, int scale);
/* Enciende un píxel (x 0..127, y 0..63) en la imagen en memoria. */
void oled_pixel_set(int x, int y);
/* Dibuja una línea horizontal que cruza toda la pantalla en la fila y. */
void oled_hline(int y);
/* Dibuja una barra horizontal llena hasta percent (0..100). */
void oled_bar(int x, int y, int width, int height, uint32_t percent);
/* Envía los 1024 bytes de la imagen a la pantalla por I2C (unos 26 ms a 400 kHz). */
void oled_update(void);
/* Envía solo una página (8 filas, 128 bytes, unos 3 ms a 400 kHz) para no detener la máquina de estados. */
void oled_send_page(uint8_t page);

#endif
