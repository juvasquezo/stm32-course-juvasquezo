/* Pantallas que se muestran en la OLED, una a la vez, rotando cada pocos segundos. */
#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdbool.h>
#include <stdint.h>

bool display_init(void);
/* Elige la pantalla: 1 general, 2 bolita, 3 gráfica en tiempo real, 4 gráfica de la captura. */
void display_set_screen(uint8_t screen);
/* Evento EV_DISPLAY (cada 500 ms): dibuja la pantalla que toca en la memoria y deja
   pendientes sus 8 páginas para enviarlas. */
void display_draw(void);
/* true mientras queden páginas por enviar a la OLED. */
bool display_page_pending(void);
/* Evento EV_OLED_PAGE: envía la siguiente página por I2C. */
void display_send_page(void);

#endif
