/* Pantalla OLED del control: estado, mapa, info del carro y un menú (detalles en screen.c).
   SW izquierdo = abrir/cerrar menú; SW derecho = elegir en el menú o pasar de pantalla. */
#ifndef SCREEN_H
#define SCREEN_H

#include <stdbool.h>

/* Inicializa I2C1 y busca la pantalla. Devuelve false si no está conectada. */
bool screen_init(void);
/* EV_DISPLAY (cada 50 ms): revisa el botón de cambio de pantalla, guarda la posición nueva del
   carro y, si no hay páginas pendientes, dibuja un cuadro nuevo; si las hay, envía la siguiente
   (una página por evento, unos 3 ms). */
void screen_task(void);
/* true mientras el menú está abierto: el control manda acelerador y dirección en 0. */
bool screen_menu_open(void);

#endif
