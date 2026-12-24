/* Volver a home (punto de partida) de dos formas:
   - Por la ruta: el carro graba sus maniobras (cuánto avanzó con cada ángulo de dirección) y para
     volver las repite al revés, en reversa: desanda el recorrido exacto.
   - Directo: con la odometría (encoders + giroscopio) apunta hacia (0, 0) y va derecho. */
#ifndef NAV_H
#define NAV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NAV_TAPE_MAX   1500U   /* Tramos grabados (uno por cada 100 ms con dirección distinta). */

/* Empieza a volver por la ruta. Devuelve false si no hay nada grabado. */
bool     nav_home_start(void);
/* Empieza a volver en línea recta hacia (0, 0). Devuelve false si ya está a menos de 10 cm. */
bool     nav_direct_start(void);
/* true si el regreso en curso es el directo. */
bool     nav_direct_mode(void);
/* Detiene el regreso (joystick, stop, m, v...). Lo que falta se conserva: un nuevo home sigue. */
void     nav_cancel(void);
bool     nav_active(void);
/* Borra la grabación (odom reset: el punto actual pasa a ser el inicio). */
void     nav_clear(void);
uint16_t nav_tape_len(void);
/* Cada 100 ms, después de drive_update(): graba lo que se movió o, si está volviendo, maneja.
   Si hay un mensaje (llegó, se canceló) lo deja en text y devuelve true. */
bool     nav_update(char *text, size_t size);

#endif
