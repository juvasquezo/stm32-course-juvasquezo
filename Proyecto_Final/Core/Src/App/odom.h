/* Odometría: posición (x, y) y rumbo del carro calculados con los encoders y el giroscopio,
   y la ruta recorrida guardada como una lista de puntos para dibujar el mapa en el control.
   (El regreso a home no usa esta lista sino la grabación de maniobras de nav.c.) */
#ifndef ODOM_H
#define ODOM_H

#include <stdbool.h>
#include <stdint.h>

#define ODOM_PATH_MAX   300U    /* Puntos guardados de la ruta (cada ODOM_STEP_MM de recorrido). */

typedef struct {
    int16_t x_cm;
    int16_t y_cm;
} odom_point_t;

/* Se llama cada 100 ms, después de encoder_update() e imu_update(). */
void    odom_update(void);
/* Pone la posición en (0, 0), el rumbo en 0 y borra la ruta. */
void    odom_reset(void);
int32_t odom_x_mm(void);
int32_t odom_y_mm(void);
/* Rumbo en grados: 0 = hacia donde miraba al arrancar, positivo = giro a la izquierda. */
float   odom_heading_deg(void);
/* Distancia total recorrida en mm (siempre suma). */
int32_t odom_distance_mm(void);
/* Cambia en cada odom_reset(): el control lo usa para saber que debe borrar su mapa. */
uint8_t odom_epoch(void);
/* Velocidad de avance del carro en cm/s (promedio de las dos ruedas, negativa en reversa). */
int32_t odom_speed_cms(void);
uint16_t odom_path_len(void);
const odom_point_t *odom_path(void);

#endif
