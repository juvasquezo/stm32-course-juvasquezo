/* Tipos y función para separar una línea recibida por serial en comando y argumentos. */
#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>
#include <stdint.h>

#define CMD_MAX_ARGS  4U

typedef enum {
    CMD_HELP,
    CMD_INFO,
    CMD_M,          /* Velocidad de los dos motores en %. */
    CMD_STOP,       /* Rueda libre. */
    CMD_BRAKE,      /* Freno. */
    CMD_ENC,        /* Cuentas acumuladas de los encoders. */
    CMD_SPEED,      /* Velocidad de cada rueda. */
    CMD_STREAM,     /* Velocidad en vivo cada 100 ms. */
    CMD_TEST,       /* Secuencia automática de prueba. */
    CMD_INV,        /* Invierte el sentido de un motor. */
    CMD_BLINK,      /* Periodo del LED de estado. */
    CMD_SERVO,      /* Ángulo de la dirección. */
    CMD_SERVOUS,    /* Pulso del servo en microsegundos. */
    CMD_VBAT,       /* Voltaje de la batería. */
    CMD_NRF,        /* Prueba del radio nRF24L01. */
    CMD_IMU,        /* Lectura del MPU-6050. */
    CMD_V,          /* Velocidad de las ruedas en cuentas/s con el control PI. */
    CMD_PI,         /* Ganancias y activación del control PI. */
    CMD_ODOM,       /* Posición, rumbo y ruta (odometría). */
    CMD_STATUS,     /* Estado completo del carro. */
    CMD_HOME,       /* Volver al punto de partida por la ruta guardada. */
    CMD_CENTER,     /* Pulso del servo con las ruedas rectas (ajuste en vivo). */
    CMD_UNKNOWN
} cmd_id_t;

typedef struct {
    cmd_id_t    id;       /* Identificador interno del comando reconocido. */
    const char *name;     /* Primera palabra escrita por el usuario. */
    uint8_t     argc;     /* Cantidad de palabras que acompañan al comando. */
    const char *argv[CMD_MAX_ARGS]; /* Direcciones de cada argumento dentro de la misma línea. */
    bool        too_many_args;
} cmd_t;

/* Divide line directamente en memoria; reemplaza separadores por '\0' y devuelve false si está vacía. */
bool cmd_parse(char *line, cmd_t *cmd);

#endif
