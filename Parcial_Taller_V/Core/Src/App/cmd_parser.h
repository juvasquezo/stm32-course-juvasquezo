/* Tipos y función para separar una línea recibida por serial en comando y argumentos. */
#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>
#include <stdint.h>

#define CMD_MAX_ARGS  4U

typedef enum {
    CMD_HELP,
    CMD_INFO,
    CMD_MCOSRC,     /* Fuente del MCO1: HSI, LSE o PLL. */
    CMD_MCODIV,     /* Prescaler del MCO1: 1 a 5. */
    CMD_TIME,       /* Lee la hora del RTC. */
    CMD_SETTIME,    /* Ajusta la hora del RTC. */
    CMD_DATE,       /* Lee la fecha del RTC. */
    CMD_SETDATE,    /* Ajusta la fecha del RTC. */
    CMD_ACAP,       /* Captura 512 muestras del acelerómetro. */
    CMD_ADUMP,      /* Imprime las 512 muestras capturadas. */
    CMD_AREAD,      /* Muestra la última lectura del acelerómetro. */
    CMD_LED,        /* Modo de la tira: auto, manual u off. */
    CMD_LEDCOLOR,   /* Color fijo para el modo manual. */
    CMD_LEDBRIGHT,  /* Brillo máximo de la tira. */
    CMD_SCREEN,     /* Pantalla de la OLED: 1 a 4. */
    CMD_ASTREAM,    /* Envía el acelerómetro en vivo por UART. */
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
