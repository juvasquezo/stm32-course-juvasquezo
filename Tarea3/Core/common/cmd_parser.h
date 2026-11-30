/* Tipos y función para separar una línea recibida por serial en comando y argumentos. */
#ifndef CMD_PARSER_H
#define CMD_PARSER_H

#include <stdbool.h>
#include <stdint.h>

#define CMD_MAX_ARGS  4U

typedef enum {
    CMD_HELP,
    CMD_INFO,
    CMD_BLINK,
    CMD_ECHO,
    CMD_PWM,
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
