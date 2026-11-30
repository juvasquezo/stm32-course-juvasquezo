/* Interfaz que ejecuta los comandos ya separados por el analizador de texto. */
#ifndef COMMANDS_H
#define COMMANDS_H

#include <stddef.h>
#include "cmd_parser.h"

/* Ejecuta el comando recibido y escribe su respuesta en reply, sin salto de línea. */
void commands_execute(const cmd_t *cmd, char *reply, size_t reply_size);

#endif
