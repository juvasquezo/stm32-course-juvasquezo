/* Analizador de comandos independiente del hardware; solo trabaja con cadenas de texto. */
#include <string.h>
#include "cmd_parser.h"

typedef struct {
    const char *name;
    cmd_id_t    id;
} cmd_entry_t;

/* Esta tabla relaciona lo que escribe el usuario con el identificador usado por el programa. */
static const cmd_entry_t cmd_table[] = {
    { "help",   CMD_HELP   },
    { "info",   CMD_INFO   },
    { "m",      CMD_M      },
    { "stop",   CMD_STOP   },
    { "brake",  CMD_BRAKE  },
    { "enc",    CMD_ENC    },
    { "speed",  CMD_SPEED  },
    { "stream", CMD_STREAM },
    { "test",   CMD_TEST   },
    { "inv",    CMD_INV    },
    { "blink",  CMD_BLINK  },
    { "servo",  CMD_SERVO  },
    { "servous", CMD_SERVOUS },
    { "vbat",   CMD_VBAT   },
    { "nrf",    CMD_NRF    },
    { "imu",    CMD_IMU    },
    { "v",      CMD_V      },
    { "pi",     CMD_PI     },
    { "odom",   CMD_ODOM   },
    { "status", CMD_STATUS },
    { "home",   CMD_HOME   },
    { "center", CMD_CENTER },
};

#define CMD_TABLE_LEN  (sizeof cmd_table / sizeof cmd_table[0])

static bool is_separator(char c);

/* Recorre la línea una sola vez. Cada palabra queda terminada en '\0', por lo que no hace falta copiarla. */
bool cmd_parse(char *line, cmd_t *cmd)
{
    const char *words[CMD_MAX_ARGS + 1U];
    uint8_t word_count = 0U;
    char *cursor = line;

    cmd->too_many_args = false;

    /* Los espacios, tabulaciones y finales de línea separan palabras. */
    while (*cursor != '\0') {
        if (is_separator(*cursor)) {
            *cursor = '\0';
            cursor++;
        } else if (word_count == (CMD_MAX_ARGS + 1U)) {
            cmd->too_many_args = true;
            break;
        } else {
            words[word_count] = cursor;
            word_count++;
            while ((*cursor != '\0') && !is_separator(*cursor)) {
                cursor++;
            }
        }
    }
    if (word_count == 0U) {
        return false;
    }

    /* La primera palabra se busca en la tabla para saber qué acción representa. */
    cmd->name = words[0];
    cmd->id = CMD_UNKNOWN;
    for (size_t i = 0U; i < CMD_TABLE_LEN; i++) {
        if (strcmp(words[0], cmd_table[i].name) == 0) {
            cmd->id = cmd_table[i].id;
            break;
        }
    }

    /* Las demás palabras son argumentos que las funciones de comando interpretarán después. */
    cmd->argc = (uint8_t)(word_count - 1U);
    for (uint8_t i = 0U; i < cmd->argc; i++) {
        cmd->argv[i] = words[i + 1U];
    }
    return true;
}

/* Indica cuáles caracteres separan palabras dentro de una orden serial. */
static bool is_separator(char c)
{
    return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}
