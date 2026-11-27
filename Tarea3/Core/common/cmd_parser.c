/* Core/common/cmd_parser.c - no hardware in this file: it also compiles on a PC */
#include <string.h>
#include "cmd_parser.h"

typedef struct {
    const char *name;
    cmd_id_t    id;
} cmd_entry_t;

static const cmd_entry_t cmd_table[] = {
    { "help",  CMD_HELP  },
    { "info",  CMD_INFO  },
    { "blink", CMD_BLINK },
    { "echo",  CMD_ECHO  },
    { "pwm",   CMD_PWM   },
};

#define CMD_TABLE_LEN  (sizeof cmd_table / sizeof cmd_table[0])

static bool is_separator(char c);

/* Splits a line into words, in place: every separator becomes '\0'.
   The first word is looked up in cmd_table; the rest become the arguments.
   Returns false for an empty line. */
bool cmd_parse(char *line, cmd_t *cmd)
{
    const char *words[CMD_MAX_ARGS + 1U];
    uint8_t word_count = 0U;
    char *cursor = line;

    cmd->too_many_args = false;

    /* 1. Split the line into words: every separator becomes '\0' */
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
        return false;                   /* empty line */
    }

    /* 2. Look up the first word in the table */
    cmd->name = words[0];
    cmd->id = CMD_UNKNOWN;
    for (size_t i = 0U; i < CMD_TABLE_LEN; i++) {
        if (strcmp(words[0], cmd_table[i].name) == 0) {
            cmd->id = cmd_table[i].id;
            break;
        }
    }

    /* 3. The remaining words are the arguments */
    cmd->argc = (uint8_t)(word_count - 1U);
    for (uint8_t i = 0U; i < cmd->argc; i++) {
        cmd->argv[i] = words[i + 1U];
    }
    return true;
}

/* True for the characters that separate words: space, tab and line endings. */
static bool is_separator(char c)
{
    return (c == ' ') || (c == '\t') || (c == '\r') || (c == '\n');
}