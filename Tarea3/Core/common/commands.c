/* Core/common/commands.c - what each command does; no UART code in this file */
#include <stdio.h>
#include <stdlib.h>
#include "stm32f4xx_hal.h"
#include "commands.h"
#include "pwm.h"
#include "heartbeat.h"

static void cmd_blink(const cmd_t *cmd, char *reply, size_t size);
static void cmd_echo(const cmd_t *cmd, char *reply, size_t size);
static void cmd_pwm(const cmd_t *cmd, char *reply, size_t size);

/* Runs one parsed command and writes its answer into reply (one line).
   The enum + switch makes every call direct: no function pointers. */
void commands_execute(const cmd_t *cmd, char *reply, size_t size)
{
    if (cmd->too_many_args) {
        (void)snprintf(reply, size, "error: too many arguments");
        return;
    }
    switch (cmd->id) {
    case CMD_HELP:
        (void)snprintf(reply, size, "commands: help, info, blink <ms>, echo <text>");
        break;
    case CMD_INFO:
        (void)snprintf(reply, size, "uptime %lu ms, blink %lu ms",
                       (unsigned long)HAL_GetTick(), (unsigned long)heartbeat_get_period());
        break;
    case CMD_BLINK:
        cmd_blink(cmd, reply, size);
        break;
    case CMD_ECHO:
        cmd_echo(cmd, reply, size);
        break;
    case CMD_PWM:
        cmd_pwm(cmd, reply, size);
        break;
    case CMD_UNKNOWN:
    default:
        (void)snprintf(reply, size, "error: unknown command '%s' (type help)", cmd->name);
        break;
    }
}

/* "blink <ms>": checks that the argument is a whole number in the allowed
   range, then changes the heartbeat's period. */
static void cmd_blink(const cmd_t *cmd, char *reply, size_t size)
{
    char *end = NULL;
    long period_ms;

    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: blink <ms>");
        return;
    }
    period_ms = strtol(cmd->argv[0], &end, 10);
    if ((end == cmd->argv[0]) || (*end != '\0')) {
        (void)snprintf(reply, size, "error: '%s' is not a number", cmd->argv[0]);
    } else if ((period_ms < 0L) || !heartbeat_set_period((uint32_t)period_ms)) {
        (void)snprintf(reply, size, "error: blink accepts %u to %u ms",
                       HEARTBEAT_MIN_MS, HEARTBEAT_MAX_MS);
    } else {
        (void)snprintf(reply, size, "ok: blink %ld ms", period_ms);
    }
}

/* "echo <text>": copies the arguments back, separated by one space.
   Stops early if reply is full; the text always ends in '\0'. */
static void cmd_echo(const cmd_t *cmd, char *reply, size_t size)
{
    size_t used = 0U;               /* characters already in reply */

    reply[0] = '\0';                /* no arguments: an empty answer */
    for (uint8_t i = 0U; i < cmd->argc; i++) {
        /* at the first free place: a space (except before word 1), then the word */
        int written = snprintf(&reply[used], size - used, "%s%s",
                               (i == 0U) ? "" : " ", cmd->argv[i]);
        /* snprintf returns how many characters it handled, without the '\0'.
           Negative = error; equal or larger than the room left = cut: stop here */
        if ((written < 0) || ((size_t)written >= (size - used))) {
            break;
        }
        used += (size_t)written;    /* the next word goes right after this one */
    }
}
/* "pwm <percent>": checks that the argument is a whole number from 0 to 100,
   then changes the duty cycle of the PWM output. */
static void cmd_pwm(const cmd_t *cmd, char *reply, size_t size)
{
    char *end = NULL;
    long percent;

    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: pwm <0..100>");
        return;
    }
    percent = strtol(cmd->argv[0], &end, 10);
    if ((end == cmd->argv[0]) || (*end != '\0')) {
        (void)snprintf(reply, size, "error: '%s' is not a number", cmd->argv[0]);
    } else if ((percent < 0L) || (percent > 100L)) {
        (void)snprintf(reply, size, "error: pwm accepts 0 to 100 %%");
    } else if (!pwm_set_duty((uint32_t)percent)) {
        (void)snprintf(reply, size, "error: pwm is not started in this application");
    } else {
        (void)snprintf(reply, size, "ok: pwm %ld %%", percent);
    }
}