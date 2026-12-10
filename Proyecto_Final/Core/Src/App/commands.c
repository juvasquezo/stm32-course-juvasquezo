/* Implementación de los comandos. Este archivo prepara respuestas, pero no transmite por UART directamente. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "commands.h"
#include "app.h"
#include "heartbeat.h"
#include "mco.h"
#include "rtc.h"
#include "mpu6050.h"
#include "ws2812.h"
#include "display.h"

static void cmd_info(char *reply, size_t size);
static void cmd_mcosrc(const cmd_t *cmd, char *reply, size_t size);
static void cmd_mcodiv(const cmd_t *cmd, char *reply, size_t size);
static void cmd_time(char *reply, size_t size);
static void cmd_settime(const cmd_t *cmd, char *reply, size_t size);
static void cmd_date(char *reply, size_t size);
static void cmd_setdate(const cmd_t *cmd, char *reply, size_t size);
static void cmd_acap(char *reply, size_t size);
static void cmd_adump(char *reply, size_t size);
static void cmd_aread(char *reply, size_t size);
static void cmd_led(const cmd_t *cmd, char *reply, size_t size);
static void cmd_ledcolor(const cmd_t *cmd, char *reply, size_t size);
static void cmd_ledbright(const cmd_t *cmd, char *reply, size_t size);
static void cmd_screen(const cmd_t *cmd, char *reply, size_t size);
static void cmd_astream(const cmd_t *cmd, char *reply, size_t size);
static bool parse_number(const char *text, long min, long max, long *value);

/* Ejecuta la orden ya analizada y deja una respuesta lista para enviar por el puerto serial. */
void commands_execute(const cmd_t *cmd, char *reply, size_t size)
{
    if (cmd->too_many_args) {
        (void)snprintf(reply, size, "error: too many arguments");
        return;
    }
    switch (cmd->id) {
    case CMD_HELP:
        (void)snprintf(reply, size,
            "commands:\r\n"
            "  help                     this list\r\n"
            "  info                     clocks, mco1, accel rate, led mode\r\n"
            "  mcosrc <hsi|lse|pll>     MCO1 (PA8) source\r\n"
            "  mcodiv <1..5>            MCO1 prescaler\r\n"
            "  time                     read RTC time\r\n"
            "  settime <hh> <mm> <ss>   set RTC time (24 h)\r\n"
            "  date                     read RTC date\r\n"
            "  setdate <dd> <mm> <yy>   set RTC date\r\n"
            "  acap                     capture 512 accel samples at 1 kHz\r\n"
            "  adump                    print the captured samples\r\n"
            "  aread                    last accel sample (mg) and angles\r\n"
            "  astream <off|mag|xyz>    live accel: |a| mg at 1 kHz, or x,y,z at 250 Hz\r\n"
            "  led <auto|manual|off>    led strip mode\r\n"
            "  ledcolor <r> <g> <b>     manual color, 0..255 each\r\n"
            "  ledbright <0..100>       max brightness in %%\r\n"
            "  screen <1..4>            OLED: 1 general, 2 ball, 3 live graph, 4 capture graph");
        break;
    case CMD_INFO:
        cmd_info(reply, size);
        break;
    case CMD_MCOSRC:
        cmd_mcosrc(cmd, reply, size);
        break;
    case CMD_MCODIV:
        cmd_mcodiv(cmd, reply, size);
        break;
    case CMD_TIME:
        cmd_time(reply, size);
        break;
    case CMD_SETTIME:
        cmd_settime(cmd, reply, size);
        break;
    case CMD_DATE:
        cmd_date(reply, size);
        break;
    case CMD_SETDATE:
        cmd_setdate(cmd, reply, size);
        break;
    case CMD_ACAP:
        cmd_acap(reply, size);
        break;
    case CMD_ADUMP:
        cmd_adump(reply, size);
        break;
    case CMD_AREAD:
        cmd_aread(reply, size);
        break;
    case CMD_LED:
        cmd_led(cmd, reply, size);
        break;
    case CMD_LEDCOLOR:
        cmd_ledcolor(cmd, reply, size);
        break;
    case CMD_LEDBRIGHT:
        cmd_ledbright(cmd, reply, size);
        break;
    case CMD_SCREEN:
        cmd_screen(cmd, reply, size);
        break;
    case CMD_ASTREAM:
        cmd_astream(cmd, reply, size);
        break;
    case CMD_UNKNOWN:
    default:
        (void)snprintf(reply, size, "error: unknown command '%s' (type help)", cmd->name);
        break;
    }
}

/* Resumen del sistema: permite verificar los 100 MHz y la configuración actual del MCO1. */
static void cmd_info(char *reply, size_t size)
{
    (void)snprintf(reply, size,
                   "sysclk %lu Hz, hclk %lu Hz, pclk1 %lu Hz, pclk2 %lu Hz\r\n"
                   "mco1 %s / %lu = %lu Hz on PA8\r\n"
                   "accel %lu Hz, missed %lu, led %s, blink %lu ms, uptime %lu ms\r\n"
                   "rtc read errors %lu (last 0x%02lX)",
                   (unsigned long)HAL_RCC_GetSysClockFreq(), (unsigned long)HAL_RCC_GetHCLKFreq(),
                   (unsigned long)HAL_RCC_GetPCLK1Freq(), (unsigned long)HAL_RCC_GetPCLK2Freq(),
                   mco_source_name(mco_get_source()), (unsigned long)mco_get_div(),
                   (unsigned long)mco_get_out_hz(),
                   (unsigned long)mpu6050_get_rate_hz(), (unsigned long)mpu6050_get_missed(),
                   ws2812_mode_name(ws2812_get_mode()), (unsigned long)heartbeat_get_period(),
                   (unsigned long)HAL_GetTick(),
                   (unsigned long)rtc_get_errors(), (unsigned long)rtc_get_last_error());
}

/* Cambia la señal que sale por PA8. Se compara el texto con los tres nombres válidos. */
static void cmd_mcosrc(const cmd_t *cmd, char *reply, size_t size)
{
    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: mcosrc <hsi|lse|pll>");
        return;
    }
    if (strcmp(cmd->argv[0], "hsi") == 0) {
        mco_set_source(MCO_SRC_HSI);
    } else if (strcmp(cmd->argv[0], "lse") == 0) {
        mco_set_source(MCO_SRC_LSE);
    } else if (strcmp(cmd->argv[0], "pll") == 0) {
        mco_set_source(MCO_SRC_PLL);
    } else {
        (void)snprintf(reply, size, "error: '%s' is not hsi, lse or pll", cmd->argv[0]);
        return;
    }
    (void)snprintf(reply, size, "ok: mco1 %s / %lu = %lu Hz",
                   mco_source_name(mco_get_source()), (unsigned long)mco_get_div(),
                   (unsigned long)mco_get_out_hz());
}

static void cmd_mcodiv(const cmd_t *cmd, char *reply, size_t size)
{
    long div;

    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: mcodiv <1..5>");
        return;
    }
    if (!parse_number(cmd->argv[0], 1L, 5L, &div)) {
        (void)snprintf(reply, size, "error: mcodiv accepts 1 to 5");
        return;
    }
    (void)mco_set_div((uint32_t)div);
    (void)snprintf(reply, size, "ok: mco1 %s / %lu = %lu Hz",
                   mco_source_name(mco_get_source()), (unsigned long)mco_get_div(),
                   (unsigned long)mco_get_out_hz());
}

static void cmd_time(char *reply, size_t size)
{
    rtc_t t;
    bool halted;

    if (!rtc_get_last(&t, &halted)) {
        (void)snprintf(reply, size, "error: RTC does not answer");
        return;
    }
    (void)snprintf(reply, size, "time %02u:%02u:%02u%s", t.h, t.m, t.s,
                   halted ? " (oscillator stopped)" : "");
}

static void cmd_settime(const cmd_t *cmd, char *reply, size_t size)
{
    long h, m, s;

    if (cmd->argc != 3U) {
        (void)snprintf(reply, size, "usage: settime <hh> <mm> <ss>");
        return;
    }
    if (!parse_number(cmd->argv[0], 0L, 23L, &h) ||
        !parse_number(cmd->argv[1], 0L, 59L, &m) ||
        !parse_number(cmd->argv[2], 0L, 59L, &s)) {
        (void)snprintf(reply, size, "error: hh 0..23, mm 0..59, ss 0..59");
        return;
    }
    if (!rtc_set_time((uint8_t)h, (uint8_t)m, (uint8_t)s)) {
        (void)snprintf(reply, size, "error: RTC does not answer");
        return;
    }
    (void)snprintf(reply, size, "ok: time %02ld:%02ld:%02ld", h, m, s);
}

static void cmd_date(char *reply, size_t size)
{
    rtc_t t;
    bool halted;

    if (!rtc_get_last(&t, &halted)) {
        (void)snprintf(reply, size, "error: RTC does not answer");
        return;
    }
    (void)snprintf(reply, size, "date %s %02u/%02u/20%02u", rtc_day_name(t.dow), t.d, t.mo, t.y);
}

static void cmd_setdate(const cmd_t *cmd, char *reply, size_t size)
{
    long d, mo, y;

    if (cmd->argc != 3U) {
        (void)snprintf(reply, size, "usage: setdate <dd> <mm> <yy>");
        return;
    }
    if (!parse_number(cmd->argv[0], 1L, 31L, &d) ||
        !parse_number(cmd->argv[1], 1L, 12L, &mo) ||
        !parse_number(cmd->argv[2], 0L, 99L, &y)) {
        (void)snprintf(reply, size, "error: dd 1..31, mm 1..12, yy 0..99");
        return;
    }
    /* rtc_set_date también revisa que el día exista en ese mes (por ejemplo, 31/04 no existe). */
    if (!rtc_set_date((uint8_t)d, (uint8_t)mo, (uint8_t)y)) {
        (void)snprintf(reply, size, "error: invalid date or RTC does not answer");
        return;
    }
    (void)snprintf(reply, size, "ok: date %02ld/%02ld/20%02ld", d, mo, y);
}

/* Inicia la captura; las interrupciones del MPU llenan los arreglos en 512 ms. */
static void cmd_acap(char *reply, size_t size)
{
    mpu6050_capture_start();
    (void)snprintf(reply, size, "ok: capturing %u samples at 1 kHz (wait 0.5 s, then adump)",
                   MPU_SAMPLES);
}

/* La impresión de los 512 datos es larga, así que la hace app.c poco a poco en el ciclo principal. */
static void cmd_adump(char *reply, size_t size)
{
    if (mpu6050_capture_busy()) {
        (void)snprintf(reply, size, "error: capture in progress, try again");
        return;
    }
    if (mpu6050_capture_count() == 0U) {
        (void)snprintf(reply, size, "error: no data, run acap first");
        return;
    }
    (void)snprintf(reply, size, "adump: %u samples, 1 kHz, +-2 g, 16384 counts = 1 g\r\n"
                                "n,x,y,z", mpu6050_capture_count());
    app_dump_start();
}

static void cmd_aread(char *reply, size_t size)
{
    int16_t x, y, z;
    int32_t roll, pitch;

    mpu6050_get_latest(&x, &y, &z);
    mpu6050_get_angles(&roll, &pitch);
    (void)snprintf(reply, size, "accel x %ld mg, y %ld mg, z %ld mg (raw %d %d %d), roll %ld deg, pitch %ld deg",
                   ((long)x * 1000L) / MPU_LSB_PER_G, ((long)y * 1000L) / MPU_LSB_PER_G,
                   ((long)z * 1000L) / MPU_LSB_PER_G, x, y, z, (long)roll, (long)pitch);
}

static void cmd_led(const cmd_t *cmd, char *reply, size_t size)
{
    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: led <auto|manual|off>");
        return;
    }
    if (strcmp(cmd->argv[0], "auto") == 0) {
        ws2812_set_mode(LED_MODE_AUTO);
    } else if (strcmp(cmd->argv[0], "manual") == 0) {
        ws2812_set_mode(LED_MODE_MANUAL);
    } else if (strcmp(cmd->argv[0], "off") == 0) {
        ws2812_set_mode(LED_MODE_OFF);
    } else {
        (void)snprintf(reply, size, "error: '%s' is not auto, manual or off", cmd->argv[0]);
        return;
    }
    (void)snprintf(reply, size, "ok: led %s", ws2812_mode_name(ws2812_get_mode()));
}

/* Guarda el color del modo manual y cambia a ese modo para verlo de inmediato. */
static void cmd_ledcolor(const cmd_t *cmd, char *reply, size_t size)
{
    long r, g, b;

    if (cmd->argc != 3U) {
        (void)snprintf(reply, size, "usage: ledcolor <r> <g> <b>");
        return;
    }
    if (!parse_number(cmd->argv[0], 0L, 255L, &r) ||
        !parse_number(cmd->argv[1], 0L, 255L, &g) ||
        !parse_number(cmd->argv[2], 0L, 255L, &b)) {
        (void)snprintf(reply, size, "error: r, g and b accept 0 to 255");
        return;
    }
    ws2812_set_color((uint8_t)r, (uint8_t)g, (uint8_t)b);
    ws2812_set_mode(LED_MODE_MANUAL);
    (void)snprintf(reply, size, "ok: led manual, color %ld %ld %ld", r, g, b);
}

static void cmd_ledbright(const cmd_t *cmd, char *reply, size_t size)
{
    long percent;

    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: ledbright <0..100>");
        return;
    }
    if (!parse_number(cmd->argv[0], 0L, 100L, &percent)) {
        (void)snprintf(reply, size, "error: ledbright accepts 0 to 100 %%");
        return;
    }
    (void)ws2812_set_bright((uint32_t)percent);
    (void)snprintf(reply, size, "ok: ledbright %ld %%", percent);
}

/* Elige qué pantalla muestra la OLED; la pantalla no cambia sola. */
static void cmd_screen(const cmd_t *cmd, char *reply, size_t size)
{
    static const char *names[4] = {"general", "ball", "live graph", "capture graph"};
    long n;

    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: screen <1..4>");
        return;
    }
    if (!parse_number(cmd->argv[0], 1L, 4L, &n)) {
        (void)snprintf(reply, size, "error: screen accepts 1 to 4");
        return;
    }
    display_set_screen((uint8_t)n);
    (void)snprintf(reply, size, "ok: screen %ld (%s)", n, names[n - 1L]);
}

/* Activa o detiene la transmisión en vivo del acelerómetro. Para detenerla basta escribir
   "astream off" aunque los datos sigan llegando a la pantalla del monitor. */
static void cmd_astream(const cmd_t *cmd, char *reply, size_t size)
{
    if (cmd->argc != 1U) {
        (void)snprintf(reply, size, "usage: astream <off|mag|xyz>");
        return;
    }
    if (strcmp(cmd->argv[0], "off") == 0) {
        (void)snprintf(reply, size, "ok: astream off (%lu samples lost)",
                       (unsigned long)mpu6050_stream_lost());
        mpu6050_stream_set(STREAM_OFF);
    } else if (strcmp(cmd->argv[0], "mag") == 0) {
        (void)snprintf(reply, size, "ok: astream mag, |a| in mg at ~1 kHz (type astream off to stop)");
        mpu6050_stream_set(STREAM_MAG);
    } else if (strcmp(cmd->argv[0], "xyz") == 0) {
        (void)snprintf(reply, size, "ok: astream xyz, x,y,z counts at ~250 Hz, 16384 = 1 g (astream off to stop)");
        mpu6050_stream_set(STREAM_XYZ);
    } else {
        (void)snprintf(reply, size, "error: '%s' is not off, mag or xyz", cmd->argv[0]);
    }
}

/* Convierte texto a número como en la tarea 3 (strtol) y además revisa que esté en el rango. */
static bool parse_number(const char *text, long min, long max, long *value)
{
    char *end = NULL;

    *value = strtol(text, &end, 10);
    if ((end == text) || (*end != '\0')) {
        return false;
    }
    return (*value >= min) && (*value <= max);
}
