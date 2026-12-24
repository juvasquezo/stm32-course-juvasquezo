/* Implementación de los comandos de prueba del carro (motores, servo, batería y radio). Igual que en el parcial, este archivo
   solo prepara la respuesta; app.c es quien la transmite por UART. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "commands.h"
#include "heartbeat.h"
#include "motor.h"
#include "encoder.h"
#include "drive.h"
#include "servo.h"
#include "vbat.h"
#include "nrf24.h"
#include "imu.h"
#include "pi.h"
#include "odom.h"
#include "radio.h"
#include "nav.h"

static void cmd_info(char *reply, size_t size);
static void cmd_m(const cmd_t *cmd, char *reply, size_t size);
static void cmd_enc(const cmd_t *cmd, char *reply, size_t size);
static void cmd_speed(char *reply, size_t size);
static void cmd_stream(const cmd_t *cmd, char *reply, size_t size);
static void cmd_inv(const cmd_t *cmd, char *reply, size_t size);
static void cmd_blink(const cmd_t *cmd, char *reply, size_t size);
static void cmd_servo(const cmd_t *cmd, char *reply, size_t size);
static void cmd_servous(const cmd_t *cmd, char *reply, size_t size);
static void cmd_vbat(char *reply, size_t size);
static void cmd_nrf(char *reply, size_t size);
static void cmd_imu(char *reply, size_t size);
static void cmd_v(const cmd_t *cmd, char *reply, size_t size);
static void cmd_pi(const cmd_t *cmd, char *reply, size_t size);
static void cmd_odom(const cmd_t *cmd, char *reply, size_t size);
static void cmd_status(char *reply, size_t size);
static bool parse_number(const char *text, long min, long max, long *value);
static bool parse_float(const char *text, float min, float max, float *value);

/* Ejecuta la orden ya analizada y deja una respuesta lista para enviar por el puerto serial. */
void commands_execute(const cmd_t *cmd, char *reply, size_t size)
{
    if (cmd->too_many_args) {
        (void)snprintf(reply, size, "error: too many arguments");
        return;
    }
    /* Cualquier orden que mueva motores o servo cancela el regreso automático a home. */
    switch (cmd->id) {
    case CMD_M: case CMD_V: case CMD_STOP: case CMD_BRAKE: case CMD_TEST:
    case CMD_SERVO: case CMD_SERVOUS: case CMD_INV:
        nav_cancel();
        break;
    default:
        break;
    }

    switch (cmd->id) {
    case CMD_HELP:
        (void)snprintf(reply, size,
            "commands (car test, put the wheels in the air):\r\n"
            "  help                   this list\r\n"
            "  status                 full car state (link, motors, servo, battery, position)\r\n"
            "  info                   clocks, uptime, motor state\r\n"
            "  m <left> <right>       motor speed in %%, -100..100 (limited to %d%%)\r\n"
            "                         failsafe: motors stop if no new m arrives in 3 s\r\n"
            "  v <left> <right>       wheel speed in counts/s with PI control (+-%d)\r\n"
            "  pi [on|off|<kp> <ki>]  PI gains, or PI on/off for the joystick\r\n"
            "  odom [reset|path]      position, heading and recorded path\r\n"
            "  home                   retrace the exact route in reverse to the start (stop cancels)\r\n"
            "  home direct            go straight to the start using odometry\r\n"
            "  stop                   both motors free (coast)\r\n"
            "  brake                  both motors brake\r\n"
            "  enc [reset]            encoder counts, or set them to 0\r\n"
            "  speed                  wheel speed in counts/s (100 ms window)\r\n"
            "  stream <on|off>        print speed every 100 ms\r\n"
            "  test                   each motor fwd/back at 30%% and 60%%, 1 s each\r\n"
            "  inv <l|r>              invert one motor (and its encoder)\r\n"
            "  servo <-90..90>        steering angle in degrees (0 = straight)\r\n"
            "  servous <500..2500>    servo pulse in us (1500 = center)\r\n"
            "  center [1200..1800]    servo pulse with straight wheels (live trim)\r\n"
            "  vbat                   battery voltage and %% (PA5, calibrated divider)\r\n"
            "  nrf                    nRF24L01 SPI test and registers\r\n"
            "  imu                    MPU-6050: accel (mg), gyro (dps), roll/pitch, temp\r\n"
            "  blink <50..5000>       status LED period in ms",
            MOTOR_MAX_DUTY, SPEED_MAX_CPS);
        break;
    case CMD_INFO:
        cmd_info(reply, size);
        break;
    case CMD_M:
        cmd_m(cmd, reply, size);
        break;
    case CMD_STOP:
        drive_stop();
        (void)snprintf(reply, size, "motors stopped (coast)");
        break;
    case CMD_BRAKE:
        drive_brake();
        (void)snprintf(reply, size, "motors braking");
        break;
    case CMD_ENC:
        cmd_enc(cmd, reply, size);
        break;
    case CMD_SPEED:
        cmd_speed(reply, size);
        break;
    case CMD_STREAM:
        cmd_stream(cmd, reply, size);
        break;
    case CMD_TEST:
        drive_test_start();
        (void)snprintf(reply, size, "test: started, 8 steps of 1 s (type stop to cancel)");
        break;
    case CMD_INV:
        cmd_inv(cmd, reply, size);
        break;
    case CMD_BLINK:
        cmd_blink(cmd, reply, size);
        break;
    case CMD_SERVO:
        cmd_servo(cmd, reply, size);
        break;
    case CMD_SERVOUS:
        cmd_servous(cmd, reply, size);
        break;
    case CMD_VBAT:
        cmd_vbat(reply, size);
        break;
    case CMD_NRF:
        cmd_nrf(reply, size);
        break;
    case CMD_IMU:
        cmd_imu(reply, size);
        break;
    case CMD_V:
        cmd_v(cmd, reply, size);
        break;
    case CMD_PI:
        cmd_pi(cmd, reply, size);
        break;
    case CMD_ODOM:
        cmd_odom(cmd, reply, size);
        break;
    case CMD_STATUS:
        cmd_status(reply, size);
        break;
    case CMD_CENTER:
        {
            long us;

            if ((cmd->argc == 1U) && parse_number(cmd->argv[0], 1200L, 1800L, &us)) {
                servo_set_center((uint32_t)us);
            } else if (cmd->argc != 0U) {
                (void)snprintf(reply, size, "usage: center [1200..1800]");
                break;
            }
            (void)snprintf(reply, size, "servo center %lu us (straight wheels)",
                           (unsigned long)servo_get_center());
        }
        break;
    case CMD_HOME:
        if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "direct") == 0)) {
            if (nav_direct_start()) {
                (void)snprintf(reply, size, "home direct: heading straight to (0, 0) (type stop to cancel)");
            } else {
                (void)snprintf(reply, size, "home direct: already at the start");
            }
        } else if (cmd->argc != 0U) {
            (void)snprintf(reply, size, "usage: home [direct]");
        } else if (nav_home_start()) {
            (void)snprintf(reply, size, "home: retracing %u recorded segments in reverse (type stop to cancel)",
                           (unsigned)nav_tape_len());
        } else {
            (void)snprintf(reply, size, "home: nothing recorded, already at the start");
        }
        break;
    case CMD_UNKNOWN:
    default:
        (void)snprintf(reply, size, "error: unknown command '%s' (type help)", cmd->name);
        break;
    }
}

/* Resumen del sistema: permite verificar los 100 MHz y el estado de los motores. */
static void cmd_info(char *reply, size_t size)
{
    (void)snprintf(reply, size,
                   "sysclk %lu Hz, pclk1 %lu Hz, pclk2 %lu Hz, uptime %lu ms\r\n"
                   "pwm L %ld %% R %ld %%, inverted L %s R %s, test %s, stream %s, blink %lu ms",
                   (unsigned long)HAL_RCC_GetSysClockFreq(), (unsigned long)HAL_RCC_GetPCLK1Freq(),
                   (unsigned long)HAL_RCC_GetPCLK2Freq(), (unsigned long)HAL_GetTick(),
                   (long)motor_get(MOTOR_LEFT), (long)motor_get(MOTOR_RIGHT),
                   motor_is_inverted(MOTOR_LEFT) ? "yes" : "no",
                   motor_is_inverted(MOTOR_RIGHT) ? "yes" : "no",
                   drive_test_active() ? "running" : "off",
                   drive_stream_get() ? "on" : "off",
                   (unsigned long)heartbeat_get_period());
}

static void cmd_m(const cmd_t *cmd, char *reply, size_t size)
{
    long left, right;

    if ((cmd->argc != 2U) || !parse_number(cmd->argv[0], -100, 100, &left) ||
        !parse_number(cmd->argv[1], -100, 100, &right)) {
        (void)snprintf(reply, size, "usage: m <left> <right>, each -100..100");
        return;
    }
    drive_set((int32_t)left, (int32_t)right);
    /* Se informa el valor aplicado, que puede ser menor por el límite de MOTOR_MAX_DUTY. */
    (void)snprintf(reply, size, "pwm L %ld %% R %ld %%", (long)motor_get(MOTOR_LEFT),
                   (long)motor_get(MOTOR_RIGHT));
}

static void cmd_enc(const cmd_t *cmd, char *reply, size_t size)
{
    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "reset") == 0)) {
        encoder_reset();
        (void)snprintf(reply, size, "encoders reset");
    } else if (cmd->argc == 0U) {
        (void)snprintf(reply, size, "enc L %ld R %ld counts",
                       (long)encoder_get_count(MOTOR_LEFT), (long)encoder_get_count(MOTOR_RIGHT));
    } else {
        (void)snprintf(reply, size, "usage: enc [reset]");
    }
}

static void cmd_speed(char *reply, size_t size)
{
    (void)snprintf(reply, size, "spd L %ld R %ld counts/s",
                   (long)encoder_get_speed(MOTOR_LEFT), (long)encoder_get_speed(MOTOR_RIGHT));
}

static void cmd_stream(const cmd_t *cmd, char *reply, size_t size)
{
    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "on") == 0)) {
        drive_stream_set(true);
        (void)snprintf(reply, size, "stream on");
    } else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "off") == 0)) {
        drive_stream_set(false);
        (void)snprintf(reply, size, "stream off");
    } else {
        (void)snprintf(reply, size, "usage: stream <on|off>");
    }
}

static void cmd_inv(const cmd_t *cmd, char *reply, size_t size)
{
    motor_side_t side;

    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "l") == 0)) {
        side = MOTOR_LEFT;
    } else if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "r") == 0)) {
        side = MOTOR_RIGHT;
    } else {
        (void)snprintf(reply, size, "usage: inv <l|r>");
        return;
    }
    motor_toggle_invert(side);
    (void)snprintf(reply, size, "%s motor inverted: %s", (side == MOTOR_LEFT) ? "left" : "right",
                   motor_is_inverted(side) ? "yes" : "no");
}

static void cmd_blink(const cmd_t *cmd, char *reply, size_t size)
{
    long ms;

    if ((cmd->argc != 1U) ||
        !parse_number(cmd->argv[0], (long)HEARTBEAT_MIN_MS, (long)HEARTBEAT_MAX_MS, &ms)) {
        (void)snprintf(reply, size, "usage: blink <%u..%u>", HEARTBEAT_MIN_MS, HEARTBEAT_MAX_MS);
        return;
    }
    (void)heartbeat_set_period((uint32_t)ms);
    (void)snprintf(reply, size, "blink %ld ms", ms);
}

static void cmd_servo(const cmd_t *cmd, char *reply, size_t size)
{
    long deg;

    if ((cmd->argc != 1U) || !parse_number(cmd->argv[0], -90, 90, &deg)) {
        (void)snprintf(reply, size, "usage: servo <-90..90>");
        return;
    }
    servo_set_angle((int32_t)deg);
    (void)snprintf(reply, size, "servo %ld deg (%lu us)", deg, (unsigned long)servo_get_us());
}

static void cmd_servous(const cmd_t *cmd, char *reply, size_t size)
{
    long us;

    if ((cmd->argc != 1U) ||
        !parse_number(cmd->argv[0], (long)SERVO_MIN_US, (long)SERVO_MAX_US, &us)) {
        (void)snprintf(reply, size, "usage: servous <%u..%u>", SERVO_MIN_US, SERVO_MAX_US);
        return;
    }
    servo_set_us((uint32_t)us);
    (void)snprintf(reply, size, "servo %lu us", (unsigned long)servo_get_us());
}

static void cmd_vbat(char *reply, size_t size)
{
    uint32_t mv = vbat_read_mv();

    (void)snprintf(reply, size, "vbat %lu.%02lu V, %lu %% (adc %lu)", (unsigned long)(mv / 1000U),
                   (unsigned long)((mv % 1000U) / 10U), (unsigned long)vbat_percent(mv),
                   (unsigned long)vbat_last_raw());
}

static void cmd_v(const cmd_t *cmd, char *reply, size_t size)
{
    long left, right;

    if ((cmd->argc != 2U) || !parse_number(cmd->argv[0], -SPEED_MAX_CPS, SPEED_MAX_CPS, &left) ||
        !parse_number(cmd->argv[1], -SPEED_MAX_CPS, SPEED_MAX_CPS, &right)) {
        (void)snprintf(reply, size, "usage: v <left> <right>, counts/s, each -%d..%d",
                       SPEED_MAX_CPS, SPEED_MAX_CPS);
        return;
    }
    drive_set_speed((int32_t)left, (int32_t)right);
    (void)snprintf(reply, size, "speed setpoint L %ld R %ld counts/s (PI, failsafe 3 s; use stream on)",
                   left, right);
}

static void cmd_pi(const cmd_t *cmd, char *reply, size_t size)
{
    float kp, ki;

    if (cmd->argc == 1U) {
        if (strcmp(cmd->argv[0], "on") == 0) {
            drive_pi_enable(true);
        } else if (strcmp(cmd->argv[0], "off") == 0) {
            drive_pi_enable(false);
        } else {
            (void)snprintf(reply, size, "usage: pi [on|off|<kp> <ki>]");
            return;
        }
    } else if (cmd->argc == 2U) {
        if (!parse_float(cmd->argv[0], 0.0f, 1.0f, &kp) || !parse_float(cmd->argv[1], 0.0f, 1.0f, &ki)) {
            (void)snprintf(reply, size, "usage: pi <kp> <ki>, each 0..1 (e.g. pi 0.01 0.02)");
            return;
        }
        pi_set_gains(kp, ki);
    } else if (cmd->argc != 0U) {
        (void)snprintf(reply, size, "usage: pi [on|off|<kp> <ki>]");
        return;
    }
    (void)snprintf(reply, size, "pi %s for the joystick, kp %.4f, ki %.4f",
                   drive_pi_enabled() ? "on" : "off", (double)pi_get_kp(), (double)pi_get_ki());
}

static void cmd_odom(const cmd_t *cmd, char *reply, size_t size)
{
    int len;

    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "reset") == 0)) {
        nav_clear();        /* El punto actual pasa a ser el inicio: se borra la grabación. */
        odom_reset();
        (void)snprintf(reply, size, "odometry reset: position (0, 0), heading 0");
        return;
    }
    if ((cmd->argc == 1U) && (strcmp(cmd->argv[0], "path") == 0)) {
        /* Hasta donde quepa en la respuesta; cada punto es "x,y" en cm. */
        const odom_point_t *p = odom_path();
        uint16_t n = odom_path_len();

        len = snprintf(reply, size, "path %u points (cm):", (unsigned)n);
        for (uint16_t i = 0U; (i < n) && (len > 0) && ((size_t)len < (size - 16U)); i++) {
            len += snprintf(&reply[len], size - (size_t)len, "%s%d,%d", ((i % 8U) == 0U) ? "\r\n" : " ",
                            (int)p[i].x_cm, (int)p[i].y_cm);
        }
        return;
    }
    if (cmd->argc != 0U) {
        (void)snprintf(reply, size, "usage: odom [reset|path]");
        return;
    }
    (void)snprintf(reply, size, "x %ld mm, y %ld mm, heading %.1f deg, distance %ld mm, path %u points",
                   (long)odom_x_mm(), (long)odom_y_mm(), (double)odom_heading_deg(),
                   (long)odom_distance_mm(), (unsigned)odom_path_len());
}

/* Todo el estado del carro en una respuesta: lo que pide la rúbrica para la UART. */
static void cmd_status(char *reply, size_t size)
{
    uint32_t mv = vbat_read_mv();

    (void)snprintf(reply, size,
                   "link %s, control %s, pi %s\r\n"
                   "motors: pwm L %ld R %ld %%, speed L %ld R %ld counts/s, setpoint L %ld R %ld\r\n"
                   "servo %lu us, battery %lu.%02lu V (%lu %%)\r\n"
                   "position x %ld y %ld mm, heading %.1f deg, distance %ld mm\r\n"
                   "imu %s, uptime %lu s, radio re-inits %lu",
                   radio_link_up() ? "up" : "down",
                   nav_direct_mode() ? "home direct (auto)" : nav_active() ? "home route (auto)" : (drive_joystick_active() ? "joystick" :
                       (drive_test_active() ? "test" : (drive_speed_mode() ? "speed (v)" : "uart/idle"))),
                   drive_pi_enabled() ? "on" : "off",
                   (long)motor_get(MOTOR_LEFT), (long)motor_get(MOTOR_RIGHT),
                   (long)encoder_get_speed(MOTOR_LEFT), (long)encoder_get_speed(MOTOR_RIGHT),
                   (long)drive_get_setpoint(MOTOR_LEFT), (long)drive_get_setpoint(MOTOR_RIGHT),
                   (unsigned long)servo_get_us(), (unsigned long)(mv / 1000U),
                   (unsigned long)((mv % 1000U) / 10U), (unsigned long)vbat_percent(mv),
                   (long)odom_x_mm(), (long)odom_y_mm(), (double)odom_heading_deg(),
                   (long)odom_distance_mm(), imu_is_ok() ? "ok" : "not found",
                   (unsigned long)(HAL_GetTick() / 1000U), (unsigned long)radio_reinit_count());
}

/* Lee los registros principales del nRF y repite la prueba de escritura y lectura. */
static void cmd_nrf(char *reply, size_t size)
{
    bool ok = nrf24_selftest();

    (void)snprintf(reply, size,
                   "nrf24 spi %s: config 0x%02X, setup_aw 0x%02X, rf_ch %u, rf_setup 0x%02X, "
                   "status 0x%02X, irq %s",
                   ok ? "ok" : "FAIL (check wiring and 3V3)",
                   nrf24_read_reg(NRF_REG_CONFIG), nrf24_read_reg(NRF_REG_SETUP_AW),
                   nrf24_read_reg(NRF_REG_RF_CH), nrf24_read_reg(NRF_REG_RF_SETUP),
                   nrf24_read_reg(NRF_REG_STATUS), nrf24_irq_active() ? "low" : "high");
}

/* Lee el MPU-6050 en ese momento. Los ángulos se calculan con la gravedad, como en el parcial. */
static void cmd_imu(char *reply, size_t size)
{
    imu_raw_t r;
    long ax, ay, az, gx, gy, gz, roll, pitch, temp_x10;

    if (!imu_is_ok() || !imu_read(&r)) {
        (void)snprintf(reply, size, "imu: not responding (who_am_i 0x%02X), check SCL PB8 / SDA PB9",
                       imu_who_am_i());
        return;
    }
    ax = ((long)r.ax * 1000L) / IMU_LSB_PER_G;
    ay = ((long)r.ay * 1000L) / IMU_LSB_PER_G;
    az = ((long)r.az * 1000L) / IMU_LSB_PER_G;
    gx = ((long)r.gx * 10L) / (IMU_LSB_PER_DPS_X10 / 10L);
    gy = ((long)r.gy * 10L) / (IMU_LSB_PER_DPS_X10 / 10L);
    gz = ((long)r.gz * 10L) / (IMU_LSB_PER_DPS_X10 / 10L);
    roll  = (long)(atan2f((float)r.ay, (float)r.az) * 57.2958f);
    pitch = (long)(atan2f(-(float)r.ax, sqrtf(((float)r.ay * (float)r.ay) + ((float)r.az * (float)r.az))) * 57.2958f);
    temp_x10 = ((long)r.temp * 10L) / 340L + 365L;   /* T = raw / 340 + 36.53 °C */
    (void)snprintf(reply, size,
                   "accel %ld %ld %ld mg | gyro %ld.%ld %ld.%ld %ld.%ld dps | roll %ld pitch %ld deg | %ld.%ld C",
                   ax, ay, az,
                   gx / 10L, labs(gx % 10L), gy / 10L, labs(gy % 10L), gz / 10L, labs(gz % 10L),
                   roll, pitch, temp_x10 / 10L, labs(temp_x10 % 10L));
}

/* Convierte texto a número y revisa que esté en el rango permitido. */
static bool parse_float(const char *text, float min, float max, float *value)
{
    char *end = NULL;

    *value = strtof(text, &end);
    if ((end == text) || (*end != '\0')) {
        return false;
    }
    return (*value >= min) && (*value <= max);
}

static bool parse_number(const char *text, long min, long max, long *value)
{
    char *end = NULL;

    *value = strtol(text, &end, 10);
    if ((end == text) || (*end != '\0')) {
        return false;
    }
    return (*value >= min) && (*value <= max);
}
