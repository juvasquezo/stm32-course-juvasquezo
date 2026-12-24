/* Todo se maneja con HAL_GetTick() (milisegundos desde el arranque) y se revisa cada 100 ms
   desde la máquina de estados, así que nada aquí bloquea el programa. */
#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "drive.h"
#include "motor.h"
#include "encoder.h"
#include "servo.h"
#include "nrf24.h"
#include "pi.h"

#define TEST_STEP_MS  1000U

typedef struct {
    motor_side_t side;
    int32_t      percent;
} test_step_t;

/* Secuencia del comando test. */
static const test_step_t test_steps[] = {
    { MOTOR_LEFT,   30 }, { MOTOR_LEFT,  -30 }, { MOTOR_LEFT,   60 }, { MOTOR_LEFT,  -60 },
    { MOTOR_RIGHT,  30 }, { MOTOR_RIGHT, -30 }, { MOTOR_RIGHT,  60 }, { MOTOR_RIGHT, -60 },
};
#define TEST_STEPS_LEN  (sizeof test_steps / sizeof test_steps[0])

static uint32_t last_cmd_ms = 0U;       /* Momento del último comando m. */
static bool     timeout_armed = false;  /* true mientras un comando m tenga motores en movimiento. */
static bool     stream_on = false;
static bool     speed_mode = false;     /* true: el PI controla los motores cada 100 ms. */
static bool     pi_on = true;           /* El joystick usa el PI. */
static int32_t  setpoint[MOTOR_COUNT];  /* Velocidad deseada en cuentas/s. */
static bool     joy_active = false;     /* true mientras el carro obedece al joystick. */
static uint32_t joy_last_ms = 0U;       /* Último paquete de manejo con algo distinto de 0. */

static bool     test_active = false;
static uint8_t  test_index = 0U;
static uint32_t test_step_start_ms = 0U;
static int32_t  test_start_count[MOTOR_COUNT];

static void test_begin_step(void);

/* Sale del modo velocidad: el PI deja de mover los motores y su integral se borra. */
static void speed_mode_off(void)
{
    speed_mode = false;
    setpoint[MOTOR_LEFT] = 0;
    setpoint[MOTOR_RIGHT] = 0;
    pi_reset();
}

void drive_set(int32_t left, int32_t right)
{
    test_active = false;            /* Un comando manual cancela la prueba automática. */
    speed_mode_off();
    motor_set(MOTOR_LEFT, left);
    motor_set(MOTOR_RIGHT, right);
    last_cmd_ms = HAL_GetTick();
    timeout_armed = (left != 0) || (right != 0);
}

void drive_set_speed(int32_t left, int32_t right)
{
    test_active = false;
    if (!speed_mode) {
        pi_reset();
    }
    speed_mode = (left != 0) || (right != 0);
    setpoint[MOTOR_LEFT] = left;
    setpoint[MOTOR_RIGHT] = right;
    if (!speed_mode) {
        motor_stop_all();
    }
    last_cmd_ms = HAL_GetTick();
    timeout_armed = speed_mode;
}

void drive_auto(int32_t speed, int32_t steer_deg)
{
    int32_t pwm = (speed > 0) ? NAV_PWM : ((speed < 0) ? -NAV_PWM : 0);

    /* El regreso a home usa PWM fijo (sin PI): en el piso las ruedas solo arrancan con un PWM
       alto, y para desandar la ruta lo que importa son las cuentas recorridas, no la velocidad. */
    test_active = false;
    timeout_armed = false;      /* La navegación se refresca sola cada 100 ms. */
    speed_mode_off();
    motor_set(MOTOR_LEFT, pwm);
    motor_set(MOTOR_RIGHT, pwm);
    servo_set_angle(steer_deg);
}

void drive_pi_enable(bool on)
{
    pi_on = on;
}

bool drive_pi_enabled(void)
{
    return pi_on;
}

int32_t drive_get_setpoint(uint8_t side)
{
    return (speed_mode && (side < (uint8_t)MOTOR_COUNT)) ? setpoint[side] : 0;
}

bool drive_speed_mode(void)
{
    return speed_mode;
}

void drive_stop(void)
{
    test_active = false;
    timeout_armed = false;
    speed_mode_off();
    motor_stop_all();
}

void drive_brake(void)
{
    test_active = false;
    timeout_armed = false;
    speed_mode_off();
    motor_brake_all();
}

/* Acelerador: con PI pide velocidad (joystick a fondo = SPEED_MAX_CPS); sin PI, PWM directo
   (joystick a fondo = MOTOR_MAX_DUTY). Los dos motores igual. Dirección: -100..100 se escala a
   -25..25 grados del servo. Los botones SW ya no actúan aquí: en el control manejan el menú. */
void drive_joystick(int8_t throttle, int8_t steer, uint8_t buttons)
{
    int32_t percent;

    (void)buttons;
    if ((throttle == 0) && (steer == 0)) {
        if (joy_active) {
            /* Se soltaron los joysticks: se para y se enderezan las ruedas, y el control vuelve
               a quedar libre para los comandos de texto. */
            joy_active = false;
            speed_mode_off();
            motor_stop_all();
            servo_set_angle(0);
        }
        return;
    }

    test_active = false;            /* El joystick cancela la prueba y el comando m. */
    timeout_armed = false;
    joy_active = true;
    joy_last_ms = HAL_GetTick();

    if (pi_on) {
        /* Con PI el acelerador pide velocidad; drive_update ajusta el PWM cada 100 ms. */
        if (!speed_mode) {
            pi_reset();
        }
        setpoint[MOTOR_LEFT]  = ((int32_t)throttle * SPEED_MAX_CPS) / 100;
        setpoint[MOTOR_RIGHT] = setpoint[MOTOR_LEFT];
        speed_mode = (throttle != 0);
        if (!speed_mode) {
            pi_reset();
            motor_stop_all();
        }
    } else {
        speed_mode_off();
        percent = ((int32_t)throttle * MOTOR_MAX_DUTY) / 100;
        motor_set(MOTOR_LEFT, percent);
        motor_set(MOTOR_RIGHT, percent);
    }
    servo_set_angle(((int32_t)steer * STEER_MAX_DEG) / 100);
}

bool drive_joystick_active(void)
{
    return joy_active;
}

void drive_test_start(void)
{
    timeout_armed = false;
    speed_mode_off();
    motor_stop_all();
    test_index = 0U;
    test_active = true;
    test_begin_step();
}

bool drive_test_active(void)
{
    return test_active;
}

void drive_stream_set(bool on)
{
    stream_on = on;
}

bool drive_stream_get(void)
{
    return stream_on;
}

bool drive_update(char *text, size_t size)
{
    uint32_t now = HAL_GetTick();
    int len = 0;

    text[0] = '\0';
    encoder_update();

    /* Failsafe: si se dejó de mandar m, se detienen los motores para que el carro no se escape. */
    if (timeout_armed && ((now - last_cmd_ms) >= DRIVE_TIMEOUT_MS)) {
        timeout_armed = false;
        speed_mode_off();
        motor_stop_all();
        len += snprintf(&text[len], size - (size_t)len, "[failsafe: no m/v command for 3 s, motors stopped]\r\n");
    }

    /* Control PI: con las velocidades recién medidas se calcula el PWM de cada rueda. */
    if (speed_mode) {
        const float dt = (float)ENCODER_SAMPLE_MS / 1000.0f;

        motor_set(MOTOR_LEFT, pi_step(MOTOR_LEFT, setpoint[MOTOR_LEFT],
                                      encoder_get_speed(MOTOR_LEFT), dt));
        motor_set(MOTOR_RIGHT, pi_step(MOTOR_RIGHT, setpoint[MOTOR_RIGHT],
                                       encoder_get_speed(MOTOR_RIGHT), dt));
    }

    /* Failsafe del joystick: si dejan de llegar paquetes (control apagado o fuera de alcance),
       se paran los motores y se centra la dirección. */
    if (joy_active && ((now - joy_last_ms) >= JOY_TIMEOUT_MS)) {
        joy_active = false;
        speed_mode_off();
        motor_stop_all();
        servo_set_angle(0);
        len += snprintf(&text[len], size - (size_t)len, "[failsafe: remote lost, motors stopped]\r\n");
    }

    /* Prueba automática: al cumplirse 1 s se informa cuánto contó cada encoder y se pasa al siguiente paso. */
    if (test_active && ((now - test_step_start_ms) >= TEST_STEP_MS)) {
        const test_step_t *step = &test_steps[test_index];
        int32_t dl = encoder_get_count(MOTOR_LEFT) - test_start_count[MOTOR_LEFT];
        int32_t dr = encoder_get_count(MOTOR_RIGHT) - test_start_count[MOTOR_RIGHT];

        len += snprintf(&text[len], size - (size_t)len,
                        "test %s %+ld%%: left %ld counts, right %ld counts in 1 s\r\n",
                        (step->side == MOTOR_LEFT) ? "L" : "R", (long)step->percent,
                        (long)dl, (long)dr);
        test_index++;
        if (test_index >= TEST_STEPS_LEN) {
            test_active = false;
            motor_stop_all();
            len += snprintf(&text[len], size - (size_t)len, "test: done, motors stopped\r\n");
        } else {
            test_begin_step();
        }
    }

    /* Velocidad en vivo: cuentas por segundo de cada rueda y PWM aplicado. */
    if (stream_on && (len >= 0) && ((size_t)len < size)) {
        len += snprintf(&text[len], size - (size_t)len,
                        "spd L %ld R %ld cps | set L %ld R %ld | pwm L %ld R %ld %%\r\n",
                        (long)encoder_get_speed(MOTOR_LEFT), (long)encoder_get_speed(MOTOR_RIGHT),
                        (long)drive_get_setpoint(MOTOR_LEFT), (long)drive_get_setpoint(MOTOR_RIGHT),
                        (long)motor_get(MOTOR_LEFT), (long)motor_get(MOTOR_RIGHT));
    }

    return len > 0;
}

/* Arranca el paso actual: solo gira el motor del paso, el otro queda quieto. */
static void test_begin_step(void)
{
    const test_step_t *step = &test_steps[test_index];

    motor_stop_all();
    motor_set(step->side, step->percent);
    test_start_count[MOTOR_LEFT]  = encoder_get_count(MOTOR_LEFT);
    test_start_count[MOTOR_RIGHT] = encoder_get_count(MOTOR_RIGHT);
    test_step_start_ms = HAL_GetTick();
}
