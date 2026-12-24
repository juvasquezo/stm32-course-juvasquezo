/* Regreso a home por el recorrido exacto ("cinta" de maniobras).

   GRABAR: cada 100 ms se mide cuánto avanzó el carro (promedio de las cuentas de los dos
   encoders, con signo: + adelante, - atrás) y con qué ángulo estaba el servo. Eso es un tramo:
   { ángulo, cuentas }. Si el ángulo es el mismo del tramo anterior y va en el mismo sentido, se
   suma a ese tramo (así una recta larga ocupa un solo tramo).

   VOLVER: los tramos se recorren del último al primero, cada uno con el MISMO ángulo de servo
   pero en sentido CONTRARIO (si había avanzado, ahora retrocede). Con dirección tipo carro
   (Ackermann), retroceder con el mismo ángulo recorre exactamente el mismo arco, así que el carro
   desanda su camino en reversa sin tener que dar la vuelta. Solo usa los encoders, no el
   giroscopio, por eso se puede probar con las ruedas en el aire.

   DIRECTO: cada 100 ms se calcula hacia dónde está (0, 0) con atan2 y cuánto hay que girar:
   error = ángulo hacia el inicio - rumbo del carro (de odom.c). El servo gira proporcional al
   error (control P, máximo +-25 grados) y el carro avanza despacio; más lento si el error es
   grande. Llega cuando está a menos de 10 cm. Durante el directo se sigue grabando la cinta, así
   que si se cancela a medias, "volver por la ruta" todavía funciona.

   "remaining" = cuántas cuentas le faltan al tramo actual (con el signo del tramo original).
   Cada 100 ms se le suma lo que se movió el carro; el tramo termina cuando llega a 0 o cambia de
   signo. Lo que se haya pasado se arrastra al tramo siguiente, así el error no se acumula. */
#include <math.h>
#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "nav.h"
#include "odom.h"
#include "drive.h"
#include "encoder.h"
#include "servo.h"

#define REPLAY_CPS      1300    /* Velocidad del regreso (cuentas/s, con PI). */
#define SLOW_CPS         900    /* Velocidad cuando faltan menos de SLOW_COUNTS. */
#define SLOW_COUNTS      100
#define NAV_TIMEOUT_MS  180000U /* Seguridad: máximo 3 minutos volviendo. */
#define DIRECT_CPS      1300    /* Velocidad del regreso directo. */
#define DIRECT_TURN_CPS 1000    /* ... con error de rumbo mayor a 60 grados. */
#define DIRECT_REACH_MM  100.0f /* Llegó a menos de 10 cm. */
#define STEER_GAIN       1.0f   /* Grados de servo por grado de error de rumbo. */
#define STEER_SIGN       1.0f   /* +1 si "servo positivo" gira el carro a la izquierda; si no, -1. */
#define RAD_TO_DEG       (180.0f / 3.14159265f)

typedef struct {
    int8_t  steer_deg;      /* Ángulo del servo durante el tramo. */
    int16_t counts;         /* Cuánto avanzó (+) o retrocedió (-). */
} segment_t;

static segment_t tape[NAV_TAPE_MAX];
static uint16_t  tape_len = 0U;
static bool      tape_full = false;    /* Se llenó: avisar una vez. */
static bool      full_warned = false;
static bool      active = false;
static bool      direct = false;    /* true = regreso directo; false = por la ruta. */
static uint16_t  idx = 0U;          /* Tramo que se está deshaciendo. */
static int32_t   remaining = 0;     /* Cuentas que faltan del tramo actual. */
static bool      start_positive = true;
static int32_t   last_count[2];
static uint32_t  start_ms = 0U;
static bool      cancel_msg = false;

static void record(int32_t moved, int8_t steer);
static void finish(void);
static int8_t servo_angle(void);
static bool direct_step(char *text, size_t size);

bool nav_home_start(void)
{
    if (tape_len == 0U) {
        return false;
    }
    idx = (uint16_t)(tape_len - 1U);
    remaining = tape[idx].counts;
    start_positive = remaining > 0;
    direct = false;
    active = true;
    start_ms = HAL_GetTick();
    return true;
}

bool nav_direct_start(void)
{
    float x = (float)odom_x_mm();
    float y = (float)odom_y_mm();

    nav_cancel();
    cancel_msg = false;
    if (sqrtf((x * x) + (y * y)) < DIRECT_REACH_MM) {
        return false;
    }
    direct = true;
    active = true;
    start_ms = HAL_GetTick();
    return true;
}

bool nav_direct_mode(void)
{
    return active && direct;
}

void nav_cancel(void)
{
    if (active) {
        if (!direct) {
            /* Se conserva lo que falta: el tramo actual queda con las cuentas que le faltaban. */
            tape[idx].counts = (int16_t)remaining;
            tape_len = (uint16_t)(idx + 1U);
        }
        finish();
        cancel_msg = true;
    }
}

bool nav_active(void)
{
    return active;
}

void nav_clear(void)
{
    nav_cancel();
    cancel_msg = false;
    tape_len = 0U;
    tape_full = false;
    full_warned = false;
}

uint16_t nav_tape_len(void)
{
    return tape_len;
}

bool nav_update(char *text, size_t size)
{
    int32_t cl = encoder_get_count(MOTOR_LEFT);
    int32_t cr = encoder_get_count(MOTOR_RIGHT);
    int32_t moved = ((cl - last_count[0]) + (cr - last_count[1])) / 2;
    int32_t speed;

    last_count[0] = cl;
    last_count[1] = cr;
    text[0] = '\0';

    if (cancel_msg) {
        cancel_msg = false;
        (void)snprintf(text, size, "[home: cancelled, %u segments left (home continues)]\r\n",
                       (unsigned)tape_len);
        return true;
    }
    if (!active) {
        record(moved, servo_angle());
        if (tape_full) {
            tape_full = false;
            (void)snprintf(text, size, "[home: recording full (%u segments), new moves not saved]\r\n",
                           (unsigned)NAV_TAPE_MAX);
            return true;
        }
        return false;
    }

    if ((HAL_GetTick() - start_ms) > NAV_TIMEOUT_MS) {
        nav_cancel();
        cancel_msg = false;
        (void)snprintf(text, size, "[home: timeout, stopped]\r\n");
        return true;
    }
    if (direct) {
        record(moved, servo_angle());   /* Se sigue grabando por si se cancela. */
        return direct_step(text, size);
    }

    /* Avanzar por la cinta: lo que se movió se descuenta del tramo actual. */
    remaining += moved;
    while ((remaining == 0) || ((remaining > 0) != start_positive)) {
        if (idx == 0U) {
            tape_len = 0U;
            finish();
            (void)snprintf(text, size, "[home: back at the start point]\r\n");
            return true;
        }
        idx--;
        remaining += tape[idx].counts;      /* El sobrante pasa al tramo siguiente. */
        start_positive = remaining > 0;
    }

    /* Sentido contrario al del tramo grabado, mismo ángulo de dirección. */
    speed = ((remaining > 0) ? -1 : 1) *
            ((((remaining > 0) ? remaining : -remaining) < SLOW_COUNTS) ? SLOW_CPS : REPLAY_CPS);
    drive_auto(speed, tape[idx].steer_deg);
    return false;
}

/* Un paso del regreso directo hacia (0, 0). */
static bool direct_step(char *text, size_t size)
{
    float dx = -(float)odom_x_mm();
    float dy = -(float)odom_y_mm();
    float err;
    float steer;

    if (sqrtf((dx * dx) + (dy * dy)) < DIRECT_REACH_MM) {
        nav_clear();            /* Ya está en el inicio: la ruta grabada ya no aplica. */
        (void)snprintf(text, size, "[home direct: arrived at the start point]\r\n");
        return true;
    }
    err = (atan2f(dy, dx) * RAD_TO_DEG) - odom_heading_deg();
    while (err > 180.0f) {
        err -= 360.0f;
    }
    while (err < -180.0f) {
        err += 360.0f;
    }
    steer = STEER_SIGN * STEER_GAIN * err;
    if (steer > (float)STEER_MAX_DEG) {
        steer = (float)STEER_MAX_DEG;
    } else if (steer < -(float)STEER_MAX_DEG) {
        steer = -(float)STEER_MAX_DEG;
    }
    drive_auto((fabsf(err) > 60.0f) ? DIRECT_TURN_CPS : DIRECT_CPS, (int32_t)steer);
    return false;
}

static void record(int32_t moved, int8_t steer)
{
    segment_t *last = (tape_len > 0U) ? &tape[tape_len - 1U] : NULL;

    if (moved == 0) {
        return;
    }
    /* Mismo ángulo y mismo sentido: se alarga el tramo anterior. */
    if ((last != NULL) && (last->steer_deg == steer) && ((last->counts > 0) == (moved > 0)) &&
        ((last->counts + moved) < 32000) && ((last->counts + moved) > -32000)) {
        last->counts = (int16_t)(last->counts + moved);
        return;
    }
    if (tape_len >= NAV_TAPE_MAX) {
        if (!full_warned) {
            tape_full = true;
            full_warned = true;
        }
        return;
    }
    tape[tape_len].steer_deg = steer;
    tape[tape_len].counts = (int16_t)moved;
    tape_len++;
}

static void finish(void)
{
    active = false;
    drive_stop();
    servo_set_angle(0);
}

/* Ángulo actual del servo en grados a partir de su pulso (1500 us = 0, 1000 us = 90 grados),
   redondeado para que servo_set_angle(ángulo) dé el mismo pulso. */
static int8_t servo_angle(void)
{
    int32_t us = (int32_t)servo_get_us() - (int32_t)servo_get_center();
    int32_t half = (us >= 0) ? 500 : -500;

    return (int8_t)(((us * 90) + half) / 1000);
}
