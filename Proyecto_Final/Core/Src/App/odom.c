/* Odometría ("dead reckoning"): cada 100 ms
   1. Distancia: lo que avanzó cada rueda según su encoder, promediado entre las dos
      (d = (dL + dR) / 2 cuentas x MM_PER_COUNT).
   2. Rumbo: el giroscopio Z del MPU-6050 mide cuántos grados por segundo gira el carro;
      multiplicado por 0.1 s da los grados que giró en ese intervalo y se suman (integral).
   3. Posición: x += d cos(rumbo), y += d sin(rumbo).
   El acelerómetro NO se usa para la posición: habría que integrarlo dos veces y el error
   crece muy rápido (en pocos segundos ya son metros). Encoders + giroscopio es lo usual.

   Deriva del giroscopio: aunque el carro esté quieto, el sensor marca unos pocos °/s (bias).
   Cuando las dos ruedas están detenidas se sabe que el carro no gira, así que en ese momento
   se actualiza el bias con un promedio lento y no se integra nada. Al moverse se resta el bias. */
#include <math.h>
#include <stdbool.h>
#include "odom.h"
#include "encoder.h"
#include "imu.h"

/* Calibración: rueda de WHEEL_DIAMETER_MM y COUNTS_PER_REV cuentas por vuelta (x4 del encoder,
   ~140 medidas el 14/12). Pendiente: medir con regla un recorrido largo y ajustar. */
#define WHEEL_DIAMETER_MM   47.0f   /* Ruedas RUE-4712. */
#define COUNTS_PER_REV      140.0f
#define MM_PER_COUNT        ((3.14159265f * WHEEL_DIAMETER_MM) / COUNTS_PER_REV)
#define YAW_SIGN            1.0f    /* Si al girar a la izquierda el rumbo baja, poner -1. */
#define DT_S                0.1f
#define ODOM_STEP_MM        50      /* Se guarda un punto de la ruta cada 5 cm. */
#define DEG_TO_RAD          (3.14159265f / 180.0f)

static float   x_mm = 0.0f;
static float   y_mm = 0.0f;
static float   heading_deg = 0.0f;
static float   gyro_bias = 0.0f;       /* En cuentas del sensor. */
static bool    bias_started = false;
static float   distance_mm = 0.0f;
static int32_t last_count[MOTOR_COUNT];
static uint8_t epoch = 0U;
static odom_point_t path[ODOM_PATH_MAX];
static uint16_t path_len = 0U;

static void path_add(void);

void odom_reset(void)
{
    x_mm = 0.0f;
    y_mm = 0.0f;
    heading_deg = 0.0f;
    distance_mm = 0.0f;
    last_count[MOTOR_LEFT]  = encoder_get_count(MOTOR_LEFT);
    last_count[MOTOR_RIGHT] = encoder_get_count(MOTOR_RIGHT);
    path_len = 0U;
    path_add();         /* El punto de partida (0, 0). */
    epoch++;
}

void odom_update(void)
{
    int32_t cl = encoder_get_count(MOTOR_LEFT);
    int32_t cr = encoder_get_count(MOTOR_RIGHT);
    int32_t dl = cl - last_count[MOTOR_LEFT];
    int32_t dr = cr - last_count[MOTOR_RIGHT];
    float gz = (float)imu_get_latest()->gz;
    float d;

    last_count[MOTOR_LEFT] = cl;
    last_count[MOTOR_RIGHT] = cr;

    if (path_len == 0U) {
        path_add();     /* Primera llamada después del arranque. */
    }

    if ((dl == 0) && (dr == 0)) {
        /* Quieto: se ajusta el bias del giroscopio y no se integra. */
        if (!bias_started) {
            gyro_bias = gz;
            bias_started = true;
        } else {
            gyro_bias = (0.95f * gyro_bias) + (0.05f * gz);
        }
        return;
    }

    /* 131 cuentas = 1 °/s (rango ±250 °/s). */
    heading_deg += YAW_SIGN * ((gz - gyro_bias) / 131.0f) * DT_S;
    if (heading_deg > 180.0f) {
        heading_deg -= 360.0f;
    } else if (heading_deg < -180.0f) {
        heading_deg += 360.0f;
    }

    d = ((float)(dl + dr) * 0.5f) * MM_PER_COUNT;
    x_mm += d * cosf(heading_deg * DEG_TO_RAD);
    y_mm += d * sinf(heading_deg * DEG_TO_RAD);
    distance_mm += fabsf(d);

    /* Nuevo punto de la ruta si ya se alejó ODOM_STEP_MM del último guardado. */
    {
        float ex = x_mm - ((float)path[path_len - 1U].x_cm * 10.0f);
        float ey = y_mm - ((float)path[path_len - 1U].y_cm * 10.0f);

        if (((ex * ex) + (ey * ey)) >= (float)(ODOM_STEP_MM * ODOM_STEP_MM)) {
            path_add();
        }
    }
}

int32_t odom_x_mm(void)
{
    return (int32_t)x_mm;
}

int32_t odom_y_mm(void)
{
    return (int32_t)y_mm;
}

float odom_heading_deg(void)
{
    return heading_deg;
}

int32_t odom_distance_mm(void)
{
    return (int32_t)distance_mm;
}

uint8_t odom_epoch(void)
{
    return epoch;
}

uint16_t odom_path_len(void)
{
    return path_len;
}

const odom_point_t *odom_path(void)
{
    return path;
}

/* Guarda la posición actual en la ruta. Si la lista se llena, se descarta uno de cada dos
   puntos: la ruta completa se conserva, solo con menos detalle. */
static void path_add(void)
{
    if (path_len >= ODOM_PATH_MAX) {
        for (uint16_t i = 0U; i < (ODOM_PATH_MAX / 2U); i++) {
            path[i] = path[2U * i];
        }
        path_len = ODOM_PATH_MAX / 2U;
    }
    path[path_len].x_cm = (int16_t)(x_mm / 10.0f);
    path[path_len].y_cm = (int16_t)(y_mm / 10.0f);
    path_len++;
}

int32_t odom_speed_cms(void)
{
    float cps = (float)(encoder_get_speed(MOTOR_LEFT) + encoder_get_speed(MOTOR_RIGHT)) * 0.5f;

    return (int32_t)((cps * MM_PER_COUNT) / 10.0f);
}
