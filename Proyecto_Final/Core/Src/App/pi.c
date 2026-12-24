/* Control PI de velocidad. Cada 100 ms, para cada rueda:
     error = velocidad deseada - velocidad medida (cuentas/s, de los encoders)
     PWM   = FF + Kp * error + integral,   integral += Ki * error * dt
   - FF (feedforward, "lo que se espera"): el PWM que más o menos da esa velocidad sin carga,
     sacado de la prueba de motores (70 % -> ~3900 cuentas/s). Así el PI solo corrige
     la diferencia, por ejemplo cuando el carro va en el piso o una rueda tiene más fricción.
   - P reacciona al error de ahora; I acumula el error que se queda y lo elimina con el tiempo
     (por eso las dos ruedas terminan a la misma velocidad aunque los motores no sean iguales).
   - Anti-windup: si el PWM ya está en el límite y el error lo empujaría más allá, la integral
     no sigue creciendo; si no, al bajar la orden el motor tardaría en responder. */
#include "pi.h"

static float kp = PI_KP_DEFAULT;
static float ki = PI_KI_DEFAULT;
static float integral[MOTOR_COUNT];

void pi_set_gains(float new_kp, float new_ki)
{
    kp = new_kp;
    ki = new_ki;
    pi_reset();
}

float pi_get_kp(void)
{
    return kp;
}

float pi_get_ki(void)
{
    return ki;
}

void pi_reset(void)
{
    for (uint8_t i = 0U; i < (uint8_t)MOTOR_COUNT; i++) {
        integral[i] = 0.0f;
    }
}

int32_t pi_step(motor_side_t side, int32_t setpoint, int32_t measured, float dt)
{
    const float max = (float)MOTOR_MAX_DUTY;
    float error = (float)(setpoint - measured);
    float ff = ((float)setpoint * max) / (float)PI_FF_CPS_AT_MAX;

    if (setpoint > 0) {
        ff += (float)PI_FF_MIN_PCT;
    } else if (setpoint < 0) {
        ff -= (float)PI_FF_MIN_PCT;
    }
    float out;
    float new_integral;

    if (side >= MOTOR_COUNT) {
        return 0;
    }
    new_integral = integral[side] + (ki * error * dt);
    out = ff + (kp * error) + new_integral;

    /* Saturación y anti-windup. */
    if (out > max) {
        out = max;
        if (error < 0.0f) {
            integral[side] = new_integral;
        }
    } else if (out < -max) {
        out = -max;
        if (error > 0.0f) {
            integral[side] = new_integral;
        }
    } else {
        integral[side] = new_integral;
    }
    return (int32_t)out;
}
