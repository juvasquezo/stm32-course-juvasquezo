/* Lógica de prueba de los motores: comando con tiempo límite (failsafe), secuencia automática
   de prueba y envío periódico de la velocidad. Usa motor.c y encoder.c. */
#ifndef DRIVE_H
#define DRIVE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DRIVE_TIMEOUT_MS  3000U   /* Si no llega otro comando m en este tiempo, los motores se detienen. */
#define JOY_TIMEOUT_MS     500U   /* Joystick: el control manda cada 20 ms; 500 ms sin paquetes = enlace perdido. */
#define STEER_MAX_DEG       25    /* Dirección a fondo = +-25 grados del servo. */
#define NAV_PWM             80    /* % de PWM fijo con el que se mueve al volver a home. */
#define SPEED_MAX_CPS     5500    /* Acelerador a fondo con PI = 5500 cuentas/s en cada rueda. */

/* Comando m: fija los dos motores (-100..100 %) y reinicia el tiempo del failsafe. */
void drive_set(int32_t left, int32_t right);
/* Comando v: velocidad de cada rueda en cuentas/s con el control PI (mismo failsafe de 3 s). */
void drive_set_speed(int32_t left, int32_t right);
/* true: el joystick usa el PI (velocidad); false: PWM directo como el comando m. */
/* Navegación automática (home): velocidad de las dos ruedas con PI y ángulo del servo. */
void drive_auto(int32_t speed, int32_t steer_deg);
void drive_pi_enable(bool on);
bool drive_pi_enabled(void);
/* Velocidad deseada de una rueda (0 si no está en modo velocidad). */
int32_t drive_get_setpoint(uint8_t side);
bool drive_speed_mode(void);
void drive_stop(void);
void drive_brake(void);
/* Paquete de manejo del control: acelerador y dirección de -100 a 100, botones (nrf24.h).
   Con los joysticks en el centro no se hace nada, para no pisar los comandos de texto (m, servo, test). */
void drive_joystick(int8_t throttle, int8_t steer, uint8_t buttons);
bool drive_joystick_active(void);
/* Comando test: cada motor adelante y atrás a 30 % y 60 %, 1 s cada paso. */
void drive_test_start(void);
bool drive_test_active(void);
void drive_stream_set(bool on);
bool drive_stream_get(void);

/* Se llama cada 100 ms: actualiza encoders, revisa el failsafe y avanza la prueba.
   Si hay algo que imprimir lo deja en text (sin "> ") y devuelve true. */
bool drive_update(char *text, size_t size);

#endif
