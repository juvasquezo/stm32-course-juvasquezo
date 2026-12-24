/* MPU-6050 en I2C1 (SCL = PB8, SDA = PB9, dirección 0x68). Versión simple del driver del parcial:
   lectura bloqueante bajo demanda (sin INT ni DMA), suficiente para probar el sensor en el carro. */
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#define IMU_LSB_PER_G      16384    /* ±2 g: 16384 cuentas = 1 g (igual que en el parcial). */
#define IMU_LSB_PER_DPS_X10  1310   /* ±250 °/s: 131 cuentas = 1 °/s (x10 para usar enteros). */

typedef struct {
    int16_t ax, ay, az;     /* Aceleración en cuentas. */
    int16_t temp;           /* Temperatura en cuentas del sensor. */
    int16_t gx, gy, gz;     /* Velocidad angular en cuentas. */
} imu_raw_t;

/* Despierta el sensor y lo configura (±2 g, ±250 °/s, filtro 10 Hz). Devuelve false si no responde. */
bool    imu_init(void);
bool    imu_is_ok(void);
/* Devuelve el valor de WHO_AM_I leído al iniciar (0x68 en un MPU-6050 original). */
uint8_t imu_who_am_i(void);
/* Lee los 14 bytes de datos (acelerómetro, temperatura y giroscopio). */
bool    imu_read(imu_raw_t *raw);
/* Lo llama la máquina de estados cada 100 ms: guarda la última lectura. */
void    imu_update(void);
const imu_raw_t *imu_get_latest(void);

#endif
