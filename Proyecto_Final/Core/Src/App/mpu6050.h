/* Acelerómetro MPU-6050 en I2C2 (dirección 0x68). Su pin INT (PD2) avisa cada 1 ms que
   hay una muestra nueva; la lectura se hace con DMA para no bloquear el programa. */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#define MPU_SAMPLES       512U      /* Tamaño de cada arreglo de captura (uno por eje). */
#define MPU_LSB_PER_G     16384     /* En el rango de ±2 g, 16384 cuentas equivalen a 1 g. */

/* Configura el sensor a 1 kHz y ±2 g, y habilita la interrupción del pin INT. */
bool     mpu6050_init(void);
/* Empieza a llenar los arreglos desde la posición 0 con las siguientes 512 muestras. */
void     mpu6050_capture_start(void);
bool     mpu6050_capture_busy(void);
uint16_t mpu6050_capture_count(void);
/* Lee una muestra guardada en los arreglos. */
void     mpu6050_get_sample(uint16_t index, int16_t *x, int16_t *y, int16_t *z);
/* Última muestra recibida, aunque no se esté capturando. */
void     mpu6050_get_latest(int16_t *x, int16_t *y, int16_t *z);
/* Muestras recibidas en el último segundo; debe dar cerca de 1000. */
uint32_t mpu6050_get_rate_hz(void);
/* Inclinación en grados calculada con la gravedad: roll (giro sobre X) y pitch (giro sobre Y). */
void     mpu6050_get_angles(int32_t *roll_deg, int32_t *pitch_deg);
uint32_t mpu6050_get_missed(void);
/* Total de muestras recibidas desde el arranque. */
uint32_t mpu6050_get_sample_count(void);
/* La máquina de estados la llama cada 1 s (evento EV_RATE) para medir la frecuencia real. */
void     mpu6050_rate_update(void);
/* true si el sensor respondió en la última inicialización. */
bool     mpu6050_is_ok(void);
/* Las llama el callback de I2C2 (en i2c_bus.c) al terminar o fallar una lectura por DMA. */
void     mpu6050_rx_done(void);
void     mpu6050_rx_error(void);

/* Resultado del análisis de la última captura (lo calcula mpu6050_analyze). */
typedef struct {
    bool     valid;         /* true si hay una captura analizada. */
    char     axis;          /* Eje con mayor vibración: 'X', 'Y' o 'Z'. */
    uint32_t freq_x10;      /* Frecuencia dominante en décimas de Hz (473 = 47.3 Hz); 0 si no se detectó. */
    int32_t  p2p_mg;        /* Amplitud pico a pico de ese eje, en mg. */
    uint32_t fs_hz;         /* Frecuencia de muestreo usada en el cálculo. */
} mpu_analysis_t;

/* Analiza los 512 datos capturados: busca el eje que más vibra y mide su frecuencia. */
void     mpu6050_analyze(void);
const mpu_analysis_t *mpu6050_get_analysis(void);
/* Mismo análisis sobre las últimas 512 muestras en vivo (frecuencia en tiempo real). */
const mpu_analysis_t *mpu6050_analyze_live(void);
/* Buffer circular con las últimas 512 muestras, para la pantalla en tiempo real.
   index 0 es la más antigua y 511 la más reciente. Devuelve la magnitud |a| en mg. */
#define MPU_LIVE_SAMPLES  512U
int32_t  mpu6050_get_live_mag_mg(uint16_t index);
/* Magnitud de la aceleración total de la muestra index de la captura, en mg. */
int32_t  mpu6050_get_capture_mag_mg(uint16_t index);

/* Transmisión en vivo por UART (comando astream). A 115200 baudios caben ~11 500 caracteres/s:
   - STREAM_MAG: |a| en mg de cada muestra (1 kHz, unos 6 caracteres por línea).
   - STREAM_XYZ: x,y,z en cuentas de 1 de cada 4 muestras (~250 Hz, unos 20 caracteres por línea). */
typedef enum {
    STREAM_OFF,
    STREAM_MAG,
    STREAM_XYZ
} stream_mode_t;

void          mpu6050_stream_set(stream_mode_t mode);
stream_mode_t mpu6050_stream_get(void);
/* Saca la muestra más antigua de la cola de transmisión en vivo; false si está vacía. */
bool          mpu6050_stream_pop(int16_t *x, int16_t *y, int16_t *z);
bool          mpu6050_stream_available(void);
/* Muestras descartadas porque la cola estaba llena (la UART no alcanzó a enviarlas). */
uint32_t      mpu6050_stream_lost(void);

/* Bandera que levanta la interrupción del DMA cuando se completan las 512 muestras. */
extern volatile uint8_t capture_done_flag;

#endif
