/* Flujo de cada muestra:
   1. El MPU termina una conversión y pone un pulso en INT (PD2).
   2. EXTI2 genera una interrupción y se pide a I2C2 leer 6 bytes desde el registro 0x3B con DMA.
   3. Al terminar, la HAL llama HAL_I2C_MemRxCpltCallback y ahí se guardan los 3 ejes. */
#include <math.h>
#include "stm32f4xx_hal.h"
#include "mpu6050.h"
#include "i2c_bus.h"

#define MPU_ADDR           (0x68U << 1)
#define MPU_TIMEOUT_MS     50U

/* Registros del MPU-6050 que se usan (ver el mapa de registros del fabricante). */
#define REG_SMPLRT_DIV     0x19U    /* Divisor de la frecuencia de muestreo. */
#define REG_CONFIG         0x1AU    /* Filtro pasa bajos digital (DLPF). */
#define REG_ACCEL_CONFIG   0x1CU    /* Rango del acelerómetro. */
#define REG_INT_PIN_CFG    0x37U    /* Forma del pulso del pin INT. */
#define REG_INT_ENABLE     0x38U    /* Qué evento activa INT. */
#define REG_ACCEL_XOUT_H   0x3BU    /* Primer byte de los datos: XH XL YH YL ZH ZL. */
#define REG_PWR_MGMT_1     0x6BU    /* Encendido y fuente de reloj del sensor. */
#define REG_WHO_AM_I       0x75U    /* Identificación del chip. */

#define MPU_INT_PORT       GPIOD
#define MPU_INT_PIN        GPIO_PIN_2

/* Arreglos de captura: int16_t porque el sensor entrega cada eje como un entero de 16 bits con signo. */
static int16_t accel_x[MPU_SAMPLES];
static int16_t accel_y[MPU_SAMPLES];
static int16_t accel_z[MPU_SAMPLES];

static uint8_t raw[6];                          /* DMA escribe aquí los 6 bytes leídos. */
/* Buffer circular en vivo: siempre guarda las últimas 512 muestras (la gráfica dibuja las
   últimas 128 y la frecuencia en vivo se calcula con las 512). */
static int16_t live_x[MPU_LIVE_SAMPLES];
static int16_t live_y[MPU_LIVE_SAMPLES];
static int16_t live_z[MPU_LIVE_SAMPLES];
static volatile uint16_t live_index = 0U;      /* Posición donde se escribirá la próxima muestra. */

/* Cola (FIFO) para la transmisión en vivo: la ISR escribe en stream_head y la máquina de estados
   lee en stream_tail. Si están iguales, la cola está vacía. Cada lado modifica solo su índice,
   por eso no hace falta deshabilitar interrupciones. */
#define STREAM_LEN  256U
static int16_t stream_x[STREAM_LEN];
static int16_t stream_y[STREAM_LEN];
static int16_t stream_z[STREAM_LEN];
static volatile uint16_t stream_head = 0U;
static volatile uint16_t stream_tail = 0U;
static volatile stream_mode_t stream_mode = STREAM_OFF;
static volatile uint32_t stream_lost_count = 0U;
static volatile int16_t last_x, last_y, last_z; /* Última muestra, se actualiza cada 1 ms. */
static volatile bool     capturing = false;
static volatile uint16_t capture_index = 0U;
static volatile uint32_t sample_count = 0U;     /* Total de muestras recibidas, para medir la frecuencia. */
static volatile uint32_t missed_count = 0U;     /* Pulsos de INT que llegaron con I2C2 aún ocupado. */
static uint32_t rate_hz = 0U;
static bool mpu_ok = false;
volatile uint8_t capture_done_flag = 0;         /* Avisa a la máquina de estados que acap terminó. */

static bool mpu_write(uint8_t reg, uint8_t value);

bool mpu6050_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t who = 0U;

    /* Mientras se configura, el pin INT no debe iniciar lecturas. */
    HAL_NVIC_DisableIRQ(EXTI2_IRQn);
    mpu_ok = false;

    /* Si el sensor no responde a su dirección, no se habilita la interrupción. */
    if (HAL_I2C_Mem_Read(&hi2c2, MPU_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                         &who, 1U, MPU_TIMEOUT_MS) != HAL_OK) {
        i2c_bus_recover(&hi2c2);    /* Deja el bus listo para el siguiente intento. */
        return false;
    }

    /* Sale del modo de bajo consumo y usa el reloj del giroscopio X, más estable que el interno. */
    if (!mpu_write(REG_PWR_MGMT_1, 0x01U)) {
        return false;
    }
    HAL_Delay(10U);
    /* DLPF_CFG = 1: filtro de 184 Hz para el acelerómetro. Con el filtro activo el sensor trabaja a 1 kHz. */
    (void)mpu_write(REG_CONFIG, 0x01U);
    /* Frecuencia de muestreo = 1 kHz / (1 + SMPLRT_DIV) = 1 kHz / (1 + 0) = 1 kHz. */
    (void)mpu_write(REG_SMPLRT_DIV, 0x00U);
    /* AFS_SEL = 0: rango de ±2 g, el más sensible (16384 cuentas por g). */
    (void)mpu_write(REG_ACCEL_CONFIG, 0x00U);
    /* INT activo en alto, push-pull, pulso de 50 us (sin enclavar). */
    (void)mpu_write(REG_INT_PIN_CFG, 0x00U);
    /* DATA_RDY_EN = 1: INT se activa cada vez que hay una muestra nueva. */
    (void)mpu_write(REG_INT_ENABLE, 0x01U);

    /* PD2 como entrada con interrupción por flanco de subida (EXTI línea 2). */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    gpio.Pin  = MPU_INT_PIN;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(MPU_INT_PORT, &gpio);

    /* Misma prioridad que I2C2 y su DMA: una lectura no interrumpe a la otra a medias. */
    HAL_NVIC_SetPriority(EXTI2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
    mpu_ok = true;
    return true;
}

bool mpu6050_is_ok(void)
{
    return mpu_ok;
}

void mpu6050_capture_start(void)
{
    /* Primero se reinicia el índice y luego se activa la captura, para que la interrupción
       empiece siempre a escribir en la posición 0. */
    capturing = false;
    capture_index = 0U;
    capturing = true;
}

bool mpu6050_capture_busy(void)
{
    return capturing;
}

uint16_t mpu6050_capture_count(void)
{
    return capture_index;
}

void mpu6050_get_sample(uint16_t index, int16_t *x, int16_t *y, int16_t *z)
{
    if (index >= MPU_SAMPLES) {
        index = MPU_SAMPLES - 1U;
    }
    *x = accel_x[index];
    *y = accel_y[index];
    *z = accel_z[index];
}

void mpu6050_get_latest(int16_t *x, int16_t *y, int16_t *z)
{
    /* Se copian los tres ejes sin interrupciones para que pertenezcan a la misma muestra. */
    __disable_irq();
    *x = last_x;
    *y = last_y;
    *z = last_z;
    __enable_irq();
}

/* Análisis de la vibración (se ejecuta en la máquina de estados, fuera de las interrupciones).
   Método por cruces por la media, sin FFT, para que sea fácil de explicar:
   1. Para cada eje se calcula la media y el valor pico a pico; el eje con mayor pico a pico es
      el que más vibra (normalmente el que apunta hacia el parlante).
   2. A ese eje se le resta la media y se buscan los cruces de subida (de negativo a positivo).
      Se usa histéresis (un 20 % de la amplitud) para que el ruido no cuente cruces falsos.
   3. Si hay N cruces de subida entre la muestra i1 y la muestra i2, hay N - 1 periodos completos:
      f = (N - 1) * fs / (i2 - i1).  fs es la frecuencia de muestreo medida (unos 984 Hz). */
static mpu_analysis_t analysis;           /* Resultado de la última captura (acap). */
static mpu_analysis_t live_analysis;      /* Resultado de las últimas 512 muestras en vivo. */

/* Análisis común. Los datos se leen como un buffer circular que empieza en start: así sirve
   tanto para la captura (start = 0) como para el buffer en vivo (start = live_index). */
static void analyze_axes(const int16_t *ax, const int16_t *ay, const int16_t *az,
                         uint16_t start, uint16_t len, mpu_analysis_t *out)
{
    const int16_t *axes[3] = {ax, ay, az};
    static const char names[3] = {'X', 'Y', 'Z'};
    int32_t best_p2p = -1, best_mean = 0;
    uint32_t best = 0U;

    for (uint32_t a = 0U; a < 3U; a++) {
        int32_t sum = 0, vmin = 32767, vmax = -32768;

        for (uint32_t i = 0U; i < len; i++) {
            int32_t v = axes[a][(start + i) % len];
            sum += v;
            vmin = (v < vmin) ? v : vmin;
            vmax = (v > vmax) ? v : vmax;
        }
        if ((vmax - vmin) > best_p2p) {
            best_p2p = vmax - vmin;
            best_mean = sum / (int32_t)len;
            best = a;
        }
    }

    out->valid = true;
    out->axis = names[best];
    out->p2p_mg = (best_p2p * 1000) / MPU_LSB_PER_G;
    out->fs_hz = (rate_hz > 0U) ? rate_hz : 1000U;
    out->freq_x10 = 0U;

    /* Con la placa quieta el ruido del sensor da unos 20 mg pico a pico; por debajo de 50 mg
       se considera que no hay vibración y no se calcula frecuencia. */
    if (out->p2p_mg >= 50) {
        int32_t hyst = best_p2p / 5;        /* 20 % de la amplitud pico a pico */
        bool below = false;
        int32_t first = -1, last = -1;
        uint32_t rising = 0U;

        for (uint32_t i = 0U; i < len; i++) {
            int32_t v = axes[best][(start + i) % len] - best_mean;
            if (v < -(hyst / 2)) {
                below = true;               /* La señal bajó claramente de la media. */
            } else if (below && (v > (hyst / 2))) {
                below = false;              /* Subió claramente: es un cruce de subida. */
                if (first < 0) {
                    first = (int32_t)i;
                }
                last = (int32_t)i;
                rising++;
            }
        }
        if ((rising >= 2U) && (last > first)) {
            /* Décimas de Hz: 10 * (N - 1) * fs / (i2 - i1). */
            out->freq_x10 = (10U * (rising - 1U) * out->fs_hz) / (uint32_t)(last - first);
        }
    }
}

void mpu6050_analyze(void)
{
    analyze_axes(accel_x, accel_y, accel_z, 0U, MPU_SAMPLES, &analysis);
}

/* Se llama desde la pantalla en vivo cada 200 ms: analiza las últimas 512 muestras (0.5 s).
   La ISR sigue escribiendo mientras tanto; a lo sumo se mezclan unas pocas muestras viejas
   y nuevas, lo que no cambia la frecuencia. */
const mpu_analysis_t *mpu6050_analyze_live(void)
{
    analyze_axes(live_x, live_y, live_z, live_index, MPU_LIVE_SAMPLES, &live_analysis);
    return &live_analysis;
}

const mpu_analysis_t *mpu6050_get_analysis(void)
{
    return &analysis;
}

void mpu6050_stream_set(stream_mode_t mode)
{
    stream_mode = STREAM_OFF;       /* Se detiene primero para vaciar la cola sin que la ISR escriba. */
    stream_tail = stream_head;
    stream_lost_count = 0U;
    stream_mode = mode;
}

stream_mode_t mpu6050_stream_get(void)
{
    return stream_mode;
}

bool mpu6050_stream_available(void)
{
    return stream_tail != stream_head;
}

bool mpu6050_stream_pop(int16_t *x, int16_t *y, int16_t *z)
{
    if (stream_tail == stream_head) {
        return false;
    }
    *x = stream_x[stream_tail];
    *y = stream_y[stream_tail];
    *z = stream_z[stream_tail];
    stream_tail = (uint16_t)((stream_tail + 1U) % STREAM_LEN);
    return true;
}

uint32_t mpu6050_stream_lost(void)
{
    return stream_lost_count;
}

int32_t mpu6050_get_live_mag_mg(uint16_t index)
{
    /* La más antigua está justo donde se va a escribir la próxima (live_index). */
    uint16_t pos = (uint16_t)((live_index + index) % MPU_LIVE_SAMPLES);
    float fx = (float)live_x[pos];
    float fy = (float)live_y[pos];
    float fz = (float)live_z[pos];

    return (int32_t)((sqrtf((fx * fx) + (fy * fy) + (fz * fz)) * 1000.0f) / (float)MPU_LSB_PER_G);
}

int32_t mpu6050_get_capture_mag_mg(uint16_t index)
{
    float fx, fy, fz;

    if (index >= MPU_SAMPLES) {
        index = MPU_SAMPLES - 1U;
    }
    fx = (float)accel_x[index];
    fy = (float)accel_y[index];
    fz = (float)accel_z[index];
    return (int32_t)((sqrtf((fx * fx) + (fy * fy) + (fz * fz)) * 1000.0f) / (float)MPU_LSB_PER_G);
}

void mpu6050_get_angles(int32_t *roll_deg, int32_t *pitch_deg)
{
    int16_t x, y, z;
    float fx, fy, fz;

    mpu6050_get_latest(&x, &y, &z);
    fx = (float)x;
    fy = (float)y;
    fz = (float)z;
    /* En reposo el sensor solo mide la gravedad, así que su dirección indica la inclinación:
       roll  = atan2(ay, az)              -> giro alrededor del eje X
       pitch = atan2(-ax, raíz(ay² + az²)) -> giro alrededor del eje Y
       atan2f devuelve radianes; 57.2958 = 180 / pi los convierte a grados. */
    *roll_deg  = (int32_t)(atan2f(fy, fz) * 57.2958f);
    *pitch_deg = (int32_t)(atan2f(-fx, sqrtf((fy * fy) + (fz * fz))) * 57.2958f);
}

uint32_t mpu6050_get_rate_hz(void)
{
    return rate_hz;
}

uint32_t mpu6050_get_sample_count(void)
{
    return sample_count;
}

uint32_t mpu6050_get_missed(void)
{
    return missed_count;
}

void mpu6050_rate_update(void)
{
    static uint32_t last_count = 0U;
    uint32_t count_aux = sample_count;

    /* Se llama cada segundo: las muestras que llegaron desde la última vez son la frecuencia en Hz. */
    rate_hz = count_aux - last_count;
    last_count = count_aux;

    /* Si en un segundo no llegó ninguna muestra, el sensor no está funcionando (no respondió al
       arrancar, se desconectó o el bus se trabó). Se libera el bus y se vuelve a configurar. */
    if (rate_hz == 0U) {
        i2c_bus_recover(&hi2c2);
        (void)mpu6050_init();
    }
}

/* Rutinas llamadas por interrupciones. */

/* La línea EXTI2 está conectada a PD2; la HAL limpia la bandera y llama HAL_GPIO_EXTI_Callback. */
void EXTI2_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(MPU_INT_PIN);
}

/* Llega un pulso de INT: hay una muestra nueva. Se pide la lectura y se sale de inmediato;
   el DMA trae los bytes mientras el procesador sigue con otras tareas.
   Esta es la única ISR que hace algo más que levantar una bandera: la lectura debe empezar
   antes de 1 ms, y si esperara a la máquina de estados (por ejemplo, mientras envía una página
   de la pantalla) se perderían muestras. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != MPU_INT_PIN) {
        return;
    }
    /* Si la lectura anterior no ha terminado, esta muestra se pierde y se cuenta. */
    if ((HAL_I2C_GetState(&hi2c2) != HAL_I2C_STATE_READY) ||
        (__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY) != RESET)) {
        missed_count++;
        return;
    }
    if (HAL_I2C_Mem_Read_DMA(&hi2c2, MPU_ADDR, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                             raw, 6U) != HAL_OK) {
        missed_count++;
    }
}

/* El DMA terminó de recibir los 6 bytes (la llama HAL_I2C_MemRxCpltCallback en i2c_bus.c).
   Cada eje llega como byte alto y byte bajo. */
void mpu6050_rx_done(void)
{
    last_x = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    last_y = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    last_z = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
    sample_count++;

    /* Buffer circular: se escribe en live_index y se avanza; al llegar a 512 vuelve a 0. */
    live_x[live_index] = last_x;
    live_y[live_index] = last_y;
    live_z[live_index] = last_z;
    live_index = (uint16_t)((live_index + 1U) % MPU_LIVE_SAMPLES);

    /* Transmisión en vivo: en modo XYZ solo se guarda 1 de cada 4 muestras para no saturar la UART. */
    if (stream_mode != STREAM_OFF) {
        static uint8_t decim = 0U;

        decim++;
        if ((stream_mode == STREAM_MAG) || (decim >= 4U)) {
            uint16_t next = (uint16_t)((stream_head + 1U) % STREAM_LEN);

            decim = 0U;
            if (next == stream_tail) {
                stream_lost_count++;            /* Cola llena: la muestra se descarta. */
            } else {
                stream_x[stream_head] = last_x;
                stream_y[stream_head] = last_y;
                stream_z[stream_head] = last_z;
                stream_head = next;
            }
        }
    }

    if (capturing) {
        accel_x[capture_index] = last_x;
        accel_y[capture_index] = last_y;
        accel_z[capture_index] = last_z;
        capture_index++;
        if (capture_index >= MPU_SAMPLES) {
            capturing = false;      /* Los 512 datos quedan fijos hasta el siguiente acap. */
            capture_done_flag = 1;
        }
    }
}

/* Si I2C2 reporta un error, la HAL lo deja listo de nuevo; solo se cuenta la muestra perdida. */
void mpu6050_rx_error(void)
{
    missed_count++;
}

/* Escritura bloqueante de un registro; solo se usa durante la inicialización. */
static bool mpu_write(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c2, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1U, MPU_TIMEOUT_MS) == HAL_OK;
}
