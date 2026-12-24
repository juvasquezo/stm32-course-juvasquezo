/* Driver simple del MPU-6050. Reutiliza del parcial (mpu6050.c e i2c_bus.c) la dirección, los
   registros, la escala de ±2 g y la limpieza del bus antes de configurar I2C.
   I2C1 en PB8 (SCL) y PB9 (SDA), AF4, modo rápido a 400 kHz. PB6/PB7 (los pines de I2C1 del parcial)
   ahora son del encoder derecho, por eso se usa la otra pareja de pines de I2C1. */
#include "stm32f4xx_hal.h"
#include "imu.h"
#include "system.h"

#define MPU_ADDR           (0x68U << 1)
#define MPU_TIMEOUT_MS     10U

#define REG_SMPLRT_DIV     0x19U    /* Divisor de la frecuencia de muestreo. */
#define REG_CONFIG         0x1AU    /* Filtro pasa bajos (DLPF). */
#define REG_GYRO_CONFIG    0x1BU    /* Rango del giroscopio. */
#define REG_ACCEL_CONFIG   0x1CU    /* Rango del acelerómetro. */
#define REG_ACCEL_XOUT_H   0x3BU    /* Primer byte de los datos: AX AY AZ TEMP GX GY GZ (14 bytes). */
#define REG_PWR_MGMT_1     0x6BU    /* Encendido y fuente de reloj del sensor. */
#define REG_WHO_AM_I       0x75U    /* Identificación del chip. */

#define SCL_PIN  GPIO_PIN_8
#define SDA_PIN  GPIO_PIN_9

static I2C_HandleTypeDef hi2c_imu;
static bool    imu_ok = false;
static uint8_t who = 0U;
static imu_raw_t latest;            /* Última lectura de imu_update(); se puede ver con el depurador. */
static volatile uint32_t read_errors = 0U;

static bool write_reg(uint8_t reg, uint8_t value);
static void bus_clear(void);

bool imu_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    /* Igual que en el parcial: si el micro se reinició a mitad de una lectura, el MPU puede tener
       SDA en bajo. Unos pulsos de reloj lo obligan a terminar el byte y soltar la línea. */
    bus_clear();

    /* Drenador abierto: los dispositivos solo llevan la línea a 0 y los pull-up la suben. */
    gpio.Pin       = SCL_PIN | SDA_PIN;
    gpio.Mode      = GPIO_MODE_AF_OD;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

    hi2c_imu.Instance             = I2C1;
    hi2c_imu.Init.ClockSpeed      = 400000U;
    hi2c_imu.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c_imu.Init.OwnAddress1     = 0U;
    hi2c_imu.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c_imu.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c_imu.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c_imu.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c_imu) != HAL_OK) {
        Error_Handler();
    }

    imu_ok = false;
    if (HAL_I2C_Mem_Read(&hi2c_imu, MPU_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                         &who, 1U, MPU_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    /* Despertar con el reloj del giroscopio X (más estable), filtro de 10 Hz, 100 muestras/s,
       ±250 °/s y ±2 g. El filtro es de 10 Hz porque el programa lee el sensor cada 100 ms para
       integrar el giro (odometría): con un filtro más abierto cada lectura tendría más ruido. */
    imu_ok = write_reg(REG_PWR_MGMT_1, 0x01U) &&
             write_reg(REG_CONFIG, 0x05U) &&
             write_reg(REG_SMPLRT_DIV, 9U) &&
             write_reg(REG_GYRO_CONFIG, 0x00U) &&
             write_reg(REG_ACCEL_CONFIG, 0x00U);
    return imu_ok;
}

bool imu_is_ok(void)
{
    return imu_ok;
}

uint8_t imu_who_am_i(void)
{
    return who;
}

bool imu_read(imu_raw_t *raw)
{
    uint8_t b[14];

    if (HAL_I2C_Mem_Read(&hi2c_imu, MPU_ADDR, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                         b, sizeof b, MPU_TIMEOUT_MS) != HAL_OK) {
        return false;
    }
    /* Cada valor llega en dos bytes, primero el alto. */
    raw->ax   = (int16_t)((b[0]  << 8) | b[1]);
    raw->ay   = (int16_t)((b[2]  << 8) | b[3]);
    raw->az   = (int16_t)((b[4]  << 8) | b[5]);
    raw->temp = (int16_t)((b[6]  << 8) | b[7]);
    raw->gx   = (int16_t)((b[8]  << 8) | b[9]);
    raw->gy   = (int16_t)((b[10] << 8) | b[11]);
    raw->gz   = (int16_t)((b[12] << 8) | b[13]);
    return true;
}

void imu_update(void)
{
    imu_raw_t raw;

    if (!imu_ok) {
        return;
    }
    if (imu_read(&raw)) {
        latest = raw;
    } else {
        read_errors++;
    }
}

const imu_raw_t *imu_get_latest(void)
{
    return &latest;
}

static bool write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c_imu, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1U, MPU_TIMEOUT_MS) == HAL_OK;
}

/* 9 pulsos en SCL con SDA libre y luego una condición de STOP (como i2c_bus_clear del parcial). */
static void bus_clear(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin   = SCL_PIN | SDA_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOB, SCL_PIN | SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &gpio);

    for (uint8_t i = 0U; i < 9U; i++) {
        HAL_GPIO_WritePin(GPIOB, SCL_PIN, GPIO_PIN_RESET);
        for (volatile uint32_t d = 0U; d < 200U; d++) { }
        HAL_GPIO_WritePin(GPIOB, SCL_PIN, GPIO_PIN_SET);
        for (volatile uint32_t d = 0U; d < 200U; d++) { }
    }
    /* STOP: SDA sube mientras SCL está en alto. */
    HAL_GPIO_WritePin(GPIOB, SDA_PIN, GPIO_PIN_RESET);
    for (volatile uint32_t d = 0U; d < 200U; d++) { }
    HAL_GPIO_WritePin(GPIOB, SDA_PIN, GPIO_PIN_SET);
}
