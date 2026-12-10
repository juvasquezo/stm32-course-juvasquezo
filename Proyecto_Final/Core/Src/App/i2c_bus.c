/* Configuración de I2C1 e I2C2: pines, velocidad, DMA e interrupciones. */
#include "stm32f4xx_hal.h"
#include "i2c_bus.h"
#include "system.h"
#include "mpu6050.h"

I2C_HandleTypeDef hi2c1;                /* Bus de la pantalla y del RTC. */
I2C_HandleTypeDef hi2c2;                /* Bus del acelerómetro. */
static DMA_HandleTypeDef hdma_i2c2_rx;  /* Canal que mueve los bytes leídos del MPU hacia la memoria. */

static void i2c_config(I2C_HandleTypeDef *hi2c, I2C_TypeDef *instance, uint32_t speed_hz);
static void i2c_bus_clear(uint16_t scl_pin, uint16_t sda_pin);
static void i2c_delay(void);

void i2c_bus_init(void)
{
    /* Si el micro se reinició a mitad de una lectura (reset o flasheo), el RTC o el MPU pueden
       haber quedado sosteniendo SDA en bajo, porque ellos no se reinician. Antes de configurar
       I2C se envían pulsos de reloj para que terminen ese byte y suelten la línea. */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    i2c_bus_clear(GPIO_PIN_6, GPIO_PIN_7);     /* I2C1: SCL PB6, SDA PB7 */
    i2c_bus_clear(GPIO_PIN_10, GPIO_PIN_9);    /* I2C2: SCL PB10, SDA PB9 */

    /* El DS1307 solo soporta modo estándar (100 kHz), por eso todo I2C1 trabaja a esa velocidad. */
    i2c_config(&hi2c1, I2C1, 100000U);
    /* El MPU-6050 soporta modo rápido. A 400 kHz una lectura de 6 bytes tarda unos 0.25 ms,
       así que alcanza de sobra para muestrear cada 1 ms. */
    i2c_config(&hi2c2, I2C2, 400000U);
}

/* La HAL llama esta función dentro de HAL_I2C_Init para preparar relojes, pines, DMA y NVIC. */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};

    if (hi2c->Instance == I2C1) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_I2C1_CLK_ENABLE();

        /* PB6 = SCL y PB7 = SDA. I2C usa salidas de drenador abierto: los dispositivos solo
           pueden llevar la línea a 0 y las resistencias pull-up la devuelven a 1. AF4 = I2C1. */
        gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode      = GPIO_MODE_AF_OD;
        gpio.Pull      = GPIO_PULLUP;
        gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF4_I2C1;
        HAL_GPIO_Init(GPIOB, &gpio);

    } else if (hi2c->Instance == I2C2) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_I2C2_CLK_ENABLE();
        __HAL_RCC_DMA1_CLK_ENABLE();

        /* PB10 = SCL usa AF4, pero PB9 = SDA de I2C2 usa AF9 (así lo indica la tabla del datasheet). */
        gpio.Pin       = GPIO_PIN_10;
        gpio.Mode      = GPIO_MODE_AF_OD;
        gpio.Pull      = GPIO_PULLUP;
        gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF4_I2C2;
        HAL_GPIO_Init(GPIOB, &gpio);
        gpio.Pin       = GPIO_PIN_9;
        gpio.Alternate = GPIO_AF9_I2C2;
        HAL_GPIO_Init(GPIOB, &gpio);

        /* DMA1 Stream2 canal 7 corresponde a I2C2_RX. El registro de datos de I2C queda fijo
           y la memoria avanza un byte por cada dato leído del acelerómetro. */
        hdma_i2c2_rx.Instance                 = DMA1_Stream2;
        hdma_i2c2_rx.Init.Channel             = DMA_CHANNEL_7;
        hdma_i2c2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
        hdma_i2c2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
        hdma_i2c2_rx.Init.MemInc              = DMA_MINC_ENABLE;
        hdma_i2c2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
        hdma_i2c2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
        hdma_i2c2_rx.Init.Mode                = DMA_NORMAL;
        hdma_i2c2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
        hdma_i2c2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&hdma_i2c2_rx) != HAL_OK) {
            Error_Handler();
        }
        __HAL_LINKDMA(hi2c, hdmarx, hdma_i2c2_rx);

        /* Prioridad 1: el muestreo a 1 kHz es lo más sensible al tiempo en todo el proyecto.
           I2C necesita sus interrupciones de evento y error para enviar la dirección y el registro
           antes de que DMA reciba los datos. */
        HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
        HAL_NVIC_SetPriority(I2C2_EV_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
        HAL_NVIC_SetPriority(I2C2_ER_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
    }
}

/* Rutinas de interrupción de I2C2 y de su DMA; solo entregan el evento a la HAL. */
void I2C2_EV_IRQHandler(void)
{
    HAL_I2C_EV_IRQHandler(&hi2c2);
}

void I2C2_ER_IRQHandler(void)
{
    HAL_I2C_ER_IRQHandler(&hi2c2);
}

void DMA1_Stream2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_i2c2_rx);
}

void i2c_bus_recover(I2C_HandleTypeDef *hi2c)
{
    uint32_t speed_aux = hi2c->Init.ClockSpeed;
    I2C_TypeDef *instance_aux = hi2c->Instance;

    (void)HAL_I2C_DeInit(hi2c);
    if (instance_aux == I2C1) {
        i2c_bus_clear(GPIO_PIN_6, GPIO_PIN_7);
        /* El reset por RCC borra cualquier bandera pegada dentro del periférico (como BUSY). */
        __HAL_RCC_I2C1_FORCE_RESET();
        __HAL_RCC_I2C1_RELEASE_RESET();
    } else {
        i2c_bus_clear(GPIO_PIN_10, GPIO_PIN_9);
        __HAL_RCC_I2C2_FORCE_RESET();
        __HAL_RCC_I2C2_RELEASE_RESET();
    }
    i2c_config(hi2c, instance_aux, speed_aux);
}

/* Recuperación del bus: los pines se manejan como GPIO de drenador abierto. Se dan 9 pulsos
   en SCL (suficientes para terminar cualquier byte pendiente) y luego una condición de STOP
   (SDA sube mientras SCL está en alto), que deja a todos los esclavos en reposo. */
static void i2c_bus_clear(uint16_t scl_pin, uint16_t sda_pin)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_GPIO_WritePin(GPIOB, scl_pin | sda_pin, GPIO_PIN_SET);
    gpio.Pin   = scl_pin | sda_pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    i2c_delay();

    for (uint32_t i = 0U; i < 9U; i++) {
        HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_RESET);
        i2c_delay();
        HAL_GPIO_WritePin(GPIOB, scl_pin, GPIO_PIN_SET);
        i2c_delay();
    }
    /* STOP: SDA en bajo con SCL en alto, y luego SDA sube. */
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_RESET);
    i2c_delay();
    HAL_GPIO_WritePin(GPIOB, sda_pin, GPIO_PIN_SET);
    i2c_delay();
}

/* Unos 10 us a 100 MHz: medio periodo de un reloj de 50 kHz, más lento que el bus normal. */
static void i2c_delay(void)
{
    for (volatile uint32_t i = 0U; i < 250U; i++) {
    }
}

/* Callbacks de la HAL: solo I2C2 (acelerómetro) usa lecturas por DMA. */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C2) {
        mpu6050_rx_done();      /* Llegó una muestra del acelerómetro. */
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C2) {
        mpu6050_rx_error();
    }
}

/* Parámetros comunes: direcciones de 7 bits, el micro es maestro y no necesita dirección propia. */
static void i2c_config(I2C_HandleTypeDef *hi2c, I2C_TypeDef *instance, uint32_t speed_hz)
{
    hi2c->Instance             = instance;
    hi2c->Init.ClockSpeed      = speed_hz;
    hi2c->Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c->Init.OwnAddress1     = 0U;
    hi2c->Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c->Init.OwnAddress2     = 0U;
    hi2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c->Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(hi2c) != HAL_OK) {
        Error_Handler();
    }
}
