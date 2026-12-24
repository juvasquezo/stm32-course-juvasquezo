/* I2C1 en PB6 (SCL) y PB7 (SDA) a 400 kHz, solo para la OLED. Igual que en el parcial, antes de
   configurar el periférico se mandan 9 pulsos de reloj por si la pantalla quedó a mitad de un byte
   (por un reset) sosteniendo SDA en bajo. */
#include "stm32f4xx_hal.h"
#include "i2c_bus.h"
#include "system.h"

I2C_HandleTypeDef hi2c1;

static void i2c_bus_clear(void);
static void i2c_delay(void);

void i2c_bus_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    i2c_bus_clear();

    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 400000U;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0U;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

/* La HAL la llama dentro de HAL_I2C_Init: reloj y pines. Drenador abierto con pull-up, AF4 = I2C1. */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};

    if (hi2c->Instance == I2C1) {
        __HAL_RCC_I2C1_CLK_ENABLE();
        gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode      = GPIO_MODE_AF_OD;
        gpio.Pull      = GPIO_PULLUP;
        gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF4_I2C1;
        HAL_GPIO_Init(GPIOB, &gpio);
    }
}

/* 9 pulsos en SCL y una condición de STOP, con los pines como GPIO de drenador abierto. */
static void i2c_bus_clear(void)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    i2c_delay();
    for (uint32_t i = 0U; i < 9U; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        i2c_delay();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        i2c_delay();
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    i2c_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    i2c_delay();
}

/* Unos 10 us a 100 MHz. */
static void i2c_delay(void)
{
    for (volatile uint32_t i = 0U; i < 250U; i++) {
    }
}
