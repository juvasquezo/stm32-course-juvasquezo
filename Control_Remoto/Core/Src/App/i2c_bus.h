/* I2C1 del control (PB6 SCL, PB7 SDA) para la pantalla OLED opcional. */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef hi2c1;

void i2c_bus_init(void);

#endif
