/* Los dos buses I2C del proyecto se inicializan una sola vez aquí y se comparten con los drivers.
   I2C1 (PB6 SCL, PB7 SDA): OLED SSD1306 y RTC DS1307, a 100 kHz.
   I2C2 (PB10 SCL, PB9 SDA): acelerómetro MPU-6050, a 400 kHz y con DMA en recepción. */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;

void i2c_bus_init(void);
/* Libera un bus trabado (un esclavo dejó SDA en bajo o la bandera BUSY quedó pegada)
   y vuelve a inicializar el periférico. */
void i2c_bus_recover(I2C_HandleTypeDef *hi2c);

#endif
