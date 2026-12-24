#ifndef SYSTEM_H
#define SYSTEM_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

void SystemClock_Config(void);
void Error_Handler(void);

#endif /* SYSTEM_H */