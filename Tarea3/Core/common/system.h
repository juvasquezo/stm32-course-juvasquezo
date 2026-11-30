/* Declaraciones básicas para configurar el reloj y atender errores graves. */
#ifndef SYSTEM_H
#define SYSTEM_H

void SystemClock_Config(void);
/* Detiene el programa de forma segura si una configuración del hardware falla. */
void Error_Handler(void);

#endif
