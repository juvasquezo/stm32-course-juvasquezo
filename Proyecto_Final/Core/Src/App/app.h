/* La aplicación principal implementa estas funciones para que main.c pueda
   iniciarla una vez y luego ejecutarla continuamente. */
#ifndef APP_H
#define APP_H

/* Se llama una sola vez cuando el reloj del micro y el heartbeat ya están listos. */
void app_init(void);
/* Se llama repetidamente dentro del ciclo principal del programa. */
void app_loop(void);
/* Comienza a imprimir por UART los 512 datos capturados del acelerómetro (comando adump). */
void app_dump_start(void);

#endif
