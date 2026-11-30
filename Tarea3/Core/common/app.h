/* Cada aplicación implementa estas dos funciones para que main.c pueda
   iniciar la etapa seleccionada y ejecutarla continuamente. */
#ifndef APP_H
#define APP_H

/* Se llama una sola vez cuando el reloj del micro y el heartbeat ya están listos. */
void app_init(void);
/* Se llama repetidamente dentro del ciclo principal del programa. */
void app_loop(void);

#endif
