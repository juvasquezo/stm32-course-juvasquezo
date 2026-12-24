# Guía completa del proyecto final: carro a control remoto

Esta guía explica **todo** el sistema: qué hace cada periférico, a qué pin está conectado, cómo
está configurado (con números), cómo viajan los datos en cada protocolo y **por qué** se hizo así y
no de otra forma. Está pensada para estudiar antes de la sustentación.

Hay dos programas:

| Carpeta | Placa | Papel |
|---|---|---|
| `Proyecto_Final/` | Black Pill (STM32F411CEU6) | El **carro**: motores, encoders, servo, IMU, batería, radio receptor, control PI, odometría, regreso a home |
| `Control_Remoto/` | Nucleo-F411RE | El **control**: joysticks, pantalla OLED con menú, radio transmisor, puente con el monitor serial del PC |

---

## 1. Vista general

```
                      CONTROL (Nucleo-F411RE)                                  CARRO (Black Pill F411CE)
 PC (monitor serial) ──USB/ST-Link VCP── USART2 ─┐                     ┌─ USART2 (PA2/PA3, opcional por cable)
                                                 │                     │
 Joystick izq (PA1, PA0, SW PB5) ─ ADC1+DMA2 ─┐  │                     │  ┌─ TIM1 PWM 20 kHz ─ DRV8833 ─ 2 motores N20
 Joystick der (PA7, PA6, SW PB12)─────────────┤  │                     │  ├─ TIM3 / TIM4 encoder ─ encoders de los N20
                                              ▼  ▼                     ▼  ├─ TIM2 PWM 50 Hz ─ servo SG90 (dirección)
                                       máquina de estados  ── nRF24 ──  máquina de estados
 OLED SH1106 (I2C1 PB6/PB7) ◄──────────  (link.c, screen.c)  2,476 GHz  (radio.c, drive.c, nav.c)
                                                 SPI2                   SPI2  ├─ I2C1 (PB8/PB9) ─ MPU-6050 (giroscopio)
 LED externo PH1 (heartbeat)                                                  ├─ ADC1 (PA5) ─ divisor ─ batería 2S
                                                                              └─ LED PC13 (heartbeat)
```

Idea principal:

- El **control** lee los joysticks y cada **20 ms** le manda al carro un paquete con acelerador y
  dirección. Lo que se escribe en el monitor serial también se manda por radio, así que los
  comandos de texto (`status`, `home`, `v 1000 1000`...) los ejecuta el carro.
- El **carro** nunca transmite por su cuenta: sus respuestas (texto y telemetría) viajan
  **dentro del ACK** de los paquetes del control. Esto evita que los dos radios hablen a la vez.
- El carro controla la velocidad de cada rueda con un **PI**, calcula su posición
  (**odometría** con encoders + giroscopio) y puede **volver al punto de partida**.

---

## 2. Relojes (los dos micros a 100 MHz)

| | Carro (Black Pill) | Control (Nucleo) |
|---|---|---|
| Fuente | HSE: cristal de **25 MHz** | HSI: oscilador interno de **16 MHz** |
| PLL | 25 / M(25) = 1 MHz × N(200) = 200 MHz / P(2) = **100 MHz** | 16 / M(8) = 2 MHz × N(100) = 200 MHz / P(2) = **100 MHz** |
| AHB (HCLK) | /1 = 100 MHz | /1 = 100 MHz |
| APB1 | /2 = **50 MHz** (máximo permitido) | /2 = 50 MHz |
| APB2 | /1 = **100 MHz** | /1 = 100 MHz |
| Timers APB1 (TIM2..5) | 2 × 50 = **100 MHz** (cuando APB1 ≠ /1, el timer recibe el doble) | 100 MHz |
| Timers APB2 (TIM1, 9, 10, 11) | 100 MHz | 100 MHz |
| Flash | 3 wait states (necesario a 100 MHz y 3,3 V) | 3 wait states |

**¿Por qué HSE en el carro?** La Black Pill trae cristal de 25 MHz, más preciso que el HSI (±1 %).
La Nucleo no tiene cristal soldado para el micro (el de 8 MHz es del ST-Link), por eso usa HSI,
igual que en el parcial. Para UART a 115200 y radio, ±1 % es suficiente.

---

## 3. Pines

### 3.1 Carro (Black Pill)

| Pin | Periférico | Función | Conectado a |
|---|---|---|---|
| PA8 | TIM1_CH1 (AF1) | PWM | DRV8833 AIN1 (motor izquierdo) |
| PA9 | TIM1_CH2 (AF1) | PWM | DRV8833 AIN2 (motor izquierdo) |
| PA10 | TIM1_CH3 (AF1) | PWM | DRV8833 BIN1 (motor derecho) |
| PA11 | TIM1_CH4 (AF1) | PWM | DRV8833 BIN2 (motor derecho) |
| PB12 | GPIO salida | STBY | DRV8833 STBY (1 = driver activo) |
| PA6 / PA7 | TIM3_CH1 / CH2 (AF2) | Encoder | Encoder N20 izquierdo (C1 / C2) |
| PB6 / PB7 | TIM4_CH1 / CH2 (AF2) | Encoder | Encoder N20 derecho (C1 / C2) |
| PA15 | TIM2_CH1 (AF1) | PWM 50 Hz | Señal del servo SG90 |
| PA5 | ADC1_IN5 (analógico) | Voltaje | Divisor de la batería 20 kΩ / 6,8 kΩ |
| PB8 / PB9 | I2C1 SCL / SDA (AF4) | I2C 400 kHz | MPU-6050 |
| PB13 / PB14 / PB15 | SPI2 SCK / MISO / MOSI (AF5) | SPI 6,25 MHz | nRF24L01 |
| PB1 | GPIO salida | CSN | nRF24L01 CSN (selección de chip) |
| PB0 | GPIO salida | CE | nRF24L01 CE (radio encendido en RX) |
| PA4 | EXTI4 (flanco de bajada) | IRQ | nRF24L01 IRQ (activo en bajo) |
| PA2 / PA3 | USART2 TX / RX (AF7) | UART 115200 | Monitor serial por cable (opcional) |
| PC13 | GPIO salida | LED | LED azul de la placa (heartbeat) |
| PA13 / PA14 | SWD | Programación | ST-Link V2 (SWDIO / SWCLK) |

### 3.2 Control (Nucleo)

| Pin | Periférico | Función | Conectado a |
|---|---|---|---|
| PA1 | ADC1_IN1 | Eje | Joystick izquierdo X → **acelerador** |
| PA0 | ADC1_IN0 | Eje | Joystick izquierdo Y (no se usa para manejar) |
| PA7 | ADC1_IN7 | Eje | Joystick derecho X |
| PA6 | ADC1_IN6 | Eje | Joystick derecho Y → **dirección** |
| PB5 | GPIO entrada pull-up | SW | Pulsador del joystick izquierdo (abre/cierra menú) |
| PB12 | GPIO entrada pull-up | SW | Pulsador del joystick derecho (cambia pantalla / elige) |
| PB6 / PB7 | I2C1 SCL / SDA | I2C 400 kHz | OLED SH1106 128×64 (dirección 0x3C) |
| PB13/14/15, PB1, PB0, PA4 | SPI2, CSN, CE, IRQ | Radio | nRF24L01 (mismo cableado que el carro) |
| PA2 / PA3 | USART2 | UART 115200 | ST-Link → USB del PC (puerto virtual) |
| PC13 | GPIO entrada | B1 | Botón azul: imprime los joysticks en el monitor |
| PH1 | GPIO salida | LED | LED externo de heartbeat |

---

## 4. Arquitectura del software (igual en los dos)

Se usa la misma estructura de la Tarea 2 y del parcial:

1. **Las interrupciones solo levantan banderas** (`blink_flag`, `drive_flag`, `radio_flag`,
   `rx_block[i].ready`...). No hacen trabajo pesado.
2. `get_next_event()` revisa las banderas **en orden de prioridad** y devuelve un evento.
3. Una **máquina de estados** pasa al estado que atiende ese evento, hace su trabajo y vuelve a
   `IDLE`.

**¿Por qué así y no todo dentro de las interrupciones?** Una ISR larga bloquea a las demás
(por ejemplo, si el cálculo del PI estuviera dentro de la ISR del timer, se podrían perder bytes
de la UART o paquetes del radio). Con banderas, cada ISR dura microsegundos y el trabajo se hace
en el lazo principal, en orden y sin `HAL_Delay` (nada bloquea).

**¿Por qué no un RTOS?** Las tareas son pocas, periódicas y cortas; una máquina de estados es
más simple de depurar y era el estilo pedido en el curso.

### 4.1 Interrupciones y eventos del carro

| Fuente | Cada cuánto | Bandera | Evento → Estado |
|---|---|---|---|
| TIM10 (`tick.c`) | 10 ms (cuenta 10 → 100 ms) | `drive_flag` | `EV_DRIVE` → `DRIVE` |
| TIM11 (`heartbeat.c`) | 250 ms | `blink_flag` | `EV_BLINK` → `BLINK` |
| EXTI4 (IRQ del nRF) | cada paquete (~cada 10 ms) | `radio_flag` | `EV_RADIO` → `RADIO` |
| USART2 IDLE / DMA1 Stream5 | al llegar texto | `rx_block[i].ready` | `EV_UART_RX` → `UART_RX` |
| DMA1 Stream6 | fin de transmisión | `tx_busy = false` | permite `EV_UART_TX` |
| Errores de UART | si ocurren | `rx_error_count` | `EV_UART_ERROR` |

TIM1, TIM2, TIM3, TIM4, ADC1, SPI2 e I2C1 **no usan interrupciones**: trabajan solos por
hardware y el programa solo lee o escribe sus registros cuando lo necesita.

### 4.2 Qué hace el estado DRIVE cada 100 ms (`app.c: drive_task`)

1. `imu_update()` – lee el giroscopio del MPU-6050.
2. `radio_check()` – revisa si se perdió el enlace y si el nRF se reinició (ver §9.7).
3. `drive_update()` – lee encoders, calcula velocidades, failsafes, **control PI**, stream.
4. `odom_update()` – actualiza posición (x, y) y rumbo.
5. `nav_update()` – graba las maniobras o, si está volviendo a home, maneja el carro.
6. Cada 2 pasadas (200 ms) – arma la **telemetría** para el próximo ACK.

**¿Por qué 100 ms?** Es el periodo de muestreo de los encoders: con 1 cuenta de resolución da
10 cuentas/s, suficiente para el PI. Más rápido (por ejemplo 10 ms) daría una medida de velocidad
muy ruidosa (1 cuenta = 100 cuentas/s). Más lento haría el control perezoso.

---

## 5. Motores: TIM1 + DRV8833 (`motor.c`)

### 5.1 El driver DRV8833
Es un doble puente H. Cada motor tiene dos entradas (IN1, IN2):

| IN1 | IN2 | Resultado |
|---|---|---|
| PWM | 0 | Adelante, velocidad según el ciclo útil |
| 0 | PWM | Atrás |
| 0 | 0 | **Coast**: rueda libre (comando `stop`) |
| 1 | 1 | **Freno**: cortocircuita el motor (comando `brake`) |

STBY (PB12) en 1 activa el driver. Se alimenta directo de la batería (VM), las entradas son
lógicas de 3,3 V.

### 5.2 Configuración de TIM1

- Reloj del timer: 100 MHz, **prescaler 0**.
- ARR = 100 MHz / 20 kHz − 1 = **4999** → periodo de 5000 cuentas = **50 µs = 20 kHz**.
- Ciclo útil: `CCR = percent × 5000 / 100`. Resolución: 1/5000 = 0,02 %.
- Modo PWM1 en los 4 canales (CH1..CH4 = AIN1, AIN2, BIN1, BIN2).
- Límite: `MOTOR_MAX_DUTY = 100 %` (antes 70 %, se subió porque con la batería a ~7,5 V el carro no
  tenía fuerza en el piso).

**¿Por qué 20 kHz?** Por encima del oído humano (~20 kHz): a 1–5 kHz los motores chillan. El
DRV8833 acepta hasta ~250 kHz, pero más frecuencia = más pérdidas de conmutación.

**¿Por qué TIM1?** Es el timer "avanzado" con 4 canales en PA8–PA11 (pines seguidos, fáciles de
soldar) y está en APB2 (100 MHz → buena resolución).

**¿Por qué PWM en una sola entrada?** Se usa PWM en una entrada y 0 en la otra (fast
decay/coast entre pulsos): es la forma más simple y la velocidad es aproximadamente proporcional al
ciclo útil, que es lo que el PI necesita.

---

## 6. Encoders: TIM3 y TIM4 en modo encoder (`encoder.c`)

Cada N20 trae un encoder magnético de efecto Hall con dos salidas en cuadratura (C1 y C2,
desfasadas 90°). Según cuál cambia primero se sabe el sentido de giro.

- Modo **TI12**: el timer cuenta **los 4 flancos** (subida y bajada de C1 y de C2) → resolución
  ×4. Sube en un sentido y baja en el otro, **sin interrupciones ni CPU**.
- Prescaler 0, ARR = 0xFFFF (contador de 16 bits).
- Filtro de entrada = 6: el timer exige que la señal se mantenga estable varias muestras
  (fDTS/4 = 25 MHz, 6 muestras ≈ 240 ns) antes de aceptar un flanco. Elimina el ruido de los
  motores.
- Pull-up interno en los pines (por si la salida del encoder es de colector abierto).
- Medido: **~140 cuentas por vuelta de rueda** (motor N20 10:1).
- Cada 100 ms: `diff = (int16_t)(cnt_actual − cnt_anterior)`. Al convertir a `int16_t`, el
  desborde 65535 → 0 se resuelve solo (aritmética en complemento a 2), mientras la rueda dé menos
  de 32767 cuentas en 100 ms (nunca pasa).
- Velocidad = `diff × 10` → **cuentas/s** (resolución 10 cuentas/s).
- Signo: el encoder izquierdo está montado en espejo, por eso `enc_sign = { -1, +1 }`; así una
  orden positiva siempre da velocidad positiva en las dos ruedas (el PI lo necesita).

Conversión a distancia (rueda RUE-4712 de 47 mm):
`mm por cuenta = π × 47 / 140 = 1,055 mm`. Ej.: 1000 cuentas/s ≈ 1,05 m/s.

**¿Por qué modo encoder y no interrupciones por flanco?** A 4000 cuentas/s por rueda serían 8000
interrupciones por segundo; el modo encoder lo hace el hardware gratis y no se pierde ningún pulso.

---

## 7. Control PI de velocidad (`pi.c`, `drive.c`)

Cada 100 ms, por cada rueda:

```
error    = setpoint − velocidad_medida                 (cuentas/s)
FF       = setpoint × 100 / 5571  ± 20 %               (feedforward)
integral = integral + Ki × error × dt                  (dt = 0,1 s)
PWM      = FF + Kp × error + integral                  (se limita a ±100 %)
```

| Parámetro | Valor | Significado |
|---|---|---|
| Kp | 0,010 %/(cuenta/s) | 1000 cuentas/s de error → +10 % de PWM inmediato |
| Ki | 0,020 %/(cuenta/s·s) | 1000 cuentas/s de error sostenido → +2 % cada 100 ms (+20 %/s) |
| FF | `setpoint × 100 / 5571` | En la prueba sin carga, 70 % daba ~3900 cuentas/s → 100 % ≈ 5571 |
| FF mínimo | ±20 % | En el piso, con menos de ~50 % las ruedas no arrancaban (fricción estática) |
| Joystick a fondo | 5500 cuentas/s | ≈ 5,8 m/s sin carga; en el piso el PI satura en 100 % |

- **Feedforward**: el PWM que "debería" dar esa velocidad. Así el PI solo corrige la diferencia
  (carga, fricción, batería). Sin FF, el integrador tendría que subir desde 0 cada vez → lento.
- **P**: reacciona al error actual. **I**: elimina el error que queda; por eso las dos ruedas
  terminan a la misma velocidad aunque los motores no sean iguales → el carro va **recto**.
- **Anti-windup**: si el PWM ya está en el límite y el error lo empujaría más allá, la integral no
  sigue creciendo. Si no, al soltar el acelerador el motor tardaría segundos en bajar.
- `pi off` (desde el menú o por comando): el joystick manda PWM directo, sin control.

**¿Por qué PI y no PID?** La medida de velocidad es ruidosa (resolución 10 cuentas/s cada 100 ms);
la derivada amplificaría ese ruido. Para velocidad de un motor DC, el PI es lo estándar.

**¿Por qué un PI por rueda y no uno solo?** Cada motor tiene distinta fricción y eficiencia
(medido: izq ~4150 vs der ~3700 cuentas/s al mismo PWM). Con un PI por rueda las dos van igual.

---

## 8. Dirección: servo SG90 con TIM2 (`servo.c`)

- El servo espera un pulso cada **20 ms (50 Hz)**. El ancho del pulso fija la posición:
  ~1000 µs a un lado, **1465 µs al centro** (calibrado para que las ruedas queden rectas), ~2000 µs
  al otro.
- TIM2 (100 MHz): **prescaler 99** → el contador avanza cada **1 µs**. ARR = 19999 → 20 ms.
  Así `CCR1` **es directamente el pulso en µs** (muy cómodo).
- `servo_set_angle(deg)`: `pulso = centro + deg × 1000 / 90` (11,1 µs por grado).
- Joystick a fondo = ±25° (`STEER_MAX_DEG`), es decir, ±278 µs.
- **Calibración del centro** (18/12): el carro se desviaba un poco. Con el comando `center <µs>` se
  cambia el centro en vivo (sin volver a grabar) y se probó en el piso: 1450 µs → se iba a la
  derecha, 1430 y 1440 → a la izquierda, 1460 → casi recto, **1465 µs → recto**. Ese valor quedó
  fijo en `servo.h` (`SERVO_CENTER_US`). Un pulso mayor gira las ruedas hacia la derecha.
- PA15 por defecto es JTDI (JTAG); como se programa por SWD (solo PA13/PA14), queda libre.

**¿Por qué TIM2?** Es de 32 bits y su canal 1 sale en PA15, un pin libre. **¿Por qué no usar
TIM1?** Sus 4 canales ya están ocupados por los motores, y necesitan 20 kHz, no 50 Hz.

---

## 9. Radio nRF24L01 (SPI2) – `nrf24.c`, `radio.c` (carro), `link.c` (control)

### 9.0 Los 8 pines del módulo nRF24L01

| Pin | Dirección | Conectado a (carro y control) | Qué hace |
|---|---|---|---|
| 1 GND | – | GND | Referencia de 0 V (común con el micro) |
| 2 VCC | entrada | 3,3 V + capacitor de 100 µF | Alimentación 1,9–3,6 V. **No 5 V** (lo daña). Consume ~11–13 mA en TX/RX con picos rápidos: por eso el capacitor |
| 3 CE | entrada | PB0 (GPIO salida) | *Chip Enable*: activa la radio. En RX (carro) se deja en 1 y el chip escucha; en TX (control) un pulso ≥ 10 µs dispara el envío de lo que hay en el TX FIFO. No es parte del SPI |
| 4 CSN | entrada | PB1 (GPIO salida) | *Chip Select Not*: en 0 el chip atiende el SPI. Cada comando empieza bajándolo y termina subiéndolo (así el chip sabe dónde empieza y termina un comando) |
| 5 SCK | entrada | PB13 (SPI2_SCK) | Reloj del SPI, lo genera el micro (6,25 MHz) |
| 6 MOSI | entrada | PB15 (SPI2_MOSI) | *Master Out Slave In*: comandos y datos del micro al nRF |
| 7 MISO | salida | PB14 (SPI2_MISO) | *Master In Slave Out*: datos del nRF al micro. El primer byte siempre es STATUS. Queda en alta impedancia con CSN = 1 |
| 8 IRQ | salida | PA4 (EXTI4, pull-up) | Interrupción, **activa en bajo**, drenador abierto. Baja cuando ocurre RX_DR (llegó un paquete), TX_DS (envío confirmado) o MAX_RT (se agotaron los reintentos). Sube cuando se borran esas banderas escribiendo 1 en STATUS |

Las entradas del nRF24 toleran 5 V, pero aquí todo es de 3,3 V. CE, CSN e IRQ son pines "de control"
y no pertenecen al SPI; SCK, MOSI y MISO sí.

### 9.1 SPI (micro ↔ nRF24)

- SPI2, **maestro**, 8 bits, **MSB primero**, **modo 0** (CPOL = 0: reloj en reposo bajo;
  CPHA = 0: se lee en el primer flanco, de subida).
- Reloj: APB1 50 MHz / 8 = **6,25 MHz** (el nRF acepta hasta 10 MHz; se dejó margen por los cables).
- CSN por software (PB1): se baja al empezar cada comando y se sube al terminar.

Cómo es una transacción SPI:
```
CSN  ‾‾\________________________________/‾‾
SCK      _/‾\_/‾\_/‾\ ... (8 pulsos por byte)
MOSI     [ comando ] [ dato 1 ] [ dato 2 ] ...
MISO     [ STATUS  ] [ dato 1 ] [ dato 2 ] ...   (el primer byte que devuelve siempre es STATUS)
```
Comandos usados: `R_REGISTER 000rrrrr`, `W_REGISTER 001rrrrr`, `R_RX_PAYLOAD 0x61`,
`W_TX_PAYLOAD 0xA0`, `W_ACK_PAYLOAD 0xA8`, `R_RX_PL_WID 0x60`, `FLUSH_TX 0xE1`,
`FLUSH_RX 0xE2`, `ACTIVATE 0x50 0x73` (algunos clones lo necesitan para habilitar FEATURE).

### 9.2 Configuración del radio (igual en los dos)

| Registro | Valor | Qué significa |
|---|---|---|
| RF_CH | 76 | Frecuencia 2400 + 76 = **2476 MHz** (lejos de los canales WiFi 1, 6 y 11) |
| RF_SETUP | 0x06 | **1 Mbps**, potencia **0 dBm** (máxima) |
| CONFIG | 0x0F carro / 0x0E control | CRC de **2 bytes**, encendido, PRX (carro) / PTX (control) |
| SETUP_AW | 0x03 | Dirección de **5 bytes**: `"CARRO"` |
| EN_AA | 0x01 | ACK automático en el pipe 0 |
| SETUP_RETR | 0x2F | Espera **750 µs** entre reintentos, hasta **15** reintentos |
| FEATURE | 0x06 | Tamaño de paquete dinámico + **ACK con datos** |
| DYNPD | 0x01 | Tamaño dinámico en el pipe 0 |

### 9.3 Protocolo en el aire (Enhanced ShockBurst)
Cada paquete en el aire:
```
| preámbulo 1 B | dirección 5 B | control 9 bits (largo 6, PID 2, no-ACK 1) | datos 0–32 B | CRC 2 B |
```
A 1 Mbps, un paquete de 32 bytes tarda ≈ (1+5+32+2)·8 + 9 = 329 bits ≈ **0,33 ms**.

1. El **control (PTX)** transmite un paquete.
2. El **carro (PRX)** lo recibe, verifica el CRC y responde **automáticamente** un ACK. Si el
   carro tenía datos cargados con `W_ACK_PAYLOAD`, el ACK los lleva (hasta 32 bytes).
3. Si el control no recibe el ACK en 750 µs, **reintenta solo** (hasta 15 veces). Si se agotan,
   levanta `MAX_RT`.
4. En ambos lados el pin IRQ baja → EXTI4 → `radio_flag` → estado RADIO lee el resultado.

**¿Por qué ACK payload y no que los dos transmitan?** El nRF24 es half-duplex: si los dos
transmiten se pisan. Con ACK payload el control "pregunta" cada 10 ms y el carro contesta dentro
del ACK. No hay colisiones y no hay que coordinar turnos.

**¿Por qué 1 Mbps y no 250 kbps (más alcance)?** Con 250 kbps un ACK de 32 bytes tarda > 1 ms y
habría que subir el tiempo entre reintentos; con 1 Mbps se mantienen los 10 ms por turno con
margen. **¿Por qué 2 Mbps no?** Menos alcance y más sensible al ruido.

### 9.4 Paquetes de la aplicación

Los paquetes de texto solo llevan caracteres ASCII; los binarios empiezan con un byte > 0x7F para
distinguirlos:

**Manejo** (control → carro, cada 20 ms, 4 bytes):
```
[0xD1] [acelerador int8 −100..100] [dirección int8 −100..100] [botones bit0 = SW izq, bit1 = SW der]
```

**Telemetría** (carro → control, en un ACK, cada 200 ms, 12 bytes, little-endian):
```
[0xD2] [mV bajo] [mV alto] [% batería] [estado] [época] [x cm L][x cm H] [y cm L][y cm H] [rumbo° L][rumbo° H]
estado: bit0 = joystick activo, bit1 = PI encendido, bit2 = volviendo a home
época: cambia cuando se hace "odom reset" (la OLED borra el mapa)
```

**Texto**: lo que se escribe en el monitor serial va en paquetes de hasta 32 bytes; el carro lo
arma en una línea y lo ejecuta como si viniera por cable. Las respuestas del carro van en una cola
de 1536 bytes y salen de a 32 bytes en los ACK. Si el control no tiene nada que mandar, envía un
byte `0` de "consulta" (para que el carro tenga un ACK donde responder).

### 9.5 Turnos del control (`Control_Remoto/app.c: link_task`)
TIM10 da un evento cada **10 ms**. Los turnos se alternan:
```
0 ms: texto (o consulta)   10 ms: manejo   20 ms: texto   30 ms: manejo ...
```
→ el carro recibe acelerador y dirección **cada 20 ms (50 Hz)** y puede responder cada 20 ms.

### 9.6 Física del radio nRF24L01+

**Qué es**: un transceptor de radio digital en un solo chip (Nordic Semiconductor). Adentro tiene
un sintetizador de frecuencia (PLL con VCO), un amplificador de potencia (PA) para transmitir, un
amplificador de bajo ruido (LNA) para recibir, el modulador/demodulador y la lógica Enhanced
ShockBurst (paquetes, CRC, ACK, reintentos). El micro solo le habla por SPI.

**Banda y longitud de onda**

- Banda **ISM de 2,4 GHz** (uso libre, sin licencia): canales de 2400 a 2525 MHz en pasos de 1 MHz.
- Este proyecto: canal 76 → **f = 2476 MHz**.
- Longitud de onda: **λ = c / f = 3×10⁸ / 2,476×10⁹ ≈ 12,1 cm**.
- La antena del módulo es una pista de cobre impresa (antena PCB en meandro/F invertida) de
  aproximadamente **λ/4 ≈ 3 cm** eléctricos. Polarización **lineal**: los dos módulos funcionan
  mejor con las antenas paralelas; en la dirección del eje de la antena hay un "nulo" (poca señal).
- La frecuencia la fija un cristal de **16 MHz** multiplicado por el PLL. El cristal debe tener
  ±60 ppm o mejor: a 2,476 GHz eso es ±149 kHz de error posible entre los dos módulos.

**Modulación: GFSK** (Gaussian Frequency Shift Keying)

- Un "1" se transmite como f + Δf y un "0" como f − Δf (modulación de frecuencia, amplitud
  constante). A **1 Mbps, Δf ≈ ±160 kHz** (a 2 Mbps ±320 kHz).
- "Gaussian": antes de modular, los bits pasan por un filtro gaussiano que suaviza los saltos de
  frecuencia → el espectro queda más angosto (~1 MHz de ancho a 1 Mbps, por eso los canales van
  cada 1 MHz; a 2 Mbps ocupa ~2 MHz).
- Cada bit dura **1 µs** a 1 Mbps. Un paquete de 32 bytes con preámbulo, dirección, control y CRC
  (329 bits) dura ≈ 0,33 ms. El PLL tarda **~130 µs** en estabilizarse al pasar de RX a TX.

**Potencia y sensibilidad**

- Potencia de salida: configurable −18, −12, −6 y **0 dBm (= 1 mW)**, la que se usa.
  (dBm: 10·log₁₀(P / 1 mW).)
- Sensibilidad del receptor (la señal más débil que entiende con pocos errores): **−85 dBm a 1 Mbps**,
  −82 dBm a 2 Mbps, −94 dBm a 250 kbps. −85 dBm ≈ 3×10⁻¹² W.
- **Presupuesto de enlace** = potencia − sensibilidad = 0 − (−85) = **85 dB**.
- Consumo: ~11 mA transmitiendo a 0 dBm, ~13 mA recibiendo, 26 µA en standby, 0,9 µA apagado.
  Alimentación 1,9–3,6 V (se usa 3,3 V; **no tolera 5 V** en VCC).

**¿Hasta qué distancia funciona?** Pérdida en espacio libre (Friis):

```
FSPL(dB) = 20·log10( 4·π·d / λ )
```

Igualando la pérdida al presupuesto de enlace (antenas de ~0 dBi):

| Velocidad | Presupuesto | Distancia teórica en espacio libre |
|---|---|---|
| 2 Mbps | 82 dB | ≈ 120 m |
| **1 Mbps (este proyecto)** | **85 dB** | **≈ 170 m** |
| 250 kbps | 94 dB | ≈ 480 m |

Cada 6 dB de diferencia duplican (o reducen a la mitad) la distancia, porque la potencia cae con
1/d². **En la práctica** con antena PCB: unos **30–80 m en línea de vista** y **10–30 m en interiores**,
porque:

- **Zona de Fresnel**: para que la onda llegue sin pérdidas extra, debe quedar libre un elipsoide
  entre las antenas de radio r = √(λ·d/4) en el centro: a 20 m son **≈ 0,78 m**. El carro tiene la
  antena a pocos cm del piso, así que el piso tapa gran parte de esa zona → pérdida adicional
  (además la reflexión en el piso llega desfasada e interfiere: modelo de dos rayos). Levantar la
  antena del carro mejora el alcance.
- **Agua y cuerpo humano**: a 2,4 GHz el agua absorbe mucho (es la frecuencia de los hornos
  microondas, ~2,45 GHz); una persona entre el control y el carro puede quitar 10–20 dB.
- **Paredes y metal**: atenúan y reflejan (multitrayecto → desvanecimientos).
- **Interferencia**: WiFi y Bluetooth usan la misma banda. Por eso el canal 76 (2476 MHz) queda por
  encima del canal 11 de WiFi (centro 2462 MHz, ocupa hasta ~2473 MHz). Bluetooth salta por toda la
  banda: si pisa un paquete, el CRC lo detecta y el reintento automático lo recupera.
- Margen: para un enlace confiable se deja ~10–20 dB de margen, lo que reduce la distancia real a
  un tercio o un décimo de la teórica.

**¿Por qué 1 Mbps y no 250 kbps si tiene más alcance?** A 250 kbps cada bit dura 4 µs: un ACK de
32 bytes tardaría >1,3 ms y habría que alargar el tiempo entre reintentos; con 1 Mbps sobra tiempo en
los turnos de 10 ms y el alcance (decenas de metros) es suficiente para manejar el carro.

**¿Por qué el capacitor de 100 µF?** Al transmitir, el consumo salta de µA a ~11 mA en
microsegundos. Si la alimentación cae o tiene ruido (los motores comparten la batería), el PLL se
desajusta (más ruido de fase, la frecuencia se corre) o el chip se reinicia. El capacitor junto a
VCC/GND entrega esos picos de corriente y filtra el ruido.

**¿Qué es el CRC?** Un código de redundancia cíclica de 16 bits calculado sobre dirección + datos.
El receptor lo recalcula: si no coincide, descarta el paquete y no manda ACK → el transmisor
reintenta. Detecta todos los errores de 1 o 2 bits y casi todos los demás.

### 9.7 Seguridad y pérdida de enlace

| Dónde | Condición | Acción |
|---|---|---|
| Carro | 500 ms sin paquetes de manejo con el joystick activo | Para los motores y centra la dirección |
| Carro | 1 s sin ningún paquete | `link down`, borra las respuestas pendientes |
| Carro | 3 s sin un nuevo comando `m` | Para los motores (`m` por cable) |
| Carro | Cada 500 ms lee CONFIG del nRF; si no es 0x0F | **Reconfigura el radio** (`status` muestra cuántas veces) |
| Control | 20 envíos seguidos sin ACK (~0,3 s) | Muestra "carro no responde", LED rápido |

**¿Por qué se pierde a veces la conexión?** La causa más probable es eléctrica: cuando los motores
arrancan (sobre todo con la batería baja) el voltaje cae un instante; el nRF24 es muy sensible a eso
y se puede reiniciar solo, quedando **apagado y sin configuración** → el carro queda "sordo" hasta
reiniciarlo. Por eso se agregó la revisión de CONFIG cada 500 ms: ahora se recupera solo en menos de
medio segundo. Ayuda mucho tener el **capacitor de 100 µF (o más) pegado a VCC/GND del módulo** y la
batería cargada.

### 9.8 El nRF24L01+ a fondo (para poder programarlo desde cero)

Esta sección explica el radio desde la física hasta los bits de cada registro, en el orden en que
habría que entenderlo para escribir el driver (`nrf24.c`) y el protocolo (`radio.c` / `link.c`) sin
ayuda.

#### 9.8.1 Modulación digital: de bits a una onda

Para mandar bits por radio hay que cambiar alguna propiedad de una onda portadora
`s(t) = A·cos(2π·f·t + φ)`: su amplitud A (ASK), su fase φ (PSK) o su frecuencia f (FSK).
El nRF24 usa **FSK**: la amplitud es constante y la información está en la frecuencia instantánea:

```
bit 1  →  f = fc + Δf          fc = 2476 MHz (canal 76)
bit 0  →  f = fc − Δf          Δf = 160 kHz a 1 Mbps  (320 kHz a 2 Mbps)
```

- **Desviación** Δf: cuánto se aleja la frecuencia de la portadora. A 1 Mbps, un "1" está en
  2476,160 MHz y un "0" en 2475,840 MHz.
- **Índice de modulación** `h = 2·Δf / Rb` (Rb = tasa de bits): `h = 2·160 kHz / 1 Mbps = 0,32`.
  Un h pequeño (< 0,5) significa que en un bit la fase avanza poco (h·π = 0,32·π rad ≈ 58° de
  diferencia entre un 1 y un 0): el espectro es angosto, a cambio de que el receptor deba distinguir
  frecuencias muy cercanas.
- **¿Por qué amplitud constante?** El amplificador de potencia (PA) puede trabajar saturado (más
  eficiente, menos consumo) sin deformar la información, y el receptor puede usar un **limitador**
  (recorta la amplitud): el ruido que afecta la amplitud no importa y no hace falta un control
  automático de ganancia preciso.

**El filtro gaussiano (la "G" de GFSK)**
Si la frecuencia saltara de golpe entre fc − Δf y fc + Δf (FSK "duro"), la señal tendría bordes
abruptos y su espectro sería ancho (las transiciones bruscas contienen muchas frecuencias), invadiendo
los canales vecinos. Por eso, **antes** de modular, la secuencia de bits (pulsos rectangulares de 1 µs)
pasa por un filtro pasa bajos de respuesta **gaussiana**:

```
h(t) ∝ exp( −t² / (2σ²) ),     σ = √(ln 2) / (2π·B)
```

- **BT = 0,5**: el ancho de banda a −3 dB del filtro es B = 0,5 · Rb = 500 kHz a 1 Mbps (T = 1 µs
  es la duración del bit). Es el mismo valor que usa Bluetooth.
- Efecto: la frecuencia **sube y baja suave** entre los dos valores. El espectro queda compacto
  (≈ 1 MHz ocupado a 1 Mbps, ≈ 2 MHz a 2 Mbps), por eso los canales van cada 1 MHz y a 2 Mbps se
  recomienda dejar 2 MHz entre canales usados.
- Costo: cada bit "se riega" un poco sobre sus vecinos (interferencia entre símbolos, ISI). Con
  BT = 0,5 es pequeña y el receptor la tolera. Un BT menor angosta más el espectro pero aumenta la ISI.
- Regla de Carson (aproximada) para el ancho de banda: `BW ≈ 2·(Δf + Rb/2) = 2·(160 + 500) kHz ≈ 1,3 MHz`
  (el filtro gaussiano lo reduce en la práctica a ~1 MHz).

#### 9.8.2 Cómo se genera la frecuencia: el sintetizador PLL

Un cristal de cuarzo vibra a una frecuencia muy estable (16 MHz), pero se necesitan 2,4 GHz y poder
cambiar de canal. Para eso se usa un **PLL** (lazo de seguimiento de fase):

```
 cristal 16 MHz ──► [detector de fase/frecuencia] ──► [bomba de carga + filtro de lazo] ──► VCO ~2,4 GHz ──► salida
                             ▲                                                                │
                             └──────────────── [divisor ÷N (fraccional)] ◄─────────────────────┘
```

1. El **VCO** (oscilador controlado por voltaje) genera ~2,4 GHz; su frecuencia depende del voltaje
   que le llega.
2. Un **divisor ÷N** baja esa frecuencia: `f_VCO / N`.
3. El **detector de fase** compara `f_VCO / N` con los 16 MHz del cristal y produce pulsos
   proporcionales a la diferencia de fase.
4. La **bomba de carga y el filtro de lazo** convierten esos pulsos en un voltaje suave que corrige el
   VCO. Cuando el lazo se "engancha": `f_VCO = N · 16 MHz`.
5. Para tener pasos de 1 MHz con una referencia de 16 MHz, N es **fraccional** (no entero). El canal
   se elige con `RF_CH`: `f = 2400 MHz + RF_CH · 1 MHz` (0 ≤ RF_CH ≤ 125).
6. Para modular, el chip mueve el VCO (o el divisor) según la salida del filtro gaussiano.
7. Cada vez que el radio se enciende o cambia de RX a TX, el lazo tarda en engancharse: **~130 µs**
   (`Tstby2a`). Por eso hay tiempos muertos en el protocolo.

**Precisión**: el cristal debe ser de ±60 ppm o mejor. A 2476 MHz, 60 ppm = ±149 kHz. Como los dos
módulos pueden estar corridos en sentidos opuestos, el error relativo puede acercarse a la desviación
de 160 kHz: por eso Nordic exige esa tolerancia. Si el voltaje de alimentación tiene ruido, el VCO
"tiembla" (ruido de fase) → más errores: otra razón del capacitor de 100 µF.

#### 9.8.3 Cadena de transmisión y de recepción

**Transmisor (TX)**:
```
bytes del FIFO → arma el paquete (preámbulo, dirección, control, datos, CRC)
              → bits serie a 1 Mbps → filtro gaussiano → modulación del PLL/VCO
              → amplificador de potencia (PA, 0 dBm) → antena
```

**Receptor (RX)**, tipo "IF baja":
```
antena → LNA (amplificador de bajo ruido)
       → mezclador con el oscilador local del PLL: baja la señal de 2476 MHz a una frecuencia
         intermedia de ~1 MHz (multiplicar dos senos da la suma y la diferencia de frecuencias)
       → filtro de canal (deja pasar solo ~1 MHz alrededor de la IF: elimina canales vecinos)
       → limitador (recorta la amplitud) → demodulador FM / discriminador de frecuencia:
         convierte "frecuencia más alta / más baja" en un voltaje + / −
       → comparador (bit slicer) → recuperación del reloj de bits (se sincroniza con el preámbulo)
       → correlador de dirección: compara los bits que llegan con RX_ADDR_P0; solo si coinciden
         empieza a guardar el paquete
       → lee el campo de control, los datos y verifica el CRC → si está bien, al RX FIFO
```

El **preámbulo** (0x55 o 0xAA: 01010101 o 10101010, según el primer bit de la dirección) es una
secuencia alternada que el receptor usa para ajustar su referencia (el nivel medio entre 1 y 0) y
sincronizar el reloj antes de que llegue la dirección.

#### 9.8.4 El paquete Enhanced ShockBurst, bit a bit

```
┌───────────┬──────────────────┬──────────────────────────────┬───────────────┬───────────┐
│ Preámbulo │    Dirección     │ Campo de control (PCF) 9 bits│     Datos     │    CRC    │
│   1 byte  │ 3–5 bytes (5)    │ largo 6b │ PID 2b │ NO_ACK 1b│  0–32 bytes   │ 1–2 bytes │
└───────────┴──────────────────┴──────────────────────────────┴───────────────┴───────────┘
```

| Campo | Qué es | En este proyecto |
|---|---|---|
| Preámbulo | 0x55 / 0xAA, sincronización | Lo pone el chip |
| Dirección | Identifica al receptor (como un "nombre"); hace de palabra de sincronización | 5 bytes: `'C','A','R','R','O'` (se escribe el byte menos significativo primero) |
| Largo (6 bits) | Cuántos bytes de datos (0–32) | Dinámico (DYNPD/EN_DPL): 1 a 32 |
| PID (2 bits) | Número de paquete 0→1→2→3→0 | Lo maneja el chip |
| NO_ACK (1 bit) | Pide que no se responda ACK | 0 (siempre se pide ACK) |
| Datos | Lo que se escribió con W_TX_PAYLOAD | Texto, manejo (4 B) o la consulta (1 B) |
| CRC | Código de detección de errores | 2 bytes (CRC-16) |

**PID: evitar duplicados.** Si el carro recibe un paquete y su ACK se pierde, el control lo
retransmite. El receptor compara el PID y el CRC con los del último paquete: si son iguales es un
duplicado → responde el ACK pero **no** lo vuelve a poner en el FIFO. Así un comando no se ejecuta dos
veces.

**CRC-16.** Polinomio `x¹⁶ + x¹² + x⁵ + 1` (CRC-CCITT), valor inicial 0xFFFF, calculado sobre la
dirección, el campo de control y los datos. Matemáticamente: los bits del paquete son los
coeficientes de un polinomio M(x); el CRC es el residuo de `M(x)·x¹⁶ / G(x)` en aritmética módulo 2
(XOR). El receptor hace la misma división y si el residuo no coincide, descarta el paquete. Detecta
todos los errores de 1, 2 y número impar de bits, y todas las ráfagas de hasta 16 bits.

**Tiempo en el aire** (1 Mbps = 1 µs por bit):
```
bits = (1 preámbulo + 5 dirección + N datos + 2 CRC) · 8 + 9 control
manejo (N = 4):        (1+5+4+2)·8 + 9  = 105 bits → 105 µs
consulta (N = 1):      (1+5+1+2)·8 + 9  =  81 bits →  81 µs
texto lleno (N = 32):  (1+5+32+2)·8 + 9 = 329 bits → 329 µs
telemetría en ACK (12): (1+5+12+2)·8 + 9 = 169 bits → 169 µs
```

#### 9.8.5 Un intercambio completo con ACK y ACK payload

```
CONTROL (PTX)                                      CARRO (PRX, siempre escuchando: CE = 1)
W_TX_PAYLOAD [D1 acel dir bot]
pulso CE ≥ 10 µs
  130 µs: el PLL se engancha en TX
  105 µs: sale el paquete  ─────────────────────►  recibe, dirección OK, CRC OK
  pasa a RX y espera el ACK                         → paquete al RX FIFO, RX_DR = 1 (IRQ baja)
                                                    130 µs: pasa a TX
                                    ◄─────────────  ACK (+ datos que el carro dejó con W_ACK_PAYLOAD)
  ACK OK → TX_DS = 1                                TX_DS = 1 en el carro (salió un ACK con datos)
  si traía datos → RX_DR = 1 (IRQ baja)             vuelve a RX
  el micro lee el RX FIFO (telemetría/texto)        el micro lee el RX FIFO (manejo) y carga el
                                                    próximo ACK payload
```

Si el ACK **no** llega en el tiempo ARD (750 µs), el PTX retransmite automáticamente el mismo
paquete (mismo PID), hasta ARC = 15 veces. Si se agotan: `MAX_RT = 1` (IRQ baja) y el paquete
queda en el TX FIFO: hay que **borrar MAX_RT** (si no, el chip no transmite más) y vaciar el FIFO
(`FLUSH_TX`) o volver a intentar.

**Por qué ARD = 750 µs:** el PTX debe esperar el peor ACK: 130 µs que tarda el PRX en pasar a TX +
329 µs de un ACK con 32 bytes + margen. La hoja de datos pide al menos 500 µs a 1 Mbps con ACK
payload; se usan 750 µs (`SETUP_RETR = 0x2F`: ARD = 2 → (2+1)·250 µs = 750 µs; ARC = 15).

**Peor caso**: 16 intentos × (0,13 + 0,33 + 0,75) ms ≈ 19 ms. Como el turno es de 10 ms, si el carro
no responde el control espera la IRQ hasta 50 ms (`BUSY_TIMEOUT_MS`) antes de liberar el radio.

**¿Por qué ACK payload?** El nRF24 es **half-duplex**: no puede transmitir y recibir a la vez, y si
los dos transmiten al mismo tiempo los paquetes chocan. Con ACK payload el control "manda el turno":
cada 10 ms le da al carro una oportunidad de responder, y el carro solo tiene que dejar la respuesta
cargada de antemano. **Detalle importante**: el ACK payload se envía con el ACK del **siguiente**
paquete que llegue, por eso el carro debe tener la respuesta cargada **antes** de que el control
pregunte (la respuesta va un turno "atrasada").

#### 9.8.6 Modos de operación (máquina de estados del chip)

| Modo | PWR_UP | PRIM_RX | CE | Consumo | Qué hace |
|---|---|---|---|---|---|
| Power Down | 0 | – | – | 0,9 µA | Apagado, registros se conservan, SPI funciona |
| Standby-I | 1 | – | 0 | 26 µA | Cristal encendido, listo para RX/TX en 130 µs |
| RX | 1 | 1 | 1 | ~13 mA | Escuchando |
| TX | 1 | 0 | pulso 1 | ~11 mA | Transmite lo que hay en el TX FIFO |
| Standby-II | 1 | 0 | 1 y TX FIFO vacío | 320 µA | Espera datos para transmitir |

Tiempos: Power Down → Standby-I: **1,5 ms** (arranque del cristal; el código espera 2 ms).
Standby → RX o TX: **130 µs**. Al encender la alimentación: **100 ms** antes del primer comando.

#### 9.8.7 Interfaz SPI: los comandos

Cada transacción: **CSN = 0** → primer byte = comando (mientras tanto el chip devuelve **STATUS**) →
bytes de datos → **CSN = 1**. SPI modo 0, MSB primero, hasta 10 MHz. Los datos de más de un byte
(direcciones) se mandan **byte menos significativo primero**.

| Comando | Byte | Datos | Uso |
|---|---|---|---|
| R_REGISTER | `000a aaaa` | 1–5 bytes leídos | Leer el registro aaaaa |
| W_REGISTER | `001a aaaa` | 1–5 bytes escritos | Escribir (solo en Power Down o Standby) |
| R_RX_PAYLOAD | `0110 0001` (0x61) | 1–32 bytes | Leer el paquete más antiguo del RX FIFO (y se borra) |
| W_TX_PAYLOAD | `1010 0000` (0xA0) | 1–32 bytes | Cargar un paquete en el TX FIFO |
| FLUSH_TX | 0xE1 | – | Vaciar el TX FIFO |
| FLUSH_RX | 0xE2 | – | Vaciar el RX FIFO |
| R_RX_PL_WID | 0x60 | 1 byte | Largo del paquete en el RX FIFO (si es > 32, hay error: FLUSH_RX) |
| W_ACK_PAYLOAD | `1010 1ppp` (0xA8 = pipe 0) | 1–32 bytes | Cargar la respuesta para el próximo ACK del pipe ppp |
| ACTIVATE | 0x50 + 0x73 | 1 byte | Clones / nRF24L01 sin "+": habilita FEATURE y DYNPD |
| NOP | 0xFF | – | No hace nada; sirve para leer STATUS |

#### 9.8.8 Registros usados, bit a bit

| Dir. | Registro | Valor | Bits |
|---|---|---|---|
| 0x00 | **CONFIG** | 0x0F (carro) / 0x0E (control) | b6 MASK_RX_DR=0, b5 MASK_TX_DS=0, b4 MASK_MAX_RT=0 (las 3 interrupciones activas en el pin IRQ); b3 **EN_CRC=1**; b2 **CRCO=1** (CRC de 2 bytes); b1 **PWR_UP=1**; b0 **PRIM_RX** = 1 receptor / 0 transmisor |
| 0x01 | EN_AA | 0x01 | Auto-ACK solo en el pipe 0 |
| 0x02 | EN_RXADDR | 0x01 | Solo se escucha el pipe 0 |
| 0x03 | SETUP_AW | 0x03 | Ancho de dirección: 01 = 3, 10 = 4, **11 = 5 bytes** |
| 0x04 | SETUP_RETR | 0x2F | b7:4 **ARD = 2** → 750 µs; b3:0 **ARC = 15** reintentos |
| 0x05 | RF_CH | 76 (0x4C) | f = 2400 + 76 = 2476 MHz |
| 0x06 | RF_SETUP | 0x06 | b5 RF_DR_LOW = 0 y b3 RF_DR_HIGH = 0 → **1 Mbps** (01 → 2 Mbps; LOW = 1 → 250 kbps); b2:1 **RF_PWR = 11 → 0 dBm** (00 −18, 01 −12, 10 −6) |
| 0x07 | **STATUS** | se lee | b6 **RX_DR** (llegó dato), b5 **TX_DS** (enviado con ACK), b4 **MAX_RT** (se agotaron reintentos); se borran **escribiendo 1**; b3:1 RX_P_NO (pipe del dato, 111 = FIFO vacío); b0 TX_FULL |
| 0x0A | RX_ADDR_P0 | "CARRO" | Dirección del pipe 0. **En el PTX debe ser igual a TX_ADDR**, porque el ACK llega con esa dirección |
| 0x10 | TX_ADDR | "CARRO" | A quién se transmite |
| 0x17 | FIFO_STATUS | se lee | b5 TX_FULL, b4 TX_EMPTY, b1 RX_FULL, b0 **RX_EMPTY** |
| 0x1C | DYNPD | 0x01 | Largo dinámico en el pipe 0 |
| 0x1D | FEATURE | 0x06 | b2 **EN_DPL** (largo dinámico), b1 **EN_ACK_PAY** (ACK con datos) |

FIFOs: **3 niveles de 32 bytes** para TX y 3 para RX. Si el TX FIFO está lleno (TX_FULL), no se puede
cargar otro ACK payload; el carro revisa esto antes de escribir.

#### 9.8.9 Receta para programarlo desde cero

**Inicialización (los dos):**

1. Configurar SPI (maestro, modo 0, MSB, ≤ 10 MHz), CSN y CE como salidas (CSN = 1, CE = 0), IRQ
   como entrada con pull-up (es de drenador abierto, activo en bajo).
2. Esperar **100 ms** desde que se alimenta el módulo.
3. Prueba de comunicación: escribir un valor en RF_CH, leerlo y compararlo (si MISO lee 0x00 o
   0xFF, el módulo no está conectado o no tiene alimentación).
4. `CONFIG = 0x0C` (apagado mientras se configura, CRC de 2 bytes).
5. `SETUP_AW = 0x03`, `RX_ADDR_P0 = TX_ADDR = "CARRO"` (5 bytes), `EN_AA = 0x01`,
   `EN_RXADDR = 0x01`, `SETUP_RETR = 0x2F`, `RF_CH = 76`, `RF_SETUP = 0x06`.
6. `FEATURE = 0x06`; leerlo: si no quedó en 0x06, mandar `ACTIVATE 0x73` y escribirlo de nuevo.
   Luego `DYNPD = 0x01`.
7. `FLUSH_TX`, `FLUSH_RX`, borrar STATUS (`STATUS = 0x70`).
8. `CONFIG = 0x0F` (carro, PRX) o `0x0E` (control, PTX). Esperar **2 ms** (arranque del cristal).
9. Carro: **CE = 1** (queda escuchando). Control: CE = 0 hasta que transmita.
10. Configurar la interrupción del pin IRQ por **flanco de bajada** (EXTI).

**Transmitir (control):** `W_TX_PAYLOAD` con los datos → pulso de **CE ≥ 10 µs** → esperar la IRQ →
leer STATUS: si TX_DS = 1, llegó (y si RX_DR = 1, el ACK traía datos: leerlos con R_RX_PL_WID y
R_RX_PAYLOAD hasta que RX_EMPTY = 1); si MAX_RT = 1, no llegó: `FLUSH_TX` y reintentar después →
**borrar las banderas** escribiendo 1 en STATUS (si no, el pin IRQ se queda en bajo y no hay más
flancos).

**Recibir (carro):** al bajar la IRQ → leer STATUS → borrar banderas → mientras RX_EMPTY = 0: leer
el largo (R_RX_PL_WID; si > 32, FLUSH_RX) y el paquete (R_RX_PAYLOAD) → procesar → cargar el
**próximo** ACK payload (`W_ACK_PAYLOAD`) si TX_FULL = 0.

**Errores típicos (todos nos pasaron o están previstos en el código):**

- Olvidar poner RX_ADDR_P0 = TX_ADDR en el transmisor → nunca recibe ACK → siempre MAX_RT.
- No borrar MAX_RT → el chip deja de transmitir.
- No borrar las banderas de STATUS → el pin IRQ no vuelve a subir → no hay más interrupciones
  (por eso `radio_check()` revisa cada 100 ms si el pin quedó en bajo).
- Clones que ignoran FEATURE/DYNPD sin `ACTIVATE` → el ACK payload no funciona.
- ARD muy corto con ACK payload → el PTX deja de esperar antes de que llegue el ACK.
- Alimentación con ruido o sin capacitor → reinicios del módulo (se detecta leyendo CONFIG).
- Escribir registros con CE = 1 en RX: la hoja de datos pide hacerlo en Standby/Power Down.


### 9.9 Enhanced ShockBurst explicado paso a paso

#### 9.9.1 La idea en una frase
**Enhanced ShockBurst (ESB)** es el "protocolo de enlace" que viene **dentro del chip** nRF24: se
encarga de armar el paquete, comprobar que llegó sin errores, confirmar la llegada (ACK) y repetir
si se perdió, **sin que el microcontrolador haga nada de eso**. El micro solo dice "manda estos
bytes" o "dame lo que llegó".

Analogía: es como mandar una carta certificada. Tú (el micro) escribes la carta (datos) y la dejas
en la oficina (TX FIFO). La oficina pone el sobre con la dirección (preámbulo + dirección), un sello
de control (CRC), la entrega, y espera el **acuse de recibo** (ACK). Si no llega el acuse, la vuelve
a mandar (hasta 15 veces). Al final te avisa: "entregada" (TX_DS) o "no se pudo" (MAX_RT). Y el
destinatario puede **meter su respuesta dentro del acuse de recibo** (ACK payload).

#### 9.9.2 ¿Qué hace el chip y qué hace nuestro programa?

| Lo hace el chip (hardware ESB) | Lo hace nuestro programa |
|---|---|
| Agregar preámbulo, dirección, campo de control y CRC | Decidir qué bytes mandar (texto, manejo, telemetría) |
| Modular y transmitir (GFSK) | Cargar los datos con `W_TX_PAYLOAD` / `W_ACK_PAYLOAD` |
| Verificar dirección y CRC al recibir | Leer el FIFO cuando baja la IRQ |
| Responder el ACK automáticamente | Decidir cada cuánto transmite el control (turnos de 10 ms) |
| Esperar el ACK y retransmitir (ARD, ARC) | Qué hacer si se agotan los reintentos (MAX_RT) |
| Descartar duplicados (PID) | Distinguir paquetes de texto, manejo y telemetría |
| Avisar por el pin IRQ | Failsafes (parar motores si no llegan datos) |

#### 9.9.3 Los dos papeles: PTX y PRX
- **PTX** (*Primary Transmitter*) = **el control**. Es el que **inicia** cada intercambio. Solo
  transmite cuando el programa se lo pide (pulso en CE).
- **PRX** (*Primary Receiver*) = **el carro**. Está **siempre escuchando** (CE = 1). Nunca inicia
  una transmisión: **solo responde ACKs**.

Esto define quién "manda el turno": el control. El carro solo puede hablar cuando le llega un
paquete, metiendo su respuesta en el ACK. Así nunca transmiten los dos a la vez (el nRF24 es
*half-duplex*: con una sola antena y un solo sintetizador no puede transmitir y recibir al mismo
tiempo).

#### 9.9.4 Caso normal: todo sale bien (con tiempos reales)

El control manda el paquete de manejo (4 bytes) y el carro tiene la telemetría (14 bytes) cargada
para el ACK:

```
 t (µs)   CONTROL (PTX)                                    CARRO (PRX, escuchando)
   0      el micro escribe W_TX_PAYLOAD [D1 acel dir bot]
          y da un pulso en CE
   0-130  el PLL se ajusta a 2476 MHz en modo TX
 130-235  transmite: preámbulo|"CARRO"|control|4 datos|CRC  ──►  el correlador reconoce "CARRO",
          (105 bits = 105 µs)                                     lee el campo de control (largo 4,
                                                                  PID), los datos y el CRC
 235      pasa a RX para esperar el ACK                           CRC correcto → datos al RX FIFO,
                                                                  RX_DR = 1 → pin IRQ baja
 235-365  ...esperando...                                         pasa a TX (130 µs de PLL)
 365-534  ◄── recibe el ACK con los 14 B de telemetría ──────     transmite el ACK con dirección
          (169 bits = 169 µs)                                     "CARRO" y el ACK payload
 534      CRC del ACK correcto → TX_DS = 1 y RX_DR = 1            TX_DS = 1 (salió el ACK con datos)
          pin IRQ baja                                            vuelve a RX
          → EXTI4 → radio_flag → estado RADIO:                    → EXTI4 → radio_flag → estado RADIO:
            borra las banderas, lee la telemetría                   borra banderas, lee [D1 ...],
                                                                    carga el PRÓXIMO ACK payload
```

**Todo el intercambio dura ≈ 0,55 ms**, muy poco comparado con el turno de 10 ms. El resto del
tiempo el radio está libre.

#### 9.9.5 Caso: se pierde el paquete
```
CONTROL: transmite ──X (interferencia, el CRC no coincide o no llega)     CARRO: no recibe nada válido
CONTROL: espera ARD = 750 µs, no llega ACK → retransmite el MISMO paquete (mismo PID)
CONTROL: transmite ─────────────────────────────────────────────►  CARRO: llega bien → ACK
CONTROL: recibe ACK → TX_DS = 1
```
El programa no se entera de que hubo un reintento: solo ve TX_DS. (El registro OBSERVE_TX cuenta los
reintentos, útil para medir la calidad del enlace.)

#### 9.9.6 Caso: se pierde el ACK (y por qué existe el PID)
```
CONTROL: transmite paquete PID = 2 ─────────────────────────────►  CARRO: llega bien → al RX FIFO
CONTROL: ...espera...                                ◄────X──────  CARRO: manda ACK, pero se pierde
CONTROL: no llegó ACK en 750 µs → retransmite PID = 2 ──────────►  CARRO: mismo PID y mismo CRC que el
                                                                    último → es un DUPLICADO:
                                                                    responde ACK pero NO lo pone otra
                                                                    vez en el RX FIFO
CONTROL: recibe ACK → TX_DS = 1
```
Sin el PID, el carro recibiría el comando dos veces (por ejemplo, ejecutaría `home` dos veces o
escribiría dos veces lo mismo). El PID son 2 bits (0, 1, 2, 3, 0, ...): el PTX lo aumenta solo
cuando se carga un paquete **nuevo**, no en los reintentos.

#### 9.9.7 Caso: el carro está apagado o fuera de alcance
```
CONTROL: transmite, espera 750 µs, retransmite... 15 veces (16 intentos en total)
         → MAX_RT = 1, pin IRQ baja
         el paquete sigue en el TX FIFO y el chip NO transmite más hasta borrar MAX_RT
```
Nuestro programa (link.c): borra MAX_RT, hace FLUSH_TX y en el siguiente turno de 10 ms vuelve a
mandar (el texto no se saca de la cola hasta que llegue TX_DS, así no se pierde lo que se escribió).
Tras 20 fallos seguidos marca "carro no responde". Peor caso de un intento fallido completo:
16 × (0,13 + 0,1 + 0,75) ms ≈ 16 ms.

#### 9.9.8 El ACK payload: cómo responde el carro
El ACK normalmente va vacío (solo confirma). Con `EN_ACK_PAY = 1`, el PRX puede **dejar datos
cargados** con `W_ACK_PAYLOAD`, y el chip los manda **automáticamente** dentro del próximo ACK.

Punto clave: **el carro tiene que cargar la respuesta ANTES de que llegue el paquete del control**,
porque el ACK sale 130 µs después de recibir: no hay tiempo para que el micro reaccione. Por eso:
1. El control pregunta (paquete N) → el carro responde con lo que ya tenía cargado.
2. El carro lee el paquete N, prepara la respuesta y la carga.
3. Esa respuesta sale con el ACK del paquete **N + 1** (10 ms después).

Por eso decimos que la respuesta va **"un turno atrasada"**, y por eso el control manda la
**consulta** (un byte 0) cuando no tiene nada que decir: para darle al carro ACKs donde responder.

El TX FIFO del carro tiene **3 lugares de 32 bytes**: puede tener hasta 3 ACK payloads esperando
(salen uno por cada paquete que llegue, en orden).

#### 9.9.9 Ejemplo completo: escribir `status` en el monitor
1. Escribes `status` + Enter → USART2 de la Nucleo → DMA → cola de radio del control (7 bytes).
2. Turno de texto (cada 20 ms): el control manda un paquete con `status\r` (7 bytes).
3. El carro lo recibe (RX_DR), arma la línea, ejecuta `status` y genera ~300 bytes de respuesta. La
   pone en su cola (1536 B) y carga los primeros 3 paquetes de 32 B en el TX FIFO.
4. Cada paquete que manda el control (texto/consulta o manejo, uno cada 10 ms) recibe en su ACK
   32 bytes de la respuesta (la telemetría se intercala cada 200 ms).
5. 300 B / 32 B ≈ 10 ACKs → la respuesta completa llega en ≈ **100 ms**.
6. El control escribe cada pedazo en el monitor serial por UART con DMA.

#### 9.9.10 ¿Qué tiene de "Enhanced"?
El ShockBurst original (nRF2401) solo armaba el paquete y verificaba el CRC. El **Enhanced** agregó:
- **Auto-ACK**: el receptor confirma solo.
- **Auto-retransmit**: el transmisor repite solo (ARD = espera, ARC = cantidad).
- **PID**: descarte de duplicados.
- **Largo dinámico** (DPL): paquetes de 1 a 32 bytes sin fijar el tamaño de antemano.
- **ACK payload**: datos de vuelta dentro del ACK.
- **MultiCeiver**: un PRX puede escuchar a 6 transmisores (6 "pipes" con direcciones distintas).
  Nosotros usamos solo el pipe 0.

#### 9.9.11 Resumen de parámetros de nuestro enlace

| Parámetro | Valor | Dónde |
|---|---|---|
| Papel | Control = PTX, carro = PRX | CONFIG bit PRIM_RX |
| Dirección | "CARRO", 5 bytes | SETUP_AW, TX_ADDR, RX_ADDR_P0 |
| Auto-ACK | sí, pipe 0 | EN_AA |
| Espera entre reintentos | 750 µs | SETUP_RETR (ARD = 2) |
| Reintentos | 15 | SETUP_RETR (ARC = 15) |
| CRC | 16 bits | CONFIG (EN_CRC, CRCO) |
| Largo | dinámico 1–32 B | FEATURE.EN_DPL, DYNPD |
| ACK con datos | sí | FEATURE.EN_ACK_PAY |
| Turno del control | 10 ms (texto y manejo alternados) | TIM10 en el control |
| Duración de un intercambio | ≈ 0,3–0,7 ms | depende del tamaño de los datos |


### 9.10 Cómo funciona el CRC (con un ejemplo a mano)

**Idea**: el transmisor calcula un "resumen" de los bits del paquete y lo manda al final. El receptor
calcula el mismo resumen con lo que recibió; si no coincide, hubo un error y el paquete se descarta
(no se manda ACK → el transmisor reintenta).

**Cómo se calcula**: los bits se tratan como los coeficientes de un polinomio y se **dividen** entre un
polinomio fijo llamado **generador**. El CRC es el **residuo**. La división se hace en **aritmética
módulo 2**: sumar y restar es lo mismo que **XOR** (1+1 = 0, sin "llevar"), por eso en hardware es
solo un registro de desplazamiento con unas compuertas XOR.

**Ejemplo pequeño** (CRC de 3 bits): datos `110101`, generador `1011` (= x³ + x + 1).

1. Se agregan 3 ceros (tantos como el grado del generador): `110101 000`.
2. División larga con XOR (cada vez que el bit de la izquierda es 1, se hace XOR con `1011`):

```
110101000
1011            XOR
-------
011001000
 1011           XOR
 -------
001111000
  1011          XOR
  -------
000100000
   1011         XOR
   -------
000001100
     1011       XOR
     -------
000000111   → residuo = 111  (este es el CRC)
```

3. Se transmite `110101` + `111` = `110101111`.
4. El receptor divide **todo** lo que recibió entre `1011`:
   - Si llegó bien (`110101111`) → residuo **000** → paquete correcto.
   - Si un bit cambió por ruido, por ejemplo `110001111` → residuo **111 ≠ 0** → error detectado.

**En el nRF24**: CRC de 16 bits con el generador `x¹⁶ + x¹² + x⁵ + 1` (CRC-16-CCITT, 0x1021), valor
inicial 0xFFFF, calculado sobre la **dirección + campo de control + datos**. Lo hace el chip solo
(CONFIG: EN_CRC = 1, CRCO = 1).

**Qué errores detecta** un CRC-16 bien elegido:
- Todos los errores de 1 bit y de 2 bits.
- Todos los errores con un número impar de bits cambiados (porque el generador tiene el factor x + 1).
- Todas las **ráfagas** de hasta 16 bits seguidos (típicas de una interferencia corta).
- De los demás errores, se le escapa solo 1 de cada 2¹⁶ = 65 536 (0,0015 %).

**¿Por qué no una suma (checksum)?** Una suma no detecta, por ejemplo, dos bytes intercambiados o dos
errores que se compensan; el CRC sí, y en hardware es igual de barato.

**¿Corrige errores?** No: solo **detecta**. La corrección la hace el protocolo pidiendo reenviar
(sin ACK → reintento).


---

## 10. IMU MPU-6050 por I2C1 (`imu.c`)

### 10.1 Protocolo I2C
Dos líneas (SCL reloj, SDA datos), **drenador abierto** con pull-up: los dispositivos solo llevan
la línea a 0, la resistencia la sube. Una lectura de registros:
```
START | 0x68<<1 + W | ACK | registro 0x3B | ACK | RESTART | 0x68<<1 + R | ACK | 14 bytes (ACK...) | NACK | STOP
```

- Dirección del MPU: **0x68** (pin AD0 a GND).
- Velocidad: **400 kHz** (modo rápido), duty 2 (tiempo bajo = 2 × tiempo alto).
- Leer los 14 bytes (aceleración, temperatura, giroscopio) toma ≈ 0,4 ms.
- Antes de configurar se "limpia" el bus con pulsos de SCL: si el micro se reinició a mitad de una
  lectura, el MPU puede tener SDA en bajo y bloquear el bus.
- Se usan PB8/PB9 porque PB6/PB7 (los pines usuales de I2C1) ahora son del encoder derecho (TIM4).

### 10.2 Configuración del sensor

| Registro | Valor | Efecto |
|---|---|---|
| PWR_MGMT_1 (0x6B) | 0x01 | Despierta el sensor, reloj = PLL del giroscopio X (más estable) |
| CONFIG (0x1A) | 0x05 | Filtro pasa bajos (DLPF) ≈ **10 Hz** (quita la vibración de los motores) |
| SMPLRT_DIV (0x19) | 9 | Muestreo = 1 kHz / (1 + 9) = **100 Hz** |
| GYRO_CONFIG (0x1B) | 0x00 | ±250 °/s → **131 cuentas = 1 °/s** |
| ACCEL_CONFIG (0x1C) | 0x00 | ±2 g → 16384 cuentas = 1 g |

Se lee cada 100 ms (sin interrupción, el pin INT no se usa).

### 10.3 ¿Por qué no se lee más rápido (por ejemplo a 100 Hz o 1 kHz)?
Leerlo más rápido ayudaría a detectar derrapes y a calcular mejor el rumbo en curvas rápidas, pero
se decidió no hacerlo porque:

1. **Bloquea la CPU**: la lectura de 14 bytes por I2C a 400 kHz tarda ~0,4 ms y `HAL_I2C_Mem_Read`
   espera sin hacer nada más. A 100 Hz es el 4 % del tiempo (aceptable), pero a 1 kHz sería el 40 % y
   se retrasarían el radio y la UART. La solución sería I2C con **DMA** disparado por el pin **INT**
   del MPU (PA1, ya cableado).
2. **Más ruido**: el filtro interno (DLPF) está en 10 Hz justamente para quitar la vibración de los
   motores. Para ver eventos de 0,1 s habría que abrirlo a ~44 Hz y entraría más vibración, que habría
   que filtrar por software y calibrar.
3. **Más riesgo en el bus I2C**: más tráfico con los motores al lado = más errores o bloqueos del bus;
   habría que agregar recuperación del bus en marcha (hoy solo se hace al arrancar).
4. **El programa trabaja cada 100 ms**: habría que juntar las muestras de cada ventana. Lo más simple
   sería usar el **FIFO interno del MPU** (guarda muestras a 100 Hz y se leen ~120 bytes juntos cada
   100 ms, ~3 ms de I2C).
5. **Tiempo y riesgo**: ~1 h (FIFO) a 2–3 h (DMA + interrupción) con pruebas, y el día de la
   sustentación podía dañar la odometría que ya funcionaba. Para lo que se necesita hoy (integrar el
   giroscopio para el rumbo), 10 Hz con filtro de 10 Hz es suficiente. Queda como **trabajo futuro**.

---

## 11. Batería: ADC1 en PA5 (`vbat.c`)

- Batería **2S de litio**: 8,4 V llena, 7,4 V nominal, ~6,6 V vacía (no bajar de 3,2 V por celda).
- Divisor: `VBAT — 20 kΩ — PA5 — 6,8 kΩ — GND` → `V(PA5) = VBAT × 6,8 / 26,8`.
  8,4 V → 2,13 V en el pin (dentro de 0–3,3 V del ADC).
- ADC1: reloj PCLK2/4 = **25 MHz** (máximo 36), **12 bits** (0..4095), muestreo de **480 ciclos**
  (alto, porque el divisor tiene impedancia alta y el capacitor interno del ADC necesita tiempo para
  cargarse). Cada conversión ≈ (480 + 12) / 25 MHz ≈ 20 µs.
- Se promedian **8 conversiones** para bajar el ruido.
- `mV = raw × 3300 / 4095 × 3,941`. Resolución ≈ 3,2 mV de batería.
- El % sale de una tabla voltaje por celda → % (la descarga del litio no es lineal).

**Ojo**: con los motores andando el voltaje cae (resistencia interna); un % bajo en movimiento no
siempre significa batería vacía, pero si en reposo marca < 7,0 V hay que cargarla.

---

## 12. UART con DMA (`app.c` de los dos)

- USART2, **115200 baudios, 8N1** (8 datos, sin paridad, 1 stop) → 10 bits por byte →
  11 520 bytes/s (86,8 µs por byte).
- **Recepción**: DMA1 Stream5 (canal 4) con dos bloques de 32 bytes ("ping-pong"). El DMA llena un
  bloque mientras la máquina de estados procesa el otro. El bloque termina al llenarse **o al
  detectar la línea inactiva (IDLE)**, así un comando corto se procesa al instante.
- **Transmisión**: DMA1 Stream6. Las respuestas se juntan en un búfer de 2048 bytes y se envían de
  una vez; mientras el DMA transmite, la CPU sigue trabajando.
- En la Nucleo, USART2 (PA2/PA3) está cableada al ST-Link, que la convierte en un puerto USB
  (`/dev/ttyACM0` en Linux, `COMx` en Windows).

**¿Por qué DMA?** A 115200 llega un byte cada 87 µs; con interrupción por byte la CPU se
interrumpe miles de veces por segundo. Con DMA el hardware copia los datos solo.

### 12.1 La USART a fondo

**Qué es.** USART = *Universal Synchronous/Asynchronous Receiver-Transmitter*. La usamos en modo
**asíncrono** (UART): no hay un cable de reloj compartido; los dos lados acuerdan de antemano la
velocidad (115200 baudios) y cada uno mide el tiempo con su propio reloj.

**Cables.** TX de uno va a RX del otro, y GND común. En reposo la línea está en **1 (3,3 V)**.
- Carro: PA2 = TX, PA3 = RX (USART2, AF7).
- Control: PA2/PA3 van al **ST-Link** de la Nucleo, que convierte la UART en un puerto **USB**
  (clase CDC, "puerto COM virtual": `/dev/ttyACM0` o `COMx`). Por eso el monitor serial del PC habla
  directo con la Nucleo por el mismo cable USB con que se programa.

**La trama 8N1** (8 datos, sin paridad, 1 bit de parada). Ejemplo: la letra `'s'` = 0x73 = `0111 0011`:

```
reposo  inicio  b0 b1 b2 b3 b4 b5 b6 b7  parada  reposo
  1       0     1  1  0  0  1  1  1  0     1       1 ...
 ‾‾‾‾\_______/‾‾‾‾‾\_____/‾‾‾‾‾‾‾‾\__/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾
         ← cada bit dura 1/115200 s = 8,68 µs →
```
- **Bit de inicio** (0): el flanco de 1 → 0 le avisa al receptor que empieza un byte y le permite
  sincronizarse. Como cada byte se resincroniza con su propio bit de inicio, los dos relojes solo
  tienen que coincidir durante 10 bits (tolerancia de ~±3–4 %).
- **Datos**: 8 bits, el **menos significativo primero** (LSB first).
- **Bit de parada** (1): devuelve la línea a reposo y separa un byte del siguiente.
- 10 bits por byte → 115200 / 10 = **11 520 bytes/s** → **86,8 µs por byte**.

**Generador de baudios.** USART2 está en APB1 = 50 MHz. Con *oversampling* de 16:
```
USARTDIV = f_PCLK / (16 · baudios) = 50 000 000 / (16 · 115 200) = 27,127
BRR: mantisa = 27, fracción = 0,127 · 16 ≈ 2  → BRR = (27 << 4) | 2 = 0x1B2
baudios reales = 50 MHz / (16 · 27,125) = 115 207  → error 0,006 %  (excelente)
```
(HAL calcula esto solo con `HAL_UART_Init` a partir de `BaudRate`.)

**Cómo recibe un bit (oversampling ×16).** El receptor muestrea la línea 16 veces por bit. Al ver
el flanco de bajada del bit de inicio, se ubica en el **centro** de cada bit y toma las muestras
**8, 9 y 10**: decide por mayoría (2 de 3). Si las 3 no coinciden marca **NE** (*noise error*).
Así un pico de ruido corto no cambia el bit.

**Banderas de error** (registro SR):
- **ORE** (*overrun*): llegó un byte nuevo antes de leer el anterior → se pierde uno. Con DMA no pasa.
- **FE** (*framing error*): el bit de parada salió en 0 → baudios distintos o ruido.
- **NE** (*noise*): las 3 muestras del centro no coincidieron.
- **PE** (*parity*): solo si se usa paridad (nosotros no).
Nuestro programa las cuenta en la interrupción de error y las informa en el estado UART_ERROR
(el mensaje `[uart error 0x04, reception restarted]` era un NE/FE: ruido al conectar).

**Registros principales:** `DR` (dato: al escribir sale, al leer entra), `SR` (banderas: TXE = puedo
escribir otro, TC = terminó de salir todo, RXNE = llegó un byte, IDLE = línea inactiva, errores),
`BRR` (baudios), `CR1` (UE = encender, TE/RE = habilitar TX/RX, M = 8 o 9 bits, PCE = paridad,
interrupciones), `CR3` (DMAT/DMAR = pedir DMA al transmitir/recibir).

**Recepción con DMA + IDLE (lo que hace nuestro programa):**
1. `HAL_UARTEx_ReceiveToIdle_DMA(buffer, 32)`: cada byte que llega (RXNE), el DMA1 Stream5 lo copia
   solo a la RAM, sin usar la CPU.
2. La transferencia termina cuando: se llenan los **32 bytes**, o la línea queda en reposo durante
   un byte completo (~87 µs) → bandera **IDLE**. Así un comando corto como `status\r` se entrega
   apenas termina, sin esperar a llenar 32.
3. Se llama `HAL_UARTEx_RxEventCallback(Size)`: la ISR solo marca el bloque como listo y arranca el
   DMA sobre el **otro** bloque (ping-pong: mientras uno se procesa, el otro recibe).
4. La máquina de estados (UART_RX) procesa el bloque byte a byte: arma la línea hasta `\r` o `\n`
   y ejecuta el comando.
5. Si los dos bloques están ocupados (el programa no alcanzó a procesar), se pausa la recepción
   para no sobrescribir y se avisa.

**Transmisión con DMA:**
1. Las respuestas se juntan en `tx_fill` (2048 B).
2. Si el DMA está libre, se copian a `tx_dma_buf` y `HAL_UART_Transmit_DMA` arranca el DMA1 Stream6:
   él escribe cada byte en `DR` cuando TXE = 1.
3. Al terminar, la interrupción pone `tx_busy = false`, y si hay más texto pendiente se envía.
Se usan **dos buffers** porque el DMA lee de `tx_dma_buf` mientras el programa sigue agregando texto
a `tx_fill`.

**¿Por qué DMA y no interrupción por byte?** A 115200 llega un byte cada 87 µs: serían ~11 500
interrupciones por segundo solo para la UART. Con DMA hay 1 interrupción por bloque.

**¿Por qué 115200?** Es estándar en todos los monitores seriales, rápido para texto (una respuesta de
300 B tarda 26 ms) y el error de baudios a 50 MHz es despreciable.


---

## 13. Timers de tiempo: TIM10 y TIM11

| Timer | Reloj | Prescaler | ARR | Periodo | Uso |
|---|---|---|---|---|---|
| TIM10 | 100 MHz | 9999 (→ 10 kHz) | 99 | **10 ms** | Carro: cuenta 10 → evento DRIVE cada 100 ms. Control: turno de radio cada 10 ms, OLED cada 50 ms |
| TIM11 | 100 MHz | 9999 (→ 10 kHz) | 2499 | **250 ms** | Heartbeat (LED). En el control el periodo cambia: 100 ms buscando carro, 500 ms conectado |

**¿Por qué no usar `HAL_GetTick()` para todo?** Se usa para timeouts (failsafes), pero las tareas
periódicas usan un timer propio para que el periodo sea exacto y genere un evento en la máquina de
estados.

---

## 14. Odometría: dónde está el carro (`odom.c`)

Cada 100 ms:

1. **Distancia**: `d = (dL + dR) / 2 × 1,055 mm` (promedio de las dos ruedas).
2. **Rumbo**: `rumbo += (gz − bias) / 131 × 0,1 s` (el giroscopio Z da °/s; integrado da grados).
3. **Posición**: `x += d × cos(rumbo)`, `y += d × sin(rumbo)`.

- **Bias del giroscopio**: aunque esté quieto marca unos °/s. Cuando las dos ruedas están
  detenidas se sabe que no gira, así que en ese momento se ajusta el bias (promedio lento 95/5).
- Se guarda un punto de la ruta cada 5 cm (para el mapa del control).
- `odom reset` (o "Borrar mapa" en el menú): el punto actual pasa a ser (0, 0) y se borra la
  grabación de home.

**¿Por qué no usar el acelerómetro para la posición?** Habría que integrarlo dos veces y el error
crece con el tiempo al cuadrado: en segundos ya son metros. **¿Por qué no calcular el rumbo con la
diferencia de las ruedas?** Con dirección tipo carro (servo) las ruedas traseras patinan un poco
en las curvas; el giroscopio mide el giro real.

---

## 15. Volver a home (`nav.c`)

Hay dos formas (desde el menú del control o por comando):

### 15.1 Por la ruta (`home`) – desanda el camino exacto

- **Grabar** (siempre, mientras no está volviendo): cada 100 ms se guarda un tramo
  `{ángulo del servo, cuentas avanzadas}`. Si el ángulo y el sentido son iguales al tramo anterior,
  se suman (una recta larga = un solo tramo). Hasta **1500 tramos**.
- **Volver**: recorre los tramos del último al primero con el **mismo ángulo** pero en
  **sentido contrario** (en reversa). Con dirección tipo carro, retroceder con el mismo ángulo
  recorre el mismo arco → el carro desanda su camino sin dar la vuelta.
- Motores: **PWM fijo del 80 %** (`NAV_PWM` en `drive.h`), **sin el control PI**. En el piso las
  ruedas no arrancaban con menos de ~80 %, y para desandar la ruta lo que importa son las **cuentas
  recorridas**, no la velocidad exacta.
- Solo usa encoders (no el giroscopio): se puede probar con las ruedas en el aire.
- Si un tramo se pasa (inercia), lo que sobró se descuenta del tramo siguiente, así el error no se
  acumula.

### 15.2 Directo (`home direct`) – en línea recta

- Cada 100 ms: ángulo hacia (0, 0) con `atan2`, error = ese ángulo − rumbo actual.
- El servo gira proporcional al error (control P, máximo ±25°). Avanza con el mismo **PWM fijo del
  80 %**. Llega cuando está a menos de **10 cm**.

### 15.3 Qué se corrigió (18/12)

1. **Se cancelaba solo**: al presionar el SW del joystick derecho para elegir "home", la palanca se
   mueve un poco; antes **cualquier** movimiento del joystick cancelaba el regreso, así que se
   cancelaba en el mismo instante. Ahora mientras vuelve, el joystick solo lo cancela si se mueve
   más del **40 %**.
2. **No arrancaba**: pedía 1000 y 500 cuentas/s con el PI, y en el piso las ruedas no se movían
   hasta ~80 % de PWM (el PI tardaba segundos en subir). Ahora home usa **PWM fijo del 80 %**.
   (Para el joystick, el PI tiene además un **20 % mínimo** en el feedforward.)
3. Cualquier comando de motor (`m`, `v`, `stop`, ...) o mover el joystick > 40 % lo cancela; lo que
   falta se conserva (otro `home` continúa).
4. Seguridad: máximo 3 minutos volviendo.

### 15.4 Limitación: el derrape de las ruedas
Al arrancar cada tramo al 80 % las ruedas **patinan**: los encoders cuentan vueltas que el carro
no avanzó de verdad. Como el regreso por la ruta solo usa encoders, ese patinaje queda como error
y el carro no llega exactamente al punto de partida (llega cerca). El rumbo de la odometría no se ve
afectado porque viene del giroscopio, pero la distancia sí.

Formas de mejorarlo:

- **Control de tracción simple**: arrancar al 80 % solo ~0,2 s (para vencer la fricción estática) y
  luego bajar a ~55 %, para que no patine.
- **Fusión con el acelerómetro (trabajo futuro)**: comparar cada 100 ms la aceleración que indican
  los encoders (cambio de velocidad de las ruedas) con la que mide el acelerómetro en el eje de
  avance. Si las ruedas aceleran mucho más de lo que el carro acelera de verdad, están patinando y
  esa distancia no se cuenta (o se usa la del acelerómetro). No se implementó porque:
  1. el MPU se lee cada 100 ms con un filtro de 10 Hz, y un derrape dura ~0,1–0,3 s (se verían 1 a
     3 muestras); habría que leerlo a 100 Hz o más;
  2. el acelerómetro es muy ruidoso con la vibración de los motores, y una inclinación de solo 1°
     mete ≈ 0,017 g de gravedad, parecido a la aceleración real del carro;
  3. los umbrales hay que calibrarlos con muchas pruebas en el piso.
  Una detección simple de derrape serían unas horas de trabajo; una fusión completa (filtro
  complementario o Kalman para la distancia), días. Hoy el sistema **ya fusiona** encoders (distancia)
  con giroscopio (rumbo); el siguiente paso natural sería esta fusión con el acelerómetro.

---

## 16. El control (Nucleo): joysticks, OLED y menú

### 16.1 Joysticks: ADC1 + DMA2 en modo circular (`joystick.c`)

- Cada joystick son 2 potenciómetros a 3,3 V (centro ≈ 2048) y un pulsador a GND.
- ADC1 en **modo scan** (4 canales seguidos: PA1, PA0, PA7, PA6) y **continuo** (al terminar vuelve
  a empezar). Reloj 25 MHz, 480 ciclos por canal → una vuelta de 4 canales ≈ 79 µs (~12 700 veces
  por segundo).
- **DMA2 Stream0 canal 0, circular**: copia cada resultado en `adc_raw[4]`. El arreglo siempre tiene
  la última lectura **sin que la CPU haga nada** y sin interrupciones.
- **Calibración** al encender: se promedian 16 lecturas con los joysticks quietos → centro.
  (**No tocar los joysticks al prender el control**.)
- Conversión a −100..100: se resta el centro y se escala **por separado** cada lado (el centro casi
  nunca es 2048 exacto). **Zona muerta ±10 %** → 0 (para que el carro no se mueva por ruido) y
  fuera de ella se reescala para que siga llegando a 100.

**¿Por qué DMA circular y no leer el ADC cuando se necesita?** Leer 4 canales a mano exige
arrancar, esperar y leer cada uno. Con scan + DMA el hardware lo hace todo.

### 16.2 OLED SH1106 128×64 por I2C1 (`oled.c`, `screen.c`)

- Dirección **0x3C**, I2C a 400 kHz en PB6/PB7. Es SH1106 (132 columnas internas, las 128 visibles
  empiezan en la columna 2); girada 180°.
- La imagen se dibuja en RAM (1024 bytes = 128 columnas × 8 páginas de 8 filas) y se envía **una
  página cada 50 ms** (≈ 3 ms de I2C cada vez) para no detener la máquina de estados. Al cambiar de
  pantalla se envían las 8 de una vez (~26 ms) para que se sienta inmediato.
- Pantallas (SW derecho cambia): **Estado** (enlace, batería, acelerador, dirección), **Mapa** (ruta
  del carro con la telemetría), **Info** (posición, rumbo, modo).
- **Menú** (SW izquierdo abre/cierra; joystick izquierdo mueve el cursor; SW derecho elige):
  Volver a home (ruta), Home directo, Detener, Borrar mapa, ver Mapa/Estado/Info, PI on/off, Acerca
  de, Salir. Las opciones mandan **el mismo comando de texto** que se escribiría en el monitor
  (`home`, `home direct`, `stop`, `odom reset`, `pi on/off`).
- Con el menú abierto se manda acelerador y dirección en 0 (el carro no se mueve).

### 16.3 Máquina de estados del control

| Fuente | Cada cuánto | Evento → Estado | Qué hace |
|---|---|---|---|
| TIM10 | 10 ms | `EV_LINK` → `LINK` | Alterna: un turno manda texto (o la consulta `0`), el siguiente lee los joysticks y manda el paquete de manejo |
| TIM10 | 50 ms | `EV_DISPLAY` → `DISPLAY` | Dibuja la pantalla en RAM o envía una página de 8 filas a la OLED |
| EXTI4 (IRQ del nRF) | después de cada envío | `EV_RADIO` → `RADIO` | Lee TX_DS (llegó), MAX_RT (no llegó) y los ACK con texto o telemetría |
| USART2 IDLE / DMA | al escribir en el monitor | `EV_UART_RX` → `UART_RX` | Pasa lo escrito a la cola del radio (512 bytes) |
| DMA1 Stream6 | fin de envío | `EV_UART_TX` | Escribe en el monitor lo que respondió el carro |
| TIM11 | 100 / 500 ms | `EV_BLINK` → `BLINK` | LED en PH1: rápido = buscando carro, lento = conectado |

- **El control nunca pierde lo que se escribió**: un paquete de texto solo se saca de la cola cuando
  llega el ACK (TX_DS). Si falla (MAX_RT), se repite en el siguiente turno.
- Si pasan 50 ms sin que llegue la IRQ del nRF, se libera el radio (por si se perdió el flanco).
- El botón azul **B1** activa/desactiva imprimir en el monitor los valores crudos de los joysticks,
  el centro calibrado y lo que se le manda al carro (1 de cada 10 paquetes = cada 200 ms).
- Batería del carro en la OLED: viene en la telemetría; si no llega telemetría en 2 s, se marca
  como no válida.
- El mapa guarda hasta 200 puntos (uno cada 3 cm que se mueva el carro) y se escala para caber en
  128 × 54 píxeles.

---

## 17. Comandos (monitor serial, por cable o por radio)

| Comando | Qué hace |
|---|---|
| `help` | Lista de comandos |
| `status` | Todo el estado: enlace, modo, PWM, velocidad, setpoint, servo, batería, posición, IMU, reinicios del radio |
| `m <izq> <der>` | PWM directo en % (−100..100). Failsafe 3 s |
| `v <izq> <der>` | Velocidad con PI, en cuentas/s |
| `pi [on\|off\|<kp> <ki>]` | Ver/cambiar ganancias o encender/apagar el PI del joystick |
| `stream on/off` | Imprime cada 100 ms velocidad, setpoint y PWM |
| `odom [reset\|path]` | Posición, reiniciar origen, ver ruta |
| `home` / `home direct` | Volver al inicio (ruta / directo) |
| `stop` / `brake` | Rueda libre / freno |
| `servo <grados>` / `servous <µs>` | Mover la dirección |
| `center [µs]` | Ver o cambiar en vivo el centro del servo (ruedas rectas) |
| `vbat`, `imu`, `nrf`, `enc`, `speed`, `test`, `inv`, `info`, `blink` | Pruebas de cada periférico |

---

## 18. Cómo compilar y grabar desde VS Code

### 18.1 Abrir bien el proyecto

1. En VS Code: **File → Open Folder…** y elegir **`Proyecto_Final`** (no la carpeta del repositorio
   completo: la de arriba tiene configurado otro proyecto, `Taller_PWM`, y CMake compilaría ese).
2. Si pregunta por el "configure preset", elegir **Debug**.

### 18.2 Conectar el ST-Link V2 a la Black Pill
| ST-Link V2 | Black Pill (header de 4 pines, lado opuesto al USB-C) |
|---|---|
| SWDIO | DIO (PA13) |
| SWCLK | CLK (PA14) |
| GND | GND |
| 3.3V | **Solo si la batería está desconectada.** Con la batería prendida, no conectarlo |

### 18.3 Grabar (lo más fácil: la tarea)
Se agregó en `Proyecto_Final/.vscode/tasks.json` la tarea **"Grabar Black Pill"**:

- **Ctrl+Shift+B** (es la tarea de build por defecto), o
- **Terminal → Run Task… → Grabar Black Pill**.

Compila y graba con STM32CubeProgrammer, eligiendo el ST-Link **por número de serie**
(`E1007200D0D2139393740544`), así no se confunde con el ST-Link de la Nucleo si los dos están
conectados (esa era la razón más probable de "no reconoce la Black Pill"). Al final debe decir
`Download verified successfully` y el carro arranca solo.

### 18.4 Depurar (Run and Debug)
La configuración "STM32Cube: Launch ST-Link GDB Server" también sirve, pero toma **el primer
ST-Link que encuentre**: para depurar el carro, **desconectar el USB de la Nucleo** primero.

### 18.5 Si no lo reconoce

1. `lsusb` debe mostrar `0483:3748 STMicroelectronics ST-LINK/V2`. Si no aparece: otro puerto USB,
   sin hub, y revisar el cable.
2. Si aparece y se desconecta solo: quitar el pin de 3,3 V (con la batería prendida) o probar otro
   puerto.
3. Si dice "no target found": revisar SWDIO/SWCLK (a veces vienen marcados al revés en el clon) y
   GND común.
4. La Nucleo (control) se graba igual desde la carpeta `Control_Remoto` con su ST-Link integrado.

---

## 19. Números clave para la sustentación

| Qué | Valor |
|---|---|
| Reloj de los dos micros | 100 MHz (carro: HSE 25 MHz; control: HSI 16 MHz) |
| PWM de motores | TIM1, 20 kHz, ARR 4999, máximo 100 % |
| Servo | TIM2, 50 Hz, 1 µs por cuenta, centro 1465 µs, ±25° |
| Encoders | TIM3/TIM4 modo x4, ~140 cuentas/vuelta, 1,055 mm/cuenta, muestreo 100 ms |
| Control PI | Kp 0,01, Ki 0,02, dt 0,1 s, FF + 20 %, anti-windup |
| Radio | nRF24L01, 2476 MHz, 1 Mbps, 0 dBm, CRC 16, 15 reintentos de 750 µs, ACK payload |
| SPI | SPI2, 6,25 MHz, modo 0, MSB primero |
| I2C | 400 kHz; MPU-6050 en 0x68 (±250 °/s, DLPF 10 Hz, 100 Hz); OLED SH1106 en 0x3C |
| UART | 115200 8N1 con DMA (RX ping-pong 2×32 B + IDLE, TX 2048 B) |
| ADC batería | 12 bits, 25 MHz, 480 ciclos, 8 promedios, divisor 20k/6,8k |
| ADC joysticks | scan 4 canales + DMA circular, zona muerta ±10 % |
| Manejo | paquete de 4 B cada 20 ms; telemetría de 12 B cada 200 ms |
| Home | PWM fijo 80 %, sin PI; se cancela con joystick > 40 % |
| Failsafes | joystick 500 ms, enlace 1 s, comando m 3 s, home 3 min |

---

## 20. Posibles preguntas del profesor (con respuesta)

### Arquitectura y software

1. **¿Por qué una máquina de estados y no meter todo en las interrupciones?**
   Las ISR deben ser cortas: si una tarda, retrasa a las demás (se perderían bytes de UART o
   paquetes del radio). Las ISR solo levantan banderas y la máquina de estados hace el trabajo en el
   lazo principal, sin bloquear (`HAL_Delay` solo se usa al arrancar).
2. **¿Qué pasa si llegan dos eventos a la vez?** `get_next_event()` los revisa en orden de prioridad;
   se atiende uno, se vuelve a IDLE y en la siguiente vuelta se atiende el otro. Ninguno se pierde
   porque las banderas quedan levantadas.
3. **¿Por qué no usaron un RTOS (FreeRTOS)?** Pocas tareas, periódicas y cortas: la máquina de
   estados es más simple, determinista y fácil de depurar; además es el estilo del curso.
4. **¿Qué es `volatile` y dónde lo usan?** Variables que cambia una interrupción (`radio_flag`,
   `drive_flag`, `tx_busy`...). Le dice al compilador que siempre lea la memoria y no use una copia
   guardada en un registro.

### Motores y control

5. **¿Por qué 20 kHz de PWM?** Por encima de lo audible: a pocos kHz los motores chillan.
6. **¿Cómo cambian el sentido de giro?** DRV8833: PWM en IN1 y 0 en IN2 = adelante; al revés = atrás;
   los dos en 0 = rueda libre; los dos en 1 = freno.
7. **¿Cómo miden la velocidad?** TIM3 y TIM4 en modo encoder x4 cuentan solos los flancos de las dos
   señales en cuadratura. Cada 100 ms se resta la cuenta anterior (como `int16_t`, así el desborde
   no afecta) y se multiplica por 10 → cuentas/s.
8. **¿Cómo sabe el encoder el sentido?** Las dos señales están desfasadas 90°; según cuál cambia
   primero el timer suma o resta.
9. **Explique el PI.** `PWM = FF + Kp·error + integral`. El feedforward da el PWM esperado para esa
   velocidad, P reacciona al error actual, I elimina el error permanente (las dos ruedas terminan
   iguales → va recto). Anti-windup: la integral no crece cuando el PWM está saturado.
10. **¿Por qué no PID?** La derivada amplifica el ruido de la medida (resolución de 10 cuentas/s
    cada 100 ms). Para velocidad de motor DC el PI es suficiente.
11. **¿Cómo escogieron Kp y Ki?** Empíricamente con `stream on` y el comando `pi <kp> <ki>`: se subió
    Kp hasta que respondiera rápido sin oscilar, y Ki para quitar el error en estado estable.
12. **¿Por qué el límite de PWM era 70 % y luego 100 %?** Los N20 son de 6 V y la batería da hasta
    8,4 V (70 % ≈ 5,9 V). En el piso, con la batería a 7,5 V, el carro no tenía fuerza, por eso se
    subió a 100 % (con cuidado de no dejar los motores trabados).
13. **¿Qué es el feedforward mínimo del 20 %?** Fricción estática: el motor no arranca con poco PWM.
    Se suma 20 % con el signo del setpoint para que arranque enseguida y el PI corrija desde ahí.

### Dirección, odometría y home

14. **¿Cómo generan la señal del servo?** TIM2 con prescaler 99 → 1 µs por cuenta, ARR 19999 →
    20 ms (50 Hz). El CCR es directamente el ancho del pulso en µs (centro 1465 µs).
15. **¿Cómo calculan la posición?** Distancia = promedio de los dos encoders × 1,055 mm/cuenta; rumbo =
    integral del giroscopio Z; `x += d·cos(rumbo)`, `y += d·sin(rumbo)`.
16. **¿Por qué no usan el acelerómetro para la posición?** Hay que integrarlo dos veces; el error
    crece con el tiempo al cuadrado (en segundos son metros).
17. **¿Cómo corrigen la deriva del giroscopio?** Cuando las dos ruedas están quietas el carro no gira:
    ahí se actualiza el bias con un promedio lento y no se integra.
18. **¿Cómo funciona volver a home por la ruta?** Se graban tramos `{ángulo del servo, cuentas}` y se
    recorren al revés, en reversa y con el mismo ángulo: con dirección tipo carro se repite el mismo
    arco.
19. **¿Por qué no llega exactamente al inicio?** Derrape de las ruedas al arrancar: los encoders
    cuentan vueltas que el carro no avanzó (ver §15.4). Mejoras: control de tracción o fusión con el
    acelerómetro.
20. **¿Y home directo?** Calcula el ángulo hacia (0, 0) con `atan2`, lo compara con el rumbo y mueve el
    servo proporcional al error (control P). Para a menos de 10 cm.

### Comunicación

21. **¿Por qué nRF24L01 y no Bluetooth/WiFi?** Bajo consumo, latencia baja (< 1 ms por paquete),
    reintentos y CRC por hardware, simple por SPI y barato.
22. **¿Cómo responde el carro si nunca transmite?** Con **ACK payload**: carga la respuesta en el nRF
    y sale automáticamente dentro del ACK del siguiente paquete del control. Así no hay colisiones.
23. **¿Qué pasa si se pierde un paquete?** El nRF reintenta solo hasta 15 veces (cada 750 µs). Si se
    agotan, el control lo vuelve a mandar en el siguiente turno. Si el carro deja de recibir
    acelerador 500 ms, para los motores (failsafe).
24. **¿Cómo distinguen un paquete de manejo de uno de texto?** El texto es ASCII (< 0x80); los
    binarios empiezan con 0xD1 (manejo) o 0xD2 (telemetría) y tienen largo fijo (4 y 12 bytes).
25. **¿Por qué el canal 76?** 2476 MHz queda por encima de los canales WiFi más usados (1, 6, 11 llegan
    hasta ~2473 MHz).
26. **Explique SPI.** Maestro/esclavo, 4 hilos (SCK, MOSI, MISO, CSN), full-duplex: por cada byte que
    sale entra otro. Modo 0, 6,25 MHz, MSB primero. El primer byte que devuelve el nRF es STATUS.
27. **Explique I2C.** 2 hilos (SCL, SDA) de drenador abierto con pull-up, direcciones de 7 bits, cada
    byte con ACK. START, dirección + W, registro, RESTART, dirección + R, datos, NACK, STOP. 400 kHz.
28. **Explique la UART.** Asíncrona: sin reloj compartido, los dos acuerdan la velocidad (115200).
    Cada byte: bit de inicio (0), 8 datos (LSB primero), bit de parada (1) → 10 bits por byte.
29. **¿Por qué DMA en la UART?** Para no interrumpir la CPU por cada byte; el DMA copia y avisa al
    terminar un bloque o cuando la línea queda inactiva (IDLE), así los comandos cortos se procesan
    al instante.
30. **¿Por qué a veces se perdía la conexión y qué hicieron?** Caídas de voltaje al arrancar los
    motores pueden reiniciar el nRF24 (queda apagado y sin configuración). El carro revisa el
    registro CONFIG cada 500 ms y lo reconfigura si cambió; además se recomienda el capacitor de
    100 µF junto al módulo.

### El control

31. **¿Cómo leen 4 ejes de joystick sin ocupar la CPU?** ADC1 en modo scan + continuo y DMA2 en modo
    circular: el hardware llena `adc_raw[4]` todo el tiempo y el programa solo lee el arreglo.
32. **¿Para qué la zona muerta y la calibración?** El centro de los potenciómetros no es exacto ni
    estable; ±10 % alrededor del centro calibrado al encender cuenta como 0 para que el carro no se
    mueva solo.
33. **¿Por qué la OLED se actualiza por páginas?** Enviar la pantalla completa por I2C tarda ~26 ms;
    una página cada 50 ms (~3 ms) no detiene la máquina de estados (el radio sigue cada 10 ms).
34. **¿Qué pasa si se apaga el control?** El carro deja de recibir manejo: a los 500 ms para los
    motores y centra la dirección; a 1 s marca el enlace como caído.
35. **¿Qué pasa si se apaga el carro?** El control cuenta 20 fallos seguidos (~0,3 s), muestra "carro
    no responde" y el LED de PH1 parpadea rápido; al volver, se reconecta solo.

### Batería y hardware

36. **¿Cómo miden la batería?** Divisor 20 kΩ / 6,8 kΩ a PA5 (8,4 V → 2,13 V), ADC de 12 bits con
    muestreo largo (480 ciclos, porque el divisor tiene alta impedancia), 8 promedios, y una tabla
    voltaje-por-celda → % porque la descarga del litio no es lineal.
37. **¿Por qué el % baja cuando el carro anda?** La resistencia interna de la batería: con corriente
    alta el voltaje cae. El valor confiable es en reposo.
38. **¿Por qué PA15 para el servo si es de JTAG?** Se programa por SWD (solo PA13/PA14), así que JTDI
    (PA15) queda libre y es el canal 1 de TIM2.
39. **¿Qué mejorarían?** Leer el MPU más rápido con FIFO/DMA (§10.3), fusión encoders + acelerómetro
    para detectar derrape (§15.4), control de tracción, revisar la fricción mecánica de las ruedas,
    y guardar la calibración del servo en flash.
