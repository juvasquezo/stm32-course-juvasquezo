# Contexto completo del proyecto final (Taller V): carro a control remoto

> Documento de traspaso. Está escrito para que otra persona pueda continuar el trabajo
> sin conocer el historial previo. Última actualización: 24/12/2026.
> La explicación técnica detallada (periféricos, protocolos, física, preguntas de sustentación)
> está en la **guía**: `GUIA_PROYECTO.md` / `.pdf` (ver §12).

---

## 1. Resumen en 10 líneas

- Curso: **Taller V** (STM32). Proyecto final: un **carro** con dirección por servo y tracción
  trasera de 2 motores, manejado por radio desde un **control remoto** con joysticks y pantalla.
- **Carro** = Black Pill STM32F411CEU6 → carpeta `Proyecto_Final/`.
- **Control** = Nucleo-F411RE → carpeta `Control_Remoto/`.
- Radio **nRF24L01** (Enhanced ShockBurst, el carro responde dentro de los ACK).
- Carro: PWM de motores (DRV8833), encoders, **control PI** de velocidad, servo, MPU-6050
  (giroscopio), batería por ADC, **odometría**, **volver a home** (por la ruta o directo).
- Control: joysticks (ADC+DMA), OLED SH1106 con menú, **velocímetro tipo tacómetro**, puente
  serial PC ↔ carro (todo lo que se escribe en el monitor serial lo ejecuta el carro).
- Arquitectura de ambos: **interrupciones que solo levantan banderas + máquina de estados**
  (estilo de la Tarea 2/3 y del parcial; requisito del curso).
- La sustentación fue el **18/12/2026**. Todo funcionaba ese día (ver §9 para limitaciones).
- Todo el trabajo quedó subido a la rama `week-12` el 24/12/2026.
- Idioma de trabajo: **español**. Comentarios del código en español; textos de la UART en inglés.

---

## 2. Repositorio y estado de git

- Repo: `/home/juan-pablo/github/stm32-course-juvasquezo` (máquina Linux de la usuaria, Ubuntu).
- Rama: **`week-12`** (rama principal: `main`).
- Últimos commits: `f526a5e Agrega Proyecto_Final (copia de Parcial_Taller_V)`, antes el parcial y
  la tarea 3.
- Subido el 24/12 (antes estaba sin commitear): todo `Control_Remoto/`, casi todo `Proyecto_Final/Core/Src/App/*`
  nuevo o modificado, `Proyecto_Final/.vscode/tasks.json`, los HAL ADC añadidos, `pruebas/`,
  `GUIA_PROYECTO.md/.pdf`, y este archivo.
- **Regla de la usuaria**: no hacer `commit` ni `push` salvo que ella lo pida explícitamente.
- El `.vscode/settings.json` de la **raíz** del repo apunta CMake a `Taller_PWM` (otro proyecto):
  hay que abrir en VS Code la carpeta `Proyecto_Final` (o `Control_Remoto`), no la raíz.

### Estructura relevante
```
Proyecto_Final/                      ← firmware del CARRO (Black Pill)
  CMakeLists.txt, CMakePresets.json  (preset Debug → build/Debug)
  .vscode/tasks.json                 (tareas "Compilar carro" y "Grabar Black Pill" = Ctrl+Shift+B)
  .vscode/launch.json                (STM32Cube ST-Link GDB server; toma el PRIMER ST-Link)
  Core/Src/main.c                    (HAL_Init, SystemClock, app_init, while(1) app_loop)
  Core/Src/App/
    app.c/.h        máquina de estados, UART2 con DMA, tareas DRIVE y RADIO, telemetría
    system.c/.h     reloj (HSE 25 MHz → 100 MHz), Error_Handler
    tick.c/.h       TIM10 cada 10 ms → drive_flag cada 100 ms
    heartbeat.c/.h  TIM11 → LED PC13
    cmd_parser.c/.h parser de comandos de texto (tabla de comandos)
    commands.c/.h   implementación de cada comando (help, status, m, v, pi, home, center...)
    motor.c/.h      TIM1 PWM 20 kHz → DRV8833 (PA8..PA11, STBY PB12)
    encoder.c/.h    TIM3 (PA6/PA7) y TIM4 (PB6/PB7) en modo encoder x4
    drive.c/.h      lógica de manejo: comando m, v (PI), joystick, auto (home), failsafes, test, stream
    pi.c/.h         control PI por rueda con feedforward y anti-windup
    servo.c/.h      TIM2 CH1 en PA15, 50 Hz, 1 µs/cuenta, centro ajustable en vivo
    vbat.c/.h       ADC1 IN5 (PA5), divisor 20k/6,8k
    imu.c/.h        MPU-6050 por I2C1 PB8/PB9
    nrf24.c/.h      driver nRF24L01 (SPI2) — MISMO archivo en el control
    radio.c/.h      enlace del carro (PRX): cola de respuestas, ACK payload, watchdog del nRF
    odom.c/.h       odometría (encoders + giroscopio), ruta para el mapa, velocidad en cm/s
    nav.c/.h        volver a home (por la ruta grabada o directo)
    (mco.c, i2c_bus.c, rtc.c, oled.c, mpu6050.c, ws2812.c, display.c: restos del parcial, NO se compilan)
  pruebas/          main_parcial.c, main_prueba_blink.c, prueba_motores_2026-12-14.md
  GUIA_PROYECTO.md / .pdf (guía completa, ver §12)
  CONTEXTO_PROYECTO.md (este archivo)

Control_Remoto/                      ← firmware del CONTROL (Nucleo-F411RE)
  Core/Src/App/
    app.c/.h        máquina de estados, UART2 (ST-Link VCP), turnos de radio, B1, heartbeat PH1
    system.c/.h     reloj (HSI 16 MHz → 100 MHz)
    tick.c, heartbeat.c
    joystick.c/.h   ADC1 scan 4 canales + DMA2 Stream0 circular, calibración, zona muerta
    link.c/.h       enlace del control (PTX): turnos texto/manejo, telemetría, detección de pérdida
    nrf24.c/.h      idéntico al del carro
    screen.c/.h     pantallas (estado = velocímetro, mapa, info), menú
    oled.c/.h       SH1106 128x64 (offset de columna 2, girada 180°)
    i2c_bus.c/.h    I2C1 PB6/PB7 400 kHz para la OLED
```

---

## 3. Hardware

### 3.1 Carro
- Black Pill **STM32F411CEU6**, cristal 25 MHz.
- Driver **DRV8833**; 2 motores **N20 10:1 de 6 V** con encoder Hall (izq en salida A, der en B).
- Ruedas **RUE-4712, 47 mm** de diámetro. ~**140 cuentas por vuelta de rueda** (medido 14/12).
- Servo **SG90** para la dirección (Ackermann), 5 V de un buck, capacitor 100 µF.
- **MPU-6050** (I2C, 0x68).
- **nRF24L01** con capacitor de 100 µF. Necesitó el comando `ACTIVATE 0x50 0x73` para que
  FEATURE/DYNPD funcionen → probablemente nRF24L01 **sin "+"** o clon (importante: puede que
  **no soporte 250 kbps**).
- Batería **2S litio** (8,4 V llena, 7,4 V nominal). Divisor **20 kΩ / 6,8 kΩ** a PA5.
- Chasis impreso en 3D (la usuaria diseñó bujes/soportes en otra conversación, carpeta de Windows
  `C:\Users\Juan_\OneDrive\Escritorio\Study\Taller V`, no relevante para el firmware).
- Programador: **ST-Link V2 clon** (USB `0483:3748`, número de serie
  **`E1007200D0D2139393740544`**). Header SWD de 4 pines en el extremo opuesto al USB-C:
  3V3, DIO (PA13), CLK (PA14), GND. **No conectar 3V3 si la batería está encendida.**
  En el clon, SWDIO/SWCLK a veces vienen marcados al revés. Regla udev ya instalada.

### 3.2 Control
- **Nucleo-F411RE** (ST-Link V2-1 integrado, USB `0483:3752`, SN
  **`066EFF505567494867124845`**, puerto serie `/dev/ttyACM0`).
- 2 joysticks analógicos con pulsador, OLED **SH1106** 128x64 I2C (0x3C), nRF24L01, LED externo PH1.
- Se puede alimentar por USB (PC, power bank o celular con adaptador OTG).

### 3.3 Pines

**Carro (Black Pill)**

| Pin | Uso |
|---|---|
| PA8, PA9 | TIM1 CH1/CH2 → DRV8833 AIN1/AIN2 (motor izquierdo) |
| PA10, PA11 | TIM1 CH3/CH4 → BIN1/BIN2 (motor derecho) |
| PB12 | STBY del DRV8833 |
| PA6, PA7 | TIM3 CH1/CH2 encoder izquierdo |
| PB6, PB7 | TIM4 CH1/CH2 encoder derecho |
| PA15 | TIM2 CH1 servo (AF1) |
| PA5 | ADC1 IN5 batería |
| PB8, PB9 | I2C1 SCL/SDA (MPU-6050), AF4 |
| PB13, PB14, PB15 | SPI2 SCK/MISO/MOSI (nRF24) |
| PB1, PB0, PA4 | nRF24 CSN, CE, IRQ (EXTI4) |
| PA2, PA3 | USART2 TX/RX (115200) |
| PC13 | LED heartbeat |
| PA1 | INT del MPU (cableado, **no usado**) |

**Control (Nucleo)**

| Pin | Uso |
|---|---|
| PA1 | Joystick izq X → **acelerador** (ADC1 IN1) |
| PA0 | Joystick izq Y (no se usa para manejar) |
| PA7 | Joystick der X |
| PA6 | Joystick der Y → **dirección** (ADC1 IN6) |
| PB5 | SW joystick izquierdo (abre/cierra menú) |
| PB12 | SW joystick derecho (cambia pantalla / elige en el menú) |
| PB6, PB7 | I2C1 OLED |
| PB13/14/15, PB1, PB0, PA4 | nRF24 (igual que el carro) |
| PA2, PA3 | USART2 → ST-Link → USB |
| PC13 | Botón azul B1 (imprime joysticks en el monitor) |
| PH1 | LED heartbeat externo |

---

## 4. Configuración numérica clave (valores actuales en el código)

| Qué | Valor | Archivo |
|---|---|---|
| Reloj | 100 MHz ambos; APB1 50 MHz, APB2 100 MHz | system.c |
| PWM motores | TIM1, 20 kHz, ARR 4999 | motor.c |
| `MOTOR_MAX_DUTY` | **100 %** (era 70 → 85 → 100 el 18/12) | motor.h |
| `SPEED_MAX_CPS` (joystick a fondo con PI) | **5500 cuentas/s** (era 3500 → 4300 → 5500) | drive.h |
| `PI_KP_DEFAULT` / `PI_KI_DEFAULT` | 0,010 / 0,020 (%/(c/s), %/(c/s·s)) | pi.h |
| `PI_FF_CPS_AT_MAX` | `(3900 * MOTOR_MAX_DUTY) / 70` ≈ 5571 | pi.h |
| `PI_FF_MIN_PCT` | **20 %** (empuje mínimo con el signo del setpoint) | pi.h |
| `NAV_PWM` | **80 %** PWM fijo en home (sin PI) | drive.h |
| `SERVO_CENTER_US` | **1465 µs** (calibrado en el piso 18/12) | servo.h |
| `STEER_MAX_DEG` | ±25° | drive.h |
| `WHEEL_DIAMETER_MM` / `COUNTS_PER_REV` | **47** / 140 → 1,055 mm/cuenta | odom.c |
| `JOY_TIMEOUT_MS` | **500 ms** (era 300) | drive.h |
| `DRIVE_TIMEOUT_MS` (comando m) | 3000 ms | drive.h |
| `NAV_CANCEL_PCT` | **40 %** de joystick cancela home | app.c (carro) |
| nRF | canal 76 (2476 MHz), 1 Mbps, 0 dBm, CRC16, dir "CARRO", ARD 750 µs, ARC 15, DPL + ACK payload | nrf24.c |
| Telemetría | **14 bytes** cada 200 ms (ver §6) | nrf24.h (ambos) |
| UART | 115200 8N1, DMA RX ping-pong 2×32 B + IDLE, TX 2048 B | app.c |
| MPU | ±250 °/s, DLPF 10 Hz, 100 Hz, leído cada 100 ms | imu.c |
| Joystick | zona muerta 10 %, calibración de 16 muestras al encender | joystick.c |
| Velocímetro | escala 0–200 cm/s (2 m/s) | screen.c (`GAUGE_MAX_CMS`) |

---

## 5. Comandos del carro (por UART o por radio desde el monitor del control)

`help`, `status` (incluye `radio re-inits N`), `info`, `m <izq> <der>` (PWM %), `v <izq> <der>`
(cuentas/s con PI), `pi [on|off|<kp> <ki>]`, `odom [reset|path]`, `home`, `home direct`, `stop`,
`brake`, `enc [reset]`, `speed`, `stream <on|off>` (velocidad/setpoint/PWM cada 100 ms), `test`,
`inv <l|r>`, `servo <deg>`, `servous <us>`, **`center [1200..1800]`** (centro del servo en vivo,
se pierde al reiniciar), `vbat`, `nrf`, `imu`, `blink <ms>`.

Menú del control (SW izq abre): Volver a home (ruta), Home directo, Detener, Borrar mapa
(`odom reset`), ver Mapa/Estado/Info, PI on/off, Acerca de, Salir. Las opciones mandan el mismo
texto que el comando.

---

## 6. Protocolo de radio (resumen)

- Control = **PTX**, carro = **PRX** (CE siempre en 1). El control transmite cada **10 ms**,
  alternando: turno de **texto** (o "consulta" = 1 byte `0x00`) y turno de **manejo**.
- **Manejo** (control → carro, cada 20 ms, 4 B): `[0xD1, acel int8, dir int8, botones]`.
- **Telemetría** (carro → control, en ACK, cada 200 ms, **14 B**, little-endian):
  `[0xD2, mV_L, mV_H, %bat, estado, época, x_L, x_H, y_L, y_H, rumbo_L, rumbo_H, vel_L, vel_H]`
  estado: bit0 joystick activo, bit1 PI, bit2 volviendo a home; x, y en cm; rumbo en grados;
  **vel en cm/s** (int16, negativa en reversa; agregada el 18/12 para el velocímetro).
  ⚠ `LINK_TELEM_LEN` debe ser **igual en los dos** `nrf24.h`; si se cambia, hay que grabar
  carro y control.
- **Texto**: bytes ASCII; el carro los arma en una línea igual que si vinieran por UART. Las
  respuestas van a una cola (1536 B) y salen de a 32 B en los ACK.
- Failsafes: carro para motores si 500 ms sin manejo (joystick activo); `link down` a 1 s;
  control marca "carro no responde" tras 20 MAX_RT seguidos.
- **Watchdog del nRF** (agregado 18/12): cada 500 ms el carro lee CONFIG; si ≠ 0x0F (el nRF se
  reinició por caída de voltaje) lo reconfigura y suma `radio re-inits`.

---

## 7. Cronología de lo que se hizo (para revisar)

**Antes del 17/12** (otras sesiones): parcial → copia a `Proyecto_Final`; prueba de motores
(14/12, izq −4150 / der +3700 cps al 70 % → signo del encoder izq invertido); soldadura y prueba
de nRF/MPU/servo/vbat (15/12); control remoto completo con OLED, menú, joysticks (16/12); PI,
odometría y nav (16/12).

**18/12 madrugada — "va muy lento"**
- Medido por radio: batería 7,5 V en reposo, cayendo a 6,3–6,8 V al manejar (0 %).
- Cambios: `MOTOR_MAX_DUTY` 70→85→**100**, `SPEED_MAX_CPS` 3500→4300→**5500**, FF del PI
  escalado al nuevo límite, rueda 70→**47 mm**.
- `stream` en el piso: con PWM 100 % las ruedas solo llegaban a ~1000–1200 cps (sin carga ~5500);
  con 50–80 % ni arrancaban. Conclusión: **batería baja + fricción mecánica + poco torque**.
  Rueda derecha más lenta → posible roce. La usuaria **no tuvo tiempo de revisar lo mecánico**.

**18/12 mañana-tarde**
- **Home no funcionaba**: (1) al presionar el SW derecho para elegir "home", la palanca se movía
  y **cualquier** joystick ≠ 0 cancelaba el regreso → ahora durante home se ignora el joystick
  salvo que pase del **40 %** (`app.c: radio_task`). (2) Velocidades de 500–1000 cps con PI no
  arrancaban → primero se subieron y se agregó `PI_FF_MIN_PCT` 20 %; luego, a pedido de la usuaria,
  **home usa PWM fijo 80 % sin PI** (`drive_auto`). Resultado: **home funciona**, con error por
  **derrape** de las ruedas (documentado, no corregido).
- **Pérdida de conexión ocasional** → watchdog del nRF + `JOY_TIMEOUT_MS` 500 ms.
- **Dirección se desviaba a la derecha**: comando `center` en vivo; 1450 → derecha, 1430 y 1440 →
  izquierda, 1460 casi recto, **1465 recto** → fijado en `servo.h`. Pulso mayor = gira a la derecha.
- **Grabar desde VS Code**: tareas en `Proyecto_Final/.vscode/tasks.json` (elige el ST-Link por SN).
- Prueba en el piso con batería a 7,7 V: con `v 900 900` las ruedas no se movieron hasta ~80 % de
  PWM (≈2 s de rampa del PI). Confirma fricción alta.
- **Velocímetro**: telemetría de 12→**14 B** con velocidad (cm/s, `odom_speed_cms()`); pantalla de
  estado del control rediseñada: batería pequeña arriba a la izquierda, "PI" y "OK/SIN" arriba a la
  derecha, tacómetro de 180° (0–2 m/s) con aguja, número en m/s y "R" en reversa. Se **quitaron
  ACEL y DIR** de esa pantalla. Ambos grabados y verificados.
- Guía completa escrita y ampliada varias veces (ver §12). Fichas de estudio sugeridas.

**Decisiones explícitas de la usuaria (respetar)**
- No tocar más el código antes de presentar; la fusión con acelerómetro y leer el MPU más rápido
  quedaron como **trabajo futuro** (con las razones en la guía §10.3 y §15.4).
- No se pasó el radio a 250 kbps (riesgo: nRF sin "+" no lo soporta). Alcance actual **~7–8 m**.
- No se implementó la rampa 80 %→55 % contra el derrape (se ofreció, no confirmó).

---

## 8. Cómo compilar, grabar y probar

### Compilar
```bash
cmake --build /home/juan-pablo/github/stm32-course-juvasquezo/Proyecto_Final/build/Debug
```
```bash
cmake --build /home/juan-pablo/github/stm32-course-juvasquezo/Control_Remoto/build/Debug
```
Salidas: `Proyecto_Final/build/Debug/Parcial_Taller_V.elf` y
`Control_Remoto/build/Debug/Control_Remoto.elf`. Deben compilar **sin warnings**.

### Grabar (STM32CubeProgrammer CLI)
```bash
~/.local/share/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI -c port=SWD sn=E1007200D0D2139393740544 mode=UR -w /home/juan-pablo/github/stm32-course-juvasquezo/Proyecto_Final/build/Debug/Parcial_Taller_V.elf -v -rst
```
```bash
~/.local/share/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI -c port=SWD sn=066EFF505567494867124845 mode=UR -w /home/juan-pablo/github/stm32-course-juvasquezo/Control_Remoto/build/Debug/Control_Remoto.elf -v -rst
```
Éxito = `Download verified successfully`. Problemas vistos: "Serial number not found" (ST-Link
desconectado o se cayó el USB), "No STM32 target found" con `Voltage 3,23V` (cable SWDIO/SWCLK
suelto o invertido), el ST-Link V2 se desconecta solo (pin 3V3 con batería encendida, otro puerto).

En VS Code: abrir la carpeta `Proyecto_Final` → **Ctrl+Shift+B** ("Grabar Black Pill").

### Hablar con el carro desde el PC
El control (Nucleo) por USB es un puente: lo que se escribe en `/dev/ttyACM0` (115200) va al carro.
```python
import serial, time
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.2)
s.write(b'\r\n'); time.sleep(0.5); s.reset_input_buffer()
s.write(b'status\r\n'); time.sleep(2); print(s.read(3000).decode(errors='replace'))
```
Tips: mandar primero un `\r\n` para limpiar basura de la línea; si no responde nada, revisar que
otro programa no tenga el puerto abierto (monitor serial de VS Code) y que el carro esté encendido.
`stream on` + manejar + `stream off` da velocidad/setpoint/PWM cada 100 ms.
⚠ Comandos como `v`, `m`, `test`, `home` **mueven el carro**: pedir permiso y que esté en el
piso con espacio o con las ruedas en el aire.

---

## 9. Problemas conocidos y pendientes

1. **Fricción mecánica alta**: en el piso las ruedas necesitan ~80 % de PWM para arrancar (un N20
   normal arranca con 15–25 %). Rueda derecha más lenta → posible roce con chasis/buje o eje
   desalineado. Sin revisar. Es la causa principal de "va lento" junto con la batería.
2. **Batería**: lecturas: 7,51 V (reposo, 32 %), 6,3–6,4 V manejando (0 %, peligroso para el litio),
   7,70 V tras cargar (52 %), 7,65 V, y la usuaria midió 7,4 V en ambas (sus dos baterías). Caída de
   ~1,1–1,2 V bajo carga → resistencia interna alta (~0,5–0,6 Ω). Cargar a 8,4 V; no bajar de 7,0 V
   en reposo.
3. **Derrape** en home (PWM fijo 80 %): llega cerca del origen pero no exacto. Mejora propuesta:
   80 % por 0,2 s y luego ~55 %; a futuro, detección de derrape con acelerómetro.
4. **Home directo**: los signos `YAW_SIGN` (odom.c) y `STEER_SIGN` (nav.c) **nunca se verificaron**
   en el piso. Si el carro se aleja girando en espiral, cambiar `STEER_SIGN` a −1. (Dato útil: pulso
   de servo mayor = gira a la derecha.)
5. **Alcance de radio ~7–8 m** (teórico ~170 m). Probables causas: antena del carro pegada al piso
   (zona de Fresnel), ruido de motores en la alimentación, clon del nRF. 250 kbps no probado.
6. `COUNTS_PER_REV = 140` es una medida aproximada; la odometría no se calibró con regla.
7. El centro del servo ajustado con `center` se pierde al apagar (el fijo es 1465 µs en `servo.h`).
8. El MPU se lee a 10 Hz con DLPF de 10 Hz (ver guía §10.3 para por qué no más rápido).
10. El `launch.json` de depuración toma el primer ST-Link: para depurar el carro desconectar la Nucleo.

---

## 10. Mediciones de referencia

- Prueba sin carga (14/12, 70 %): izq ~4150 cps, der ~3700 cps. Detalles en
  `Proyecto_Final/pruebas/prueba_motores_2026-12-14.md`.
- En el piso, PWM 100 %, batería ~6,4 V bajo carga: ~1000–1200 cps (máx izq 3160, der 1290).
- En el piso, batería 7,7 V, `v 900 900`: arranque recién a ~80 % de PWM.
- Velocidad: 1000 cps ≈ 1,05 m/s (rueda 47 mm, 140 cps/vuelta).

---

## 11. Preferencias y forma de trabajar con la usuaria

- Responder **en español**, corto y claro; explicar los cambios en 2–3 líneas.
- Estudia **ingeniería física**: valora los detalles físicos (longitud de onda, modulación, Friis,
  Fresnel, ecuaciones) y quiere entender lo suficiente para "programar desde cero".
- **No commit/push** sin que lo pida. Pedir permiso antes de mover el carro.
- Prefiere cambios pequeños y seguros; cuando algo es riesgoso, explicar el riesgo y dejarla decidir.
- La guía se generó en Markdown y PDF (A4) con `python-markdown` + `google-chrome --headless
  --print-to-pdf`. Antes de las listas en Markdown debe haber una línea en blanco (si no, en el PDF
  salen pegadas al párrafo).

---

## 12. Documentos

- **Guía completa**: `Proyecto_Final/GUIA_PROYECTO.md` y
  `GUIA_PROYECTO.pdf` (copia también en `~/Escritorio/Pruebas_Vsc/`).
  Contenido: §1 vista general, §2 relojes, §3 pines, §4 arquitectura, §5 motores, §6 encoders,
  §7 PI, §8 servo (y calibración), §9 radio (9.0 pines del nRF, 9.1 SPI, 9.2 registros, 9.3 ESB,
  9.4 paquetes, 9.5 turnos, 9.6 física: λ = 12,1 cm, GFSK, Friis, Fresnel; 9.7 seguridad;
  9.8 nRF a fondo: modulación, PLL, cadenas TX/RX, paquete bit a bit, registros, receta;
  9.9 Enhanced ShockBurst paso a paso; 9.10 CRC con ejemplo), §10 IMU (10.3 por qué no más rápido),
  §11 batería, §12 UART (12.1 USART a fondo), §13 timers, §14 odometría, §15 home (15.4 derrape y
  fusión con acelerómetro como trabajo futuro), §16 control (joysticks, OLED, 16.3 máquina de
  estados), §17 comandos, §18 VS Code, §19 números clave, §20 39 preguntas de sustentación.
  ⚠ La guía describe la pantalla de estado como "batería, acelerador y dirección" (§16.2): está
  **desactualizada** respecto al velocímetro del 18/12 tarde.
- **Este archivo**: `Proyecto_Final/CONTEXTO_PROYECTO.md` (copia en el Escritorio, misma carpeta).

---

## 13. Si vas a continuar: primeros pasos sugeridos

1. Leer este archivo y la guía §4, §9, §15.
2. `git status` en el repo para ver que nada cambió desde el 24/12.
3. Compilar los dos proyectos (deben dar 0 warnings).
4. Con el carro encendido y el control por USB: `status` por `/dev/ttyACM0` para ver batería,
   `radio re-inits` y que todo responda.
5. Antes de cambiar el protocolo de radio, recordar que `nrf24.h` está duplicado en los dos
   proyectos y deben coincidir.
