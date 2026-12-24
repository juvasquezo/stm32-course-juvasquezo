# Prueba de motores — 14 de diciembre de 2026 (Black Pill, ruedas en el aire)

Firmware: `Core/Src/main.c` + `App/motor.c`, `App/encoder.c`, `App/drive.c` (rama week-12).
Pruebas hechas desde el ST-Link escribiendo los registros CCR de TIM1 (sin monitor serial).

## Pines
| Señal | Pin Black Pill | Periférico |
|---|---|---|
| AIN1 / AIN2 (motor izquierdo) | PA8 / PA9 | TIM1 CH1 / CH2, PWM 20 kHz |
| BIN1 / BIN2 (motor derecho) | PA10 / PA11 | TIM1 CH3 / CH4 |
| STBY | PB12 | GPIO, alto = activo |
| Encoder izquierdo C1 / C2 | PA6 / PA7 | TIM3 modo encoder |
| Encoder derecho C1 / C2 | PB6 / PB7 | TIM4 modo encoder |
| LED de estado | PC13 | TIM11 |

## Mediciones
- VM del driver: 7.7 V. STBY: 3.3 V. GND común y continuidad de PA8–PA11 a AIN1/AIN2/BIN1/BIN2: OK.
- Motor izquierdo al 70 % (CCR1 = 3500 de 5000): PA8 a GND = 2.3 V (promedio del PWM).
- Orden "adelante" al 70 %:
  - izquierdo: unas **-4 150 cuentas/s** (el encoder cuenta hacia abajo)
  - derecho: unas **+3 700 cuentas/s** (cuenta hacia arriba)
  - Los signos son opuestos porque los motores están en espejo.
- Giro a mano de la rueda izquierda (unas 10 vueltas, número y sentido no confirmados): 1 400 cuentas
  → estimación **~140 cuentas por vuelta de rueda** (N20 10:1 → ~14 cuentas por vuelta del motor).
  Con eso, 4 150 cuentas/s ≈ 30 vueltas/s ≈ 1 780 RPM en la rueda al 70 %.
- Dos pruebas anteriores dieron casi 0 cuentas: falta de potencia en ese momento (batería/cables), no el código.

## Pendiente
- Confirmar hacia dónde gira cada rueda con la orden "adelante" y fijar el sentido de cada motor/encoder en el código.
- Calibrar cuentas por vuelta y mm por cuenta con el carro armado, midiendo una distancia larga con regla.
- Monitor serial: falta un puente USB-serial (Nucleo con NRST a GND, o un adaptador CH340/CP2102).
