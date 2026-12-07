/* Cuatro pantallas que se eligen con el comando "screen" (no cambian solas). Se redibujan cada
   200 ms (5 cuadros por segundo). Con la letra de 5x7
   caben 21 caracteres por línea. Todas tienen arriba la hora, la fecha y una línea divisoria.

   PANTALLA 1 (general), y = fila en píxeles:

     y = 0   21:30:05      07/12/26     <- hora a la izquierda y fecha a la derecha
     y = 10  ---------------------------  <- línea divisoria de lado a lado
     y = 13  ACCEL MG       1000 HZ
     y = 22  X  -12 Y   34 Z 1002       <- última muestra en mili-g
     y = 31  ROLL   +2  PITCH  -1       <- ángulos en grados
     y = 40  CAP 512 F 47.3 HZ Z        <- captura de 512 datos y su frecuencia
     y = 49  LED AUTO      BRI  35%     <- modo de la tira y brillo real
     y = 57  [#######                ]  <- barra con el mismo brillo

   PANTALLA 2 (bolita): una bolita que rueda hacia donde se inclina la placa.

   PANTALLA 3 (tiempo real): las últimas 128 muestras de |a| como un osciloscopio. Arriba:
   "A 980-1020MG" es el rango (mínimo-máximo) de |a| en la ventana y "F 47.3HZ" la frecuencia
   en vivo, calculada con las últimas 512 muestras.

   PANTALLA 4 (captura): |a| de las 512 muestras de acap, con la frecuencia medida. */
#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "display.h"
#include "oled.h"
#include "rtc.h"
#include "mpu6050.h"
#include "ws2812.h"

#define OLED_PAGE_COUNT     8U

static bool oled_ok = false;
static uint8_t current_screen = 1U;     /* Pantalla elegida con el comando screen. */
static uint8_t next_page = OLED_PAGE_COUNT;     /* Siguiente página a enviar; 8 = no hay pendientes. */

static void draw_rtc(void);
static void draw_accel(void);
static void draw_leds(void);
static void draw_ball(void);
static void draw_live_graph(void);
static void draw_graph(void);
static void draw_circle(int cx, int cy, int r, bool filled);
static int32_t counts_to_mg(int16_t counts);

bool display_init(void)
{
    /* Al conectar la placa, la pantalla necesita un momento para que su fuente interna (bomba de
       carga) se estabilice. Si se configura antes, no enciende hasta presionar reset. */
    HAL_Delay(100U);
    oled_ok = oled_init();
    return oled_ok;
}

void display_draw(void)
{
    /* Si la pantalla no respondió al iniciar, se intenta configurarla de nuevo (cada 500 ms). */
    if (!oled_ok) {
        oled_ok = oled_init();
        if (!oled_ok) {
            return;
        }
    }
    /* Si aún se está enviando la imagen anterior, no se dibuja. */
    if (display_page_pending()) {
        return;
    }
    oled_clear();
    draw_rtc();
    oled_hline(10);
    switch (current_screen) {
    case 2U:
        draw_ball();
        break;
    case 3U:
        draw_live_graph();
        break;
    case 4U:
        draw_graph();
        break;
    case 1U:
    default:
        draw_accel();
        draw_leds();
        break;
    }
    next_page = 0U;     /* La imagen quedó lista en memoria; ahora se envía página por página. */
}

void display_set_screen(uint8_t screen)
{
    if ((screen >= 1U) && (screen <= 4U)) {
        current_screen = screen;
    }
}

bool display_page_pending(void)
{
    return next_page < OLED_PAGE_COUNT;
}

void display_send_page(void)
{
    if (display_page_pending()) {
        oled_send_page(next_page);
        next_page++;
    }
}

/* Primera línea: hora a la izquierda y fecha a la derecha (8 caracteres x 6 px = 48 px cada una). */
static void draw_rtc(void)
{
    rtc_t t;
    bool halted = false;
    char text[12];

    if (!rtc_get_last(&t, &halted)) {
        oled_text(0, 0, "RTC ERROR", 1);
        return;
    }
    (void)snprintf(text, sizeof text, "%02u:%02u:%02u", t.h, t.m, t.s);
    oled_text(0, 0, text, 1);
    (void)snprintf(text, sizeof text, "%02u/%02u/%02u", t.d, t.mo, t.y);
    oled_text(128 - 48, 0, text, 1);
    if (halted) {
        oled_text(56, 0, "!", 1);   /* Oscilador del RTC detenido. */
    }
}

/* Acelerómetro: frecuencia real, los 3 ejes en mg, los ángulos y el estado de la captura. */
static void draw_accel(void)
{
    int16_t x, y, z;
    int32_t roll, pitch;
    char text[32];

    mpu6050_get_latest(&x, &y, &z);
    mpu6050_get_angles(&roll, &pitch);

    (void)snprintf(text, sizeof text, "ACCEL MG     %4lu HZ", (unsigned long)mpu6050_get_rate_hz());
    oled_text(0, 13, text, 1);
    (void)snprintf(text, sizeof text, "X%5ld Y%5ld Z%5ld",
                   (long)counts_to_mg(x), (long)counts_to_mg(y), (long)counts_to_mg(z));
    oled_text(0, 22, text, 1);
    (void)snprintf(text, sizeof text, "ROLL %+4ld PITCH %+4ld", (long)roll, (long)pitch);
    oled_text(0, 31, text, 1);
    if (mpu6050_capture_busy()) {
        (void)snprintf(text, sizeof text, "CAP %3u/%u CAPTURING", mpu6050_capture_count(), MPU_SAMPLES);
    } else {
        const mpu_analysis_t *an = mpu6050_get_analysis();
        if (an->valid && (an->freq_x10 > 0U)) {
            (void)snprintf(text, sizeof text, "CAP %3u F %lu.%lu HZ %c", mpu6050_capture_count(),
                           (unsigned long)(an->freq_x10 / 10U), (unsigned long)(an->freq_x10 % 10U), an->axis);
        } else {
            (void)snprintf(text, sizeof text, "CAP %3u/%u", mpu6050_capture_count(), MPU_SAMPLES);
        }
    }
    oled_text(0, 40, text, 1);
}

/* Tira LED: modo, brillo real en porcentaje y una barra con ese mismo valor. */
static void draw_leds(void)
{
    uint32_t bright = ws2812_get_bright_now();
    char text[32];

    (void)snprintf(text, sizeof text, "LED %-6s  BRI %3lu%%",
                   ws2812_mode_name(ws2812_get_mode()), (unsigned long)bright);
    oled_text(0, 49, text, 1);
    oled_bar(0, 57, 128, 7, bright);
}

/* Pantalla 2: una bolita que rueda hacia donde se inclina la placa, como una canica sobre una
   bandeja. La posición sale de la gravedad que mide el sensor: inclinar 1 g hacia un lado
   (90 grados) mueve la bolita 25 píxeles desde el centro. Se suaviza promediando con la posición
   anterior para que no tiemble con el ruido. */
static void draw_ball(void)
{
    static int32_t ball_x = 64, ball_y = 38;
    const int32_t cx = 64, cy = 38;             /* Centro de la zona de juego (debajo de la línea). */
    int16_t x, y, z;
    int32_t roll, pitch, tx, ty;
    char text[32];

    mpu6050_get_latest(&x, &y, &z);
    mpu6050_get_angles(&roll, &pitch);

    /* Posición objetivo según la gravedad medida. */
    /* El sensor quedó montado girado 90 grados respecto a la pantalla: el eje Y del sensor
       mueve la bolita en horizontal y el eje X en vertical. */
    tx = cx - ((counts_to_mg(y) * 25) / 1000);
    ty = cy - ((counts_to_mg(x) * 25) / 1000);
    /* Límites para que la bolita (radio 4) no se salga de la zona de 128 x 52 píxeles. */
    tx = (tx < 4) ? 4 : ((tx > 123) ? 123 : tx);
    ty = (ty < 16) ? 16 : ((ty > 59) ? 59 : ty);
    /* Suavizado: se avanza la mitad del camino hacia la posición objetivo en cada cuadro. */
    ball_x += (tx - ball_x) / 2;
    ball_y += (ty - ball_y) / 2;

    /* Cruz de referencia en el centro y un círculo de 10 px que marca "nivelado". */
    for (int i = -3; i <= 3; i++) {
        oled_pixel_set((int)cx + i, (int)cy);
        oled_pixel_set((int)cx, (int)cy + i);
    }
    draw_circle((int)cx, (int)cy, 10, false);
    /* La bolita: un círculo relleno de radio 4. */
    draw_circle((int)ball_x, (int)ball_y, 4, true);

    (void)snprintf(text, sizeof text, "R%+3ld", (long)roll);
    oled_text(0, 13, text, 1);
    (void)snprintf(text, sizeof text, "P%+3ld", (long)pitch);
    oled_text(104, 13, text, 1);
}

/* Pantalla 3: gráfica en tiempo real (tipo osciloscopio). Cada 200 ms se dibujan las últimas
   128 muestras de |a| (128 ms a 1 kHz), una por columna, con escala automática. Con el parlante
   a 50 Hz se ven unos 6 ciclos de la vibración. */
static void draw_live_graph(void)
{
    const int top = 21, bottom = 63;
    int32_t vals[128];
    int32_t vmin = 100000, vmax = -100000, span;
    char text[32];
    int prev_y = -1;

    const mpu_analysis_t *an = mpu6050_analyze_live();

    /* Primero se copian los 128 valores más recientes (posiciones 384 a 511 del buffer),
       para que la escala y la curva usen los mismos datos. */
    for (uint16_t col = 0U; col < 128U; col++) {
        vals[col] = mpu6050_get_live_mag_mg((uint16_t)(MPU_LIVE_SAMPLES - 128U + col));
        vmin = (vals[col] < vmin) ? vals[col] : vmin;
        vmax = (vals[col] > vmax) ? vals[col] : vmax;
    }
    span = vmax - vmin;
    if (span < 50) {
        span = 50;          /* Con la placa quieta, el ruido no llena toda la pantalla. */
    }
    /* Primera línea: rango de |a| (mínimo-máximo en mg) y frecuencia en vivo ("--" si está quieta). */
    if (an->freq_x10 > 0U) {
        (void)snprintf(text, sizeof text, "A%4ld-%4ldMG F%3lu.%luHZ", (long)vmin, (long)vmax,
                       (unsigned long)(an->freq_x10 / 10U), (unsigned long)(an->freq_x10 % 10U));
    } else {
        (void)snprintf(text, sizeof text, "A%4ld-%4ldMG F --", (long)vmin, (long)vmax);
    }
    oled_text(0, 12, text, 1);
    for (uint16_t col = 0U; col < 128U; col++) {
        int y = bottom - (int)(((vals[col] - vmin) * (bottom - top)) / span);
        int y0 = (prev_y < 0) ? y : prev_y;
        int ya = (y0 < y) ? y0 : y;
        int yb = (y0 < y) ? y : y0;

        for (int yy = ya; yy <= yb; yy++) {
            oled_pixel_set((int)col, yy);
        }
        prev_y = y;
    }
}

/* Círculo de radio r: se recorre el cuadrado que lo contiene y se encienden los puntos cuya
   distancia al centro cumple x² + y² <= r² (relleno) o está cerca de r² (solo el borde). */
static void draw_circle(int cx, int cy, int r, bool filled)
{
    for (int dy = -r; dy <= r; dy++) {
        for (int dx = -r; dx <= r; dx++) {
            int d2 = (dx * dx) + (dy * dy);
            if (filled ? (d2 <= (r * r)) : ((d2 >= ((r - 1) * (r - 1))) && (d2 <= (r * r)))) {
                oled_pixel_set(cx + dx, cy + dy);
            }
        }
    }
}

/* Pantalla 4: gráfica de |a| de la última captura (acap). Cada columna x toma la muestra 4 * x. */
static void draw_graph(void)
{
    const mpu_analysis_t *an = mpu6050_get_analysis();
    const int top = 21, bottom = 63;            /* Zona de la gráfica: filas 21 a 63. */
    int32_t vmin = 100000, vmax = -100000, span;
    char text[32];
    int prev_y = -1;

    if ((mpu6050_capture_count() == 0U) || mpu6050_capture_busy()) {
        oled_text(0, 13, "NO CAPTURE, USE ACAP", 1);
        return;
    }
    /* Escala automática: se busca el mínimo y el máximo de los puntos que se van a dibujar. */
    for (uint16_t col = 0U; col < 128U; col++) {
        int32_t v = mpu6050_get_capture_mag_mg((uint16_t)(col * 4U));
        vmin = (v < vmin) ? v : vmin;
        vmax = (v > vmax) ? v : vmax;
    }
    span = vmax - vmin;
    if (span < 20) {
        span = 20;          /* Evita que el ruido de pocos mg se vea como una señal enorme. */
    }
    if (an->freq_x10 > 0U) {
        (void)snprintf(text, sizeof text, "A%4ld-%4ldMG F%3lu.%luHZ", (long)vmin, (long)vmax,
                       (unsigned long)(an->freq_x10 / 10U), (unsigned long)(an->freq_x10 % 10U));
    } else {
        (void)snprintf(text, sizeof text, "A%4ld-%4ldMG F --", (long)vmin, (long)vmax);
    }
    oled_text(0, 12, text, 1);

    /* Cada punto se convierte a una fila: el máximo queda arriba (top) y el mínimo abajo (bottom).
       Se une cada punto con el anterior con una línea vertical para que la curva sea continua. */
    for (uint16_t col = 0U; col < 128U; col++) {
        int32_t v = mpu6050_get_capture_mag_mg((uint16_t)(col * 4U));
        int y = bottom - (int)(((v - vmin) * (bottom - top)) / span);
        int y0 = (prev_y < 0) ? y : prev_y;
        int ya = (y0 < y) ? y0 : y;
        int yb = (y0 < y) ? y : y0;

        for (int yy = ya; yy <= yb; yy++) {
            oled_pixel_set((int)col, yy);
        }
        prev_y = y;
    }
}

/* 16384 cuentas = 1 g = 1000 mg. */
static int32_t counts_to_mg(int16_t counts)
{
    return ((int32_t)counts * 1000) / MPU_LSB_PER_G;
}
