/* Pantallas de la OLED del control y menú.

   Pantallas (el SW del joystick DERECHO pasa a la siguiente):
     1. ESTADO: enlace, batería del carro (V y %), acelerador y dirección.
     2. MAPA:   la ruta que ha recorrido el carro según su odometría.
     3. INFO:   posición, rumbo y modo del carro.
   MENÚ: el SW del joystick IZQUIERDO lo abre (y lo cierra). Dentro del menú el joystick
   izquierdo sube y baja el cursor y el SW DERECHO elige la opción. Mientras el menú está
   abierto el control manda acelerador y dirección en 0, así el carro no se mueve.
   Las opciones que actúan sobre el carro mandan el mismo comando de texto que se escribiría en
   el monitor serial (home, home direct, stop, odom reset, pi on/off): el carro no distingue de
   dónde vino.

   La imagen se dibuja completa en RAM (oled.c). En las pantallas normales se envía de a una
   página de 8 filas cada 50 ms, para no detener la máquina de estados (un cuadro completo tarda
   9 x 50 ms = 450 ms). Cuando se cambia de pantalla o se mueve el cursor se envían las 8 páginas
   de una vez (~26 ms), para que se sienta inmediato.

   Los puntos del mapa llegan del carro en la telemetría (x, y en cm); aquí se guarda uno nuevo
   cada vez que el carro se movió 3 cm o más. Si el carro reinicia su odometría cambia la
   "época" y el mapa se borra. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "screen.h"
#include "oled.h"
#include "i2c_bus.h"
#include "link.h"
#include "joystick.h"
#include "nrf24.h"

#define OLED_PAGES   8U
#define MAP_MAX      200U       /* Puntos guardados para dibujar. */
#define MAP_STEP_CM  3          /* Distancia mínima entre puntos guardados. */
#define MAP_TOP      10         /* Filas 0..9 para el título del mapa. */
#define MAP_W        128
#define MAP_H        (64 - MAP_TOP)
#define GAUGE_CX     64         /* Centro del velocímetro (abajo al centro de la pantalla). */
#define GAUGE_CY     62
#define GAUGE_R      50.0f      /* Radio del arco en píxeles. */
#define NEEDLE_R0    30.0f      /* La aguja empieza fuera del número... */
#define NEEDLE_R1    44.0f      /* ...y termina antes del arco. */
#define GAUGE_MAX_CMS 200       /* Velocidad a fondo de escala: 2 m/s. */
#define DEG_TO_RAD_F (3.14159265f / 180.0f)
#define MENU_ROWS    6          /* Opciones visibles a la vez (8 píxeles cada una). */
#define STICK_ON     50         /* Joystick a más de 50 % = mover el cursor... */
#define STICK_OFF    30         /* ...y debe volver a menos de 30 % antes de contar otra vez. */
#define REPEAT_MS    350U       /* Si se mantiene, el cursor sigue avanzando cada 350 ms. */

typedef enum {
    SCR_STATUS,
    SCR_MAP,
    SCR_INFO,
    SCR_ABOUT,
    SCR_MENU
} screen_t;

typedef enum {
    OPT_HOME_ROUTE,
    OPT_HOME_DIRECT,
    OPT_STOP,
    OPT_CLEAR_MAP,
    OPT_SHOW_MAP,
    OPT_SHOW_STATUS,
    OPT_SHOW_INFO,
    OPT_PI,
    OPT_ABOUT,
    OPT_EXIT,
    OPT_COUNT
} option_t;

static const char *const option_text[OPT_COUNT] = {
    "VOLVER POR RUTA", "VOLVER DIRECTO", "DETENER", "BORRAR MAPA", "VER MAPA", "VER ESTADO",
    "INFO CARRO", "PI ON/OFF", "ACERCA DE", "SALIR"
};

typedef struct {
    int16_t x;
    int16_t y;
} point_t;

static bool     present = false;
static uint8_t  next_page = OLED_PAGES;     /* OLED_PAGES = no hay páginas pendientes. */
static screen_t screen = SCR_STATUS;
static screen_t screen_before_menu = SCR_STATUS;
static uint8_t  cursor = 0U;
static uint8_t  first_row = 0U;             /* Primera opción visible (desplazamiento del menú). */
static bool     left_was_down = false;
static bool     right_was_down = false;
static bool     stick_armed = true;
static uint32_t stick_ms = 0U;
static point_t  map[MAP_MAX];
static uint16_t map_len = 0U;
static uint8_t  map_epoch = 0U;
static uint32_t last_telem = 0U;

static void draw(void);
static void draw_status(void);
static void draw_map(void);
static void draw_info(void);
static void draw_about(void);
static void draw_menu(void);
static void menu_select(void);
static void menu_move(void);
static void show_now(screen_t s);
static void send_command(const char *text);
static void map_add(int16_t x, int16_t y, uint8_t epoch);
static void draw_line(int x0, int y0, int x1, int y1);

bool screen_init(void)
{
    i2c_bus_init();
    present = oled_init();
    return present;
}

bool screen_menu_open(void)
{
    return present && (screen == SCR_MENU);
}

void screen_task(void)
{
    uint8_t buttons = joystick_buttons();
    bool left_down = (buttons & LINK_BTN_LEFT) != 0U;
    bool right_down = (buttons & LINK_BTN_RIGHT) != 0U;
    bool left_click = left_down && !left_was_down;      /* Flanco: recién presionado. */
    bool right_click = right_down && !right_was_down;
    int16_t x, y, h;
    uint8_t epoch;
    uint32_t n = link_car_pose(&x, &y, &h, &epoch);

    left_was_down = left_down;
    right_was_down = right_down;

    /* La ruta se guarda aunque no haya pantalla o se esté viendo otra. */
    if (n != last_telem) {
        last_telem = n;
        map_add(x, y, epoch);
    }
    if (!present) {
        return;
    }

    if (screen == SCR_MENU) {
        if (left_click) {
            show_now(screen_before_menu);       /* Cerrar el menú sin elegir nada. */
            return;
        }
        if (right_click) {
            menu_select();
            return;
        }
        menu_move();
    } else if (left_click) {
        screen_before_menu = screen;
        cursor = 0U;
        first_row = 0U;
        stick_armed = false;                    /* Esperar a que el joystick vuelva al centro. */
        show_now(SCR_MENU);
        return;
    } else if (right_click) {
        /* Fuera del menú, el SW derecho pasa a la siguiente pantalla: estado -> mapa -> info. */
        show_now((screen == SCR_STATUS) ? SCR_MAP : ((screen == SCR_MAP) ? SCR_INFO : SCR_STATUS));
        return;
    }

    /* Refresco normal: dibujar un cuadro y luego enviarlo de a una página por evento. */
    if (next_page >= OLED_PAGES) {
        draw();
        next_page = 0U;
    } else {
        oled_send_page(next_page);
        next_page++;
    }
}

/* Cambia de pantalla y la envía completa de una vez. */
static void show_now(screen_t s)
{
    screen = s;
    draw();
    oled_update();
    next_page = OLED_PAGES;
}

static void draw(void)
{
    oled_clear();
    switch (screen) {
    case SCR_MAP:   draw_map();    break;
    case SCR_INFO:  draw_info();   break;
    case SCR_ABOUT: draw_about();  break;
    case SCR_MENU:  draw_menu();   break;
    case SCR_STATUS:
    default:        draw_status(); break;
    }
}

/* Joystick izquierdo arriba/abajo mueve el cursor (con repetición si se mantiene). */
static void menu_move(void)
{
    int8_t t = joystick_throttle();
    uint32_t now = HAL_GetTick();
    int step = 0;

    if ((t > -STICK_OFF) && (t < STICK_OFF)) {
        stick_armed = true;
        return;
    }
    if ((t >= STICK_ON) || (t <= -STICK_ON)) {
        if (stick_armed || ((now - stick_ms) >= REPEAT_MS)) {
            step = (t > 0) ? -1 : 1;            /* Joystick adelante = opción de arriba. */
            stick_armed = false;
            stick_ms = now;
        }
    }
    if (step == 0) {
        return;
    }
    if ((step < 0) && (cursor > 0U)) {
        cursor--;
    } else if ((step > 0) && (cursor < (OPT_COUNT - 1U))) {
        cursor++;
    } else {
        return;
    }
    /* Desplaza la ventana visible para que el cursor siempre se vea. */
    if (cursor < first_row) {
        first_row = cursor;
    } else if (cursor >= (first_row + MENU_ROWS)) {
        first_row = (uint8_t)(cursor - MENU_ROWS + 1U);
    }
    show_now(SCR_MENU);
}

static void menu_select(void)
{
    switch ((option_t)cursor) {
    case OPT_HOME_ROUTE:
        send_command("home\r");            /* Desanda el recorrido exacto, en reversa. */
        show_now(SCR_MAP);
        break;
    case OPT_HOME_DIRECT:
        send_command("home direct\r");     /* Va en línea recta hacia (0, 0). */
        show_now(SCR_MAP);
        break;
    case OPT_STOP:
        send_command("stop\r");
        show_now(SCR_STATUS);
        break;
    case OPT_CLEAR_MAP:
        send_command("odom reset\r");
        show_now(SCR_MAP);
        break;
    case OPT_SHOW_MAP:
        show_now(SCR_MAP);
        break;
    case OPT_SHOW_STATUS:
        show_now(SCR_STATUS);
        break;
    case OPT_SHOW_INFO:
        show_now(SCR_INFO);
        break;
    case OPT_PI:
        send_command(link_car_pi() ? "pi off\r" : "pi on\r");
        show_now(SCR_STATUS);
        break;
    case OPT_ABOUT:
        show_now(SCR_ABOUT);
        break;
    case OPT_EXIT:
    default:
        show_now(screen_before_menu);
        break;
    }
}

/* El comando va a la misma cola que lo escrito en el monitor serial. */
static void send_command(const char *text)
{
    link_queue((const uint8_t *)text, (uint16_t)strlen(text));
}

static void draw_menu(void)
{
    oled_text(0, 0, "MENU", 1);
    oled_text(40, 0, link_connected() ? "" : "SIN ENLACE", 1);
    for (uint8_t i = 0U; (i < MENU_ROWS) && ((first_row + i) < OPT_COUNT); i++) {
        uint8_t opt = (uint8_t)(first_row + i);
        int y = 10 + (int)(i * 9U);

        oled_text(0, y, (opt == cursor) ? ">" : " ", 1);
        oled_text(8, y, option_text[opt], 1);
    }
}

static void draw_info(void)
{
    char text[24];
    int16_t x, y, h;
    uint8_t epoch;
    uint16_t mv;
    uint8_t pct;

    (void)link_car_pose(&x, &y, &h, &epoch);
    oled_text(0, 0, "INFO CARRO", 1);
    (void)snprintf(text, sizeof text, "X %d CM", (int)x);
    oled_text(0, 11, text, 1);
    (void)snprintf(text, sizeof text, "Y %d CM", (int)y);
    oled_text(0, 21, text, 1);
    (void)snprintf(text, sizeof text, "RUMBO %d GRADOS", (int)h);
    oled_text(0, 31, text, 1);
    if (link_car_mv(&mv, &pct)) {
        (void)snprintf(text, sizeof text, "BAT %u.%02uV %u%%", (unsigned)(mv / 1000U),
                       (unsigned)((mv % 1000U) / 10U), (unsigned)pct);
    } else {
        (void)snprintf(text, sizeof text, "BAT -");
    }
    oled_text(0, 41, text, 1);
    oled_text(0, 52, !link_connected() ? "SIN ENLACE" :
              (link_car_home() ? "VOLVIENDO A HOME" :
              (link_car_joystick() ? "MANEJO JOYSTICK" : "QUIETO")), 1);
}

static void draw_about(void)
{
    oled_text(0, 0, "PROYECTO FINAL", 1);
    oled_text(0, 10, "TALLER V", 1);
    oled_hline(20);
    oled_text(0, 25, "CARRO RC STM32F411", 1);
    oled_text(0, 35, "MANDO NUCLEO + NRF24", 1);
    oled_text(0, 45, "UNAL", 1);
    oled_text(0, 56, "SW IZQ: MENU", 1);
}

/* Pantalla principal: batería pequeña arriba a la izquierda, enlace y PI arriba a la derecha, y un
   velocímetro tipo tacómetro: arco de 180 grados (0 a la izquierda, GAUGE_MAX_CMS a la derecha),
   marcas cada 10 %, aguja y la velocidad en números (m/s) abajo al centro. */
static void draw_status(void)
{
    char text[24];
    uint16_t mv;
    uint8_t pct;
    int16_t v = 0;
    int32_t a;
    bool valid;
    float ang;

    if (link_car_mv(&mv, &pct)) {
        (void)snprintf(text, sizeof text, "%u.%02uV %u%%", (unsigned)(mv / 1000U),
                       (unsigned)((mv % 1000U) / 10U), (unsigned)pct);
    } else {
        (void)snprintf(text, sizeof text, "-.--V");
    }
    oled_text(0, 0, text, 1);
    if (link_car_pi()) {
        oled_text(86, 0, "PI", 1);
    }
    oled_text(link_connected() ? 116 : 110, 0, link_connected() ? "OK" : "SIN", 1);

    /* Arco y marcas: ángulo 180 grados = 0 m/s (izquierda), 0 grados = máximo (derecha). */
    for (int i = 0; i <= 180; i += 3) {
        float r = (float)i * DEG_TO_RAD_F;
        oled_pixel_set(GAUGE_CX + (int)lroundf(GAUGE_R * cosf(r)),
                       GAUGE_CY - (int)lroundf(GAUGE_R * sinf(r)));
    }
    for (int k = 0; k <= 10; k++) {
        float r = (180.0f - (18.0f * (float)k)) * DEG_TO_RAD_F;
        int len = ((k % 5) == 0) ? 6 : 3;       /* Marcas largas en 0, 50 % y 100 %. */
        draw_line(GAUGE_CX + (int)lroundf((GAUGE_R - len) * cosf(r)),
                  GAUGE_CY - (int)lroundf((GAUGE_R - len) * sinf(r)),
                  GAUGE_CX + (int)lroundf(GAUGE_R * cosf(r)),
                  GAUGE_CY - (int)lroundf(GAUGE_R * sinf(r)));
    }
    oled_text(0, 57, "0", 1);
    oled_text(122, 57, "2", 1);

    valid = link_car_speed(&v);
    a = (v < 0) ? -(int32_t)v : (int32_t)v;
    if (a > GAUGE_MAX_CMS) {
        a = GAUGE_MAX_CMS;
    }
    /* Aguja de dos píxeles de grosor, desde fuera del número hasta cerca del arco. */
    ang = (180.0f - ((180.0f * (float)a) / (float)GAUGE_MAX_CMS)) * DEG_TO_RAD_F;
    for (int d = 0; d <= 1; d++) {
        draw_line(GAUGE_CX + d + (int)lroundf(NEEDLE_R0 * cosf(ang)),
                  GAUGE_CY - (int)lroundf(NEEDLE_R0 * sinf(ang)),
                  GAUGE_CX + d + (int)lroundf(NEEDLE_R1 * cosf(ang)),
                  GAUGE_CY - (int)lroundf(NEEDLE_R1 * sinf(ang)));
    }

    if (valid) {
        a = (v < 0) ? -(int32_t)v : (int32_t)v;
        (void)snprintf(text, sizeof text, "%ld.%02ld", (long)(a / 100), (long)(a % 100));
    } else {
        (void)snprintf(text, sizeof text, "-.--");
    }
    oled_text(GAUGE_CX - 24, 47, text, 2);      /* 4 caracteres x 12 px = 48 px de ancho. */
    oled_text(GAUGE_CX - 9, 39, "M/S", 1);
    if (valid && (v < 0)) {
        oled_text(GAUGE_CX - 36, 50, "R", 1);   /* Reversa. */
    }
}

/* Escala: se busca el rectángulo que contiene toda la ruta y se agranda lo más posible sin
   deformarlo (misma escala en x y en y). x del carro = derecha en la pantalla, y = arriba. */
static void draw_map(void)
{
    char text[24];
    int16_t x, y, h;
    uint8_t epoch;
    int32_t minx, maxx, miny, maxy, w, ht;
    float s, ox, oy;
    int px, py, qx, qy;

    (void)link_car_pose(&x, &y, &h, &epoch);
    minx = maxx = x;
    miny = maxy = y;
    for (uint16_t i = 0U; i < map_len; i++) {
        if (map[i].x < minx) { minx = map[i].x; }
        if (map[i].x > maxx) { maxx = map[i].x; }
        if (map[i].y < miny) { miny = map[i].y; }
        if (map[i].y > maxy) { maxy = map[i].y; }
    }
    w = maxx - minx;
    ht = maxy - miny;
    if (w < 20) { w = 20; }     /* Mínimo 20 cm, para que al arrancar no se vea gigante. */
    if (ht < 20) { ht = 20; }
    s = (float)(MAP_W - 4) / (float)w;
    if (((float)(MAP_H - 4) / (float)ht) < s) {
        s = (float)(MAP_H - 4) / (float)ht;
    }
    /* Centro del rectángulo en el centro del área del mapa. */
    ox = (float)(MAP_W / 2) - (((float)(minx + maxx) / 2.0f) * s);
    oy = (float)(MAP_TOP + (MAP_H / 2)) + (((float)(miny + maxy) / 2.0f) * s);

    (void)snprintf(text, sizeof text, "MAPA %ld CM", (long)(maxx - minx));
    oled_text(0, 0, text, 1);
    if (!link_connected()) {
        oled_text(92, 0, "--", 1);
    } else if (link_car_home()) {
        oled_text(92, 0, "HOME", 1);
    }

    /* Ruta: líneas entre puntos consecutivos, y del último a la posición actual. */
    for (uint16_t i = 0U; i < map_len; i++) {
        px = (int)(ox + ((float)map[i].x * s));
        py = (int)(oy - ((float)map[i].y * s));
        if (i + 1U < map_len) {
            qx = (int)(ox + ((float)map[i + 1U].x * s));
            qy = (int)(oy - ((float)map[i + 1U].y * s));
        } else {
            qx = (int)(ox + ((float)x * s));
            qy = (int)(oy - ((float)y * s));
        }
        draw_line(px, py, qx, qy);
    }

    /* Carro: cuadro de 3x3 y una raya de 6 píxeles hacia donde apunta. */
    px = (int)(ox + ((float)x * s));
    py = (int)(oy - ((float)y * s));
    for (int dx = -1; dx <= 1; dx++) {
        for (int dy = -1; dy <= 1; dy++) {
            oled_pixel_set(px + dx, py + dy);
        }
    }
    qx = px + (int)(6.0f * cosf((float)h * 3.14159265f / 180.0f));
    qy = py - (int)(6.0f * sinf((float)h * 3.14159265f / 180.0f));
    draw_line(px, py, qx, qy);
}

/* Guarda un punto de la ruta. Si la lista se llena se descarta uno de cada dos (la ruta
   completa se conserva con menos detalle). */
static void map_add(int16_t x, int16_t y, uint8_t epoch)
{
    if ((epoch != map_epoch) || (map_len == 0U)) {
        map_epoch = epoch;
        map_len = 0U;
    } else {
        int32_t dx = (int32_t)x - map[map_len - 1U].x;
        int32_t dy = (int32_t)y - map[map_len - 1U].y;

        if (((dx * dx) + (dy * dy)) < (MAP_STEP_CM * MAP_STEP_CM)) {
            return;
        }
    }
    if (map_len >= MAP_MAX) {
        for (uint16_t i = 0U; i < (MAP_MAX / 2U); i++) {
            map[i] = map[2U * i];
        }
        map_len = MAP_MAX / 2U;
    }
    map[map_len].x = x;
    map[map_len].y = y;
    map_len++;
}

/* Algoritmo de Bresenham: avanza píxel a píxel en el eje más largo y acumula el error del otro. */
static void draw_line(int x0, int y0, int x1, int y1)
{
    int dx = abs(x1 - x0);
    int dy = -abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    int e2;

    for (;;) {
        if (y0 >= MAP_TOP) {
            oled_pixel_set(x0, y0);
        }
        if ((x0 == x1) && (y0 == y1)) {
            break;
        }
        e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}
