/* SSD1306: la pantalla se divide en 8 páginas de 8 filas. Cada byte enviado pinta una columna
   de 8 píxeles verticales (bit 0 = fila de arriba). Se dibuja en un arreglo en RAM (framebuffer)
   y luego se envía completo con oled_update. */
#include <string.h>
#include "stm32f4xx_hal.h"
#include "oled.h"
#include "i2c_bus.h"

#define OLED_WIDTH 128
#define OLED_HEIGHT 64
#define OLED_PAGES    8
#define COL_OFF       2U        /* La pantalla resultó ser SH1106: tiene 132 columnas internas y las
                                   128 visibles empiezan en la columna 2. Con 0 la imagen sale corrida. */

static uint8_t oled_addr = 0x3CU << 1;
static uint8_t fb[OLED_WIDTH * OLED_PAGES];     /* 128 columnas x 8 páginas = 1024 bytes. */

/* Fuente 5x7 desde ' ' (0x20) hasta 'Z' (0x5A). Cada letra son 5 columnas. Las minúsculas
   se muestran como mayúsculas para que la tabla sea más corta. */
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, /* ' ' ! */
    {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14}, /* "   # */
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, /* $   % */
    {0x36,0x49,0x56,0x20,0x50}, {0x00,0x05,0x03,0x00,0x00}, /* &   ' */
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, /* (   ) */
    {0x2A,0x1C,0x7F,0x1C,0x2A}, {0x08,0x08,0x3E,0x08,0x08}, /* *   + */
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, /* ,   - */
    {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02}, /* .   / */
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, /* 0   1 */
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, /* 2   3 */
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, /* 4   5 */
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, /* 6   7 */
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, /* 8   9 */
    {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00}, /* :   ; */
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, /* <   = */
    {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06}, /* >   ? */
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, /* @   A */
    {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, /* B   C */
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, /* D   E */
    {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A}, /* F   G */
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, /* H   I */
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, /* J   K */
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, /* L   M */
    {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, /* N   O */
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, /* P   Q */
    {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31}, /* R   S */
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, /* T   U */
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, /* V   W */
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, /* X   Y */
    {0x61,0x51,0x49,0x45,0x43}                              /* Z     */
};

static void oled_cmd(uint8_t c);
static void oled_pixel(int x, int y);
static const uint8_t *glyph(char c);

bool oled_init(void)
{
    /* Comandos de arranque: apagar, reloj interno, 64 filas, bomba de carga encendida,
       orientación de filas y columnas, contraste y finalmente encender la pantalla (0xAF).
       En el control la pantalla va montada al revés, así que la imagen se gira 180 grados:
       0xA0 (columnas sin invertir) y 0xC0 (filas de arriba hacia abajo), en vez de 0xA1 y 0xC8
       que se usaban en el parcial. */
    static const uint8_t seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0xA0, 0xC0, 0xDA, 0x12, 0x81, 0xCF,
        0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };

    if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3CU << 1, 3U, 50U) == HAL_OK) {
        oled_addr = 0x3CU << 1;
    } else if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3DU << 1, 3U, 50U) == HAL_OK) {
        oled_addr = 0x3DU << 1;
    } else {
        return false;
    }
    for (uint32_t i = 0U; i < sizeof seq; i++) {
        oled_cmd(seq[i]);
    }
    oled_clear();
    oled_update();
    return true;
}

void oled_clear(void)
{
    memset(fb, 0, sizeof fb);
}

void oled_text(int x, int y, const char *s, int scale)
{
    while (*s != '\0') {
        const uint8_t *g = glyph(*s);
        s++;
        /* Cada bit encendido de la letra se dibuja como un cuadro de scale x scale píxeles. */
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if ((g[col] & (1U << row)) != 0U) {
                    for (int dx = 0; dx < scale; dx++) {
                        for (int dy = 0; dy < scale; dy++) {
                            oled_pixel(x + (col * scale) + dx, y + (row * scale) + dy);
                        }
                    }
                }
            }
        }
        x += 6 * scale;     /* 5 columnas de letra + 1 de espacio. */
    }
}

void oled_bar(int x, int y, int width, int height, uint32_t percent)
{
    int filled;

    if (percent > 100U) {
        percent = 100U;
    }
    filled = (width * (int)percent) / 100;
    for (int i = 0; i < width; i++) {
        for (int j = 0; j < height; j++) {
            /* El borde siempre se dibuja; el interior solo hasta el porcentaje pedido. */
            if ((i < filled) || (j == 0) || (j == (height - 1)) || (i == 0) || (i == (width - 1))) {
                oled_pixel(x + i, y + j);
            }
        }
    }
}

void oled_pixel_set(int x, int y)
{
    oled_pixel(x, y);
}

void oled_hline(int y)
{
    for (int x = 0; x < OLED_WIDTH; x++) {
        oled_pixel(x, y);
    }
}

void oled_update(void)
{
    for (uint8_t p = 0U; p < OLED_PAGES; p++) {
        oled_send_page(p);
    }
}

void oled_send_page(uint8_t page)
{
    if (page >= OLED_PAGES) {
        return;
    }
    /* Se selecciona la página y la columna inicial, y luego se envían sus 128 bytes.
       El byte de control 0x40 indica que lo que sigue son datos de imagen. */
    oled_cmd((uint8_t)(0xB0U + page));
    oled_cmd(COL_OFF & 0x0FU);
    oled_cmd(0x10U | (COL_OFF >> 4));
    (void)HAL_I2C_Mem_Write(&hi2c1, oled_addr, 0x40U, I2C_MEMADD_SIZE_8BIT,
                            &fb[page * OLED_WIDTH], OLED_WIDTH, 100U);
}

/* El byte de control 0x00 indica que el siguiente byte es un comando. */
static void oled_cmd(uint8_t c)
{
    uint8_t b[2] = {0x00U, c};
    (void)HAL_I2C_Master_Transmit(&hi2c1, oled_addr, b, 2U, 50U);
}

static void oled_pixel(int x, int y)
{
    if ((x < 0) || (x >= OLED_WIDTH) || (y < 0) || (y >= OLED_HEIGHT)) {
        return;
    }
    /* y / 8 elige la página y y % 8 el bit dentro del byte de esa columna. */
    fb[((y / 8) * OLED_WIDTH) + x] |= (uint8_t)(1U << (y % 8));
}

static const uint8_t *glyph(char c)
{
    if ((c >= 'a') && (c <= 'z')) {
        c = (char)(c - 'a' + 'A');
    }
    if ((c < ' ') || (c > 'Z')) {
        c = '?';
    }
    return font5x7[c - ' '];
}
