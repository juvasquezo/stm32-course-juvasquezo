/* Protocolo WS2812: cada bit dura 1.25 us (800 kHz) y se distingue por el tiempo en alto:
   bit 0 = 0.4 us en alto, bit 1 = 0.8 us en alto (tolerancia de unos ±150 ns). Cada LED recibe
   24 bits en orden G, R, B (bit más significativo primero) y una pausa en bajo de más de 50 us
   hace que muestren el color.

   Aquí se genera con SPI5, usando solo la línea MOSI (PB8, AF6). El SPI trabaja a
   100 MHz / 32 = 3.125 MHz, así que cada bit de SPI dura 0.32 us. Cada bit de la tira se
   "dibuja" con 4 bits de SPI:
       bit 0 -> 1000 : 0.32 us en alto y 0.96 us en bajo
       bit 1 -> 1100 : 0.64 us en alto y 0.64 us en bajo
   En total son 4 x 0.32 = 1.28 us por bit, dentro de la tolerancia del WS2812.
   El DMA copia el arreglo al registro de datos del SPI sin usar al procesador. */
#include "stm32f4xx_hal.h"
#include "ws2812.h"
#include "mpu6050.h"
#include "system.h"

#define WS_NIBBLE_0      0x8U       /* 1000: bit 0 de la tira */
#define WS_NIBBLE_1      0xCU       /* 1100: bit 1 de la tira */
#define WS_START_BYTES   1U         /* Un byte en cero al inicio asegura que MOSI empiece en bajo. */
#define WS_LED_BYTES     12U        /* 24 bits x 4 bits de SPI = 96 bits = 12 bytes por LED. */
#define WS_RESET_BYTES   20U        /* 20 bytes x 8 bits x 0.32 us = 51 us en bajo (reset). */
#define WS_BUF_LEN       (WS_START_BYTES + (WS2812_NUM_LEDS * WS_LED_BYTES) + WS_RESET_BYTES)
#define WS_MIN_LEVEL     3U         /* En reposo queda un brillo pequeño para ver la dirección. */
#define WS_DECAY         2U         /* El brillo baja 2 % en cada actualización (20 ms): de 100 % a 0 % en 1 s. */

static SPI_HandleTypeDef hspi_ws;
static DMA_HandleTypeDef hdma_ws;
static uint8_t ws_buf[WS_BUF_LEN];          /* Bytes que el DMA envía por MOSI. */
static volatile bool ws_busy = false;       /* Evita cambiar el buffer mientras el DMA lo está leyendo. */

static led_mode_t ws_mode = LED_MODE_AUTO;
static uint8_t  manual_r = 0U, manual_g = 0U, manual_b = 255U;
static uint8_t  shown_r = 0U, shown_g = 0U, shown_b = 0U;
static uint32_t bright_pct = 50U;
static uint32_t auto_level = 0U;

static void     ws_show(uint8_t r, uint8_t g, uint8_t b);
static void     ws_auto_color(uint8_t *r, uint8_t *g, uint8_t *b);
static uint32_t isqrt(uint32_t n);
static uint32_t abs_i32(int32_t v);

void ws2812_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI5_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* PB8 se conecta a SPI5_MOSI con la función alternativa 6. SCK y MISO no se usan. */
    gpio.Pin       = GPIO_PIN_8;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF6_SPI5;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* DMA2 Stream4 canal 2 atiende la petición SPI5_TX. Va de memoria al registro de datos
       del SPI, byte por byte, avanzando en el arreglo y dejando fija la dirección del registro. */
    hdma_ws.Instance                 = DMA2_Stream4;
    hdma_ws.Init.Channel             = DMA_CHANNEL_2;
    hdma_ws.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_ws.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_ws.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_ws.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_ws.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_ws.Init.Mode                = DMA_NORMAL;
    hdma_ws.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_ws.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_ws) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&hspi_ws, hdmatx, hdma_ws);

    /* SPI5 está en APB2 (100 MHz). Maestro, 8 bits, MSB primero; el prescaler /32 da 3.125 MHz.
       NSS por software porque no hay un esclavo que seleccionar. */
    hspi_ws.Instance               = SPI5;
    hspi_ws.Init.Mode              = SPI_MODE_MASTER;
    hspi_ws.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi_ws.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi_ws.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi_ws.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi_ws.Init.NSS               = SPI_NSS_SOFT;
    hspi_ws.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi_ws.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi_ws.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi_ws.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi_ws.Init.CRCPolynomial     = 10U;
    if (HAL_SPI_Init(&hspi_ws) != HAL_OK) {
        Error_Handler();
    }

    /* Al terminar el DMA, su interrupción avisa que el buffer quedó libre. */
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);

    ws_show(0U, 0U, 0U);    /* Arranca con la tira apagada. */
}

bool ws2812_is_busy(void)
{
    return ws_busy;
}

void ws2812_set_mode(led_mode_t mode)
{
    ws_mode = mode;
}

led_mode_t ws2812_get_mode(void)
{
    return ws_mode;
}

const char *ws2812_mode_name(led_mode_t mode)
{
    switch (mode) {
    case LED_MODE_AUTO:
        return "auto";
    case LED_MODE_MANUAL:
        return "manual";
    case LED_MODE_OFF:
    default:
        return "off";
    }
}

void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    manual_r = r;
    manual_g = g;
    manual_b = b;
}

bool ws2812_set_bright(uint32_t percent)
{
    if (percent > 100U) {
        return false;
    }
    bright_pct = percent;
    return true;
}

uint32_t ws2812_get_bright(void)
{
    return bright_pct;
}

void ws2812_get_shown(uint8_t *r, uint8_t *g, uint8_t *b)
{
    *r = shown_r;
    *g = shown_g;
    *b = shown_b;
}

void ws2812_get_manual(uint8_t *r, uint8_t *g, uint8_t *b)
{
    *r = manual_r;
    *g = manual_g;
    *b = manual_b;
}

uint32_t ws2812_get_bright_now(void)
{
    switch (ws_mode) {
    case LED_MODE_AUTO:
        /* Nivel del efecto (por la aceleración) escalado con el brillo máximo. */
        return (((auto_level < WS_MIN_LEVEL) ? WS_MIN_LEVEL : auto_level) * bright_pct) / 100U;
    case LED_MODE_MANUAL:
        return bright_pct;
    case LED_MODE_OFF:
    default:
        return 0U;
    }
}

uint32_t ws2812_get_level(void)
{
    return auto_level;
}

void ws2812_update(void)
{
    uint8_t r = 0U, g = 0U, b = 0U;

    /* Si el DMA todavía está enviando la trama anterior, se espera al siguiente evento. */
    if (ws_busy) {
        return;
    }

    switch (ws_mode) {
    case LED_MODE_AUTO:
        ws_auto_color(&r, &g, &b);
        break;
    case LED_MODE_MANUAL:
        /* El color elegido se escala con el brillo máximo. */
        r = (uint8_t)((manual_r * bright_pct) / 100U);
        g = (uint8_t)((manual_g * bright_pct) / 100U);
        b = (uint8_t)((manual_b * bright_pct) / 100U);
        break;
    case LED_MODE_OFF:
    default:
        break;
    }
    ws_show(r, g, b);
}

/* ISR (callback del DMA): terminó la trama y la línea quedó en bajo por los ceros finales.
   Solo se libera el buffer para la siguiente actualización. */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI5) {
        ws_busy = false;
    }
}

void DMA2_Stream4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_ws);
}

/* Efecto automático:
   - Color: cada eje aporta un color en proporción a su aceleración (X rojo, Y verde, Z azul).
     Al inclinar la tira cambia la dirección de la gravedad y por lo tanto el color.
   - Brillo: depende de cuánto se aleja la magnitud de 1 g (la gravedad en reposo).
     Una sacudida de 0.5 g o más da el brillo máximo, y luego baja poco a poco. */
static void ws_auto_color(uint8_t *r, uint8_t *g, uint8_t *b)
{
    int16_t x, y, z;
    uint32_t ax, ay, az, sum, mag, dyn, level;

    mpu6050_get_latest(&x, &y, &z);
    ax = abs_i32(x);
    ay = abs_i32(y);
    az = abs_i32(z);
    sum = ax + ay + az;
    if (sum == 0U) {
        sum = 1U;       /* Evita dividir por cero si el sensor no responde. */
    }

    /* Magnitud del vector: raíz de x² + y² + z². */
    mag = isqrt((ax * ax) + (ay * ay) + (az * az));
    dyn = abs_i32((int32_t)mag - MPU_LSB_PER_G);
    level = (dyn * 100U) / (MPU_LSB_PER_G / 2U);
    if (level > 100U) {
        level = 100U;
    }

    /* Retención del pico: si la nueva medida es menor, el brillo baja despacio. */
    if (level >= auto_level) {
        auto_level = level;
    } else if (auto_level > WS_DECAY) {
        auto_level -= WS_DECAY;
    } else {
        auto_level = 0U;
    }
    level = (auto_level < WS_MIN_LEVEL) ? WS_MIN_LEVEL : auto_level;

    /* 255 * proporción del eje * nivel del efecto * brillo máximo. */
    *r = (uint8_t)((((255U * ax) / sum) * level * bright_pct) / 10000U);
    *g = (uint8_t)((((255U * ay) / sum) * level * bright_pct) / 10000U);
    *b = (uint8_t)((((255U * az) / sum) * level * bright_pct) / 10000U);
}

/* Convierte el color en bytes de SPI y arranca el DMA. Los 4 LEDs llevan el mismo color.
   Cada byte contiene 2 bits de la tira: el bit más alto en el nibble superior. */
static void ws_show(uint8_t r, uint8_t g, uint8_t b)
{
    uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
    uint32_t k = 0U;

    while (k < WS_START_BYTES) {
        ws_buf[k] = 0U;
        k++;
    }
    for (uint32_t led = 0U; led < WS2812_NUM_LEDS; led++) {
        for (int32_t bit = 23; bit >= 1; bit -= 2) {
            uint8_t high = ((grb >> bit) & 1U) ? WS_NIBBLE_1 : WS_NIBBLE_0;
            uint8_t low  = ((grb >> (bit - 1)) & 1U) ? WS_NIBBLE_1 : WS_NIBBLE_0;
            ws_buf[k] = (uint8_t)((high << 4) | low);
            k++;
        }
    }
    /* Los bytes en cero del final dejan MOSI en bajo más de 50 us: es la señal de reset. */
    while (k < WS_BUF_LEN) {
        ws_buf[k] = 0U;
        k++;
    }

    /* Sincronización con el acelerómetro: PB8 (tira) está pegado a PB9 (SDA del MPU) en el
       conector, y los pulsos de SPI pueden dañar una lectura de I2C2 que esté en curso.
       Se espera a que llegue una muestra nueva (la lectura acaba de terminar); la trama dura
       unos 180 us y alcanza a salir completa antes del siguiente pulso de INT (1 ms).
       Si el MPU no está funcionando, se espera como máximo 2 ms y se envía igual. */
    {
        uint32_t count_aux = mpu6050_get_sample_count();
        uint32_t start = HAL_GetTick();

        while ((mpu6050_get_sample_count() == count_aux) && ((HAL_GetTick() - start) < 2U)) {
        }
    }

    shown_r = r;
    shown_g = g;
    shown_b = b;
    ws_busy = true;
    if (HAL_SPI_Transmit_DMA(&hspi_ws, ws_buf, WS_BUF_LEN) != HAL_OK) {
        ws_busy = false;
    }
}

/* Raíz cuadrada entera por el método de Newton: x = (x + n / x) / 2 hasta que deja de bajar. */
static uint32_t isqrt(uint32_t n)
{
    uint32_t x = n;
    uint32_t y = (x + 1U) / 2U;

    while (y < x) {
        x = y;
        y = (x + (n / x)) / 2U;
    }
    return x;
}

static uint32_t abs_i32(int32_t v)
{
    return (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
}
