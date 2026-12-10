/* DS1307: guarda la fecha y la hora en 7 registros (0x00 a 0x06) codificados en BCD.
   BCD significa que cada dígito decimal ocupa 4 bits: 45 se guarda como 0x45. */
#include <string.h>
#include "stm32f4xx_hal.h"
#include "rtc.h"
#include "i2c_bus.h"
#include "mpu6050.h"
#include "ws2812.h"

#define RTC_ADDR        (0x68U << 1)    /* La HAL espera la dirección de 7 bits desplazada a la izquierda. */
#define RTC_TIMEOUT_MS  100U
#define RTC_MAX_FAILS   3U              /* Se muestra error solo después de 3 lecturas fallidas seguidas. */
#define RTC_TRIES       3U              /* Intentos por cada actualización antes de contarla como fallida. */

static rtc_t   last_time;               /* Última hora decodificada correctamente. */
static bool    last_halted = false;
static uint32_t fail_count = RTC_MAX_FAILS;   /* Arranca "sin datos" hasta la primera lectura buena. */
static uint32_t rtc_errors = 0U;        /* Total de lecturas fallidas, para diagnóstico (comando info). */
static uint32_t rtc_last_error = 0U;    /* Código de error de la HAL de la última falla. */

static uint8_t bcd2bin(uint8_t v);
static uint8_t bin2bcd(uint8_t v);
static uint8_t day_of_week(uint8_t d, uint8_t mo, uint8_t y);
static bool    rtc_write(const rtc_t *t);
static void    rtc_decode(const uint8_t *b, rtc_t *t, bool *halted);
static void    rtc_from_compile(rtc_t *t);

bool rtc_init(void)
{
    rtc_t t;
    bool halted = false;

    if (HAL_I2C_IsDeviceReady(&hi2c1, RTC_ADDR, 3U, 50U) != HAL_OK) {
        return false;
    }
    if (!rtc_read(&t, &halted)) {
        return false;
    }
    last_time = t;
    last_halted = halted;
    fail_count = 0U;
    /* Si la pila se retiró o es la primera vez, CH = 1 y el reloj no cuenta.
       En ese caso se carga la fecha y hora en que se compiló el programa. */
    if (halted) {
        rtc_from_compile(&t);
        return rtc_write(&t);
    }
    return true;
}

bool rtc_read(rtc_t *t, bool *halted)
{
    uint8_t b[7];

    HAL_StatusTypeDef status;
    uint32_t start = HAL_GetTick();

    /* Se espera a que termine la trama de la tira LED (unos 180 us). Midiendo con el depurador se
       vio que los pulsos rápidos de SPI en PB8, junto a los cables de I2C1 (PB6/PB7), hacían que
       el RTC no respondiera (error 0x04, sin ACK). La siguiente trama no puede empezar mientras
       tanto, porque la envía la misma máquina de estados. */
    while (ws2812_is_busy() && ((HAL_GetTick() - start) < 2U)) {
    }

    /* Lectura protegida: en modo bloqueante la CPU debe atender cada paso del I2C a tiempo, y las
       interrupciones del MPU (1000 por segundo) la retrasaban, haciendo fallar muchas lecturas.
       BASEPRI bloquea todas las interrupciones de prioridad 1 o menor durante la lectura (< 1 ms);
       solo queda activa SysTick (prioridad 0), que la HAL necesita para medir el timeout.
       Las interrupciones bloqueadas no se pierden: quedan pendientes y se atienden al terminar. */
    __set_BASEPRI(1U << (8U - __NVIC_PRIO_BITS));
    status = HAL_I2C_Mem_Read(&hi2c1, RTC_ADDR, 0x00U, I2C_MEMADD_SIZE_8BIT, b, 7U, RTC_TIMEOUT_MS);
    __set_BASEPRI(0U);

    if (status != HAL_OK) {
        rtc_last_error = HAL_I2C_GetError(&hi2c1);
        rtc_errors++;
        /* Si la lectura falla, el bus pudo quedar trabado: se libera para el siguiente intento. */
        i2c_bus_recover(&hi2c1);
        return false;
    }
    rtc_decode(b, t, halted);
    return true;
}

/* Estado DISPLAY_DRAW: actualiza la copia de la hora cada 600 ms. Mientras acap está capturando
   no se lee, para no retrasar ninguna de las 512 muestras; la pantalla usa la última hora. */
void rtc_update(void)
{
    rtc_t t;
    bool halted;

    if (mpu6050_capture_busy()) {
        return;
    }
    for (uint32_t i = 0U; i < RTC_TRIES; i++) {
        if (rtc_read(&t, &halted)) {
            last_time = t;
            last_halted = halted;
            fail_count = 0U;
            return;
        }
    }
    if (fail_count < RTC_MAX_FAILS) {
        fail_count++;
    }
}

bool rtc_get_last(rtc_t *t, bool *halted)
{
    *t = last_time;
    *halted = last_halted;
    return fail_count < RTC_MAX_FAILS;
}

uint32_t rtc_get_errors(void)
{
    return rtc_errors;
}

uint32_t rtc_get_last_error(void)
{
    return rtc_last_error;
}

bool rtc_set_time(uint8_t h, uint8_t m, uint8_t s)
{
    rtc_t t;
    bool halted;

    if ((h > 23U) || (m > 59U) || (s > 59U)) {
        return false;
    }
    /* Se parte de la última lectura para conservar la fecha y solo reemplazar la hora. */
    if (!rtc_get_last(&t, &halted)) {
        return false;
    }
    t.h = h;
    t.m = m;
    t.s = s;
    return rtc_write(&t);
}

bool rtc_set_date(uint8_t d, uint8_t mo, uint8_t y)
{
    static const uint8_t days_in_month[12] = {31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    rtc_t t;
    bool halted;

    if ((mo < 1U) || (mo > 12U) || (y > 99U) || (d < 1U) || (d > days_in_month[mo - 1U])) {
        return false;
    }
    /* Se parte de la última lectura para conservar la hora y solo reemplazar la fecha. */
    if (!rtc_get_last(&t, &halted)) {
        return false;
    }
    t.d = d;
    t.mo = mo;
    t.y = y;
    t.dow = day_of_week(d, mo, y);
    return rtc_write(&t);
}

const char *rtc_day_name(uint8_t dow)
{
    static const char *names[8] = {"???", "sun", "mon", "tue", "wed", "thu", "fri", "sat"};
    return (dow <= 7U) ? names[dow] : names[0];
}

/* Convierte los 7 registros BCD a números normales. */
static void rtc_decode(const uint8_t *b, rtc_t *t, bool *halted)
{
    *halted = (b[0] & 0x80U) != 0U;    /* Bit 7 de segundos: CH, oscilador detenido. */
    t->s   = bcd2bin(b[0] & 0x7FU);
    t->m   = bcd2bin(b[1] & 0x7FU);
    t->h   = bcd2bin(b[2] & 0x3FU);    /* Bits 5..0 en modo de 24 horas. */
    t->dow = b[3] & 0x07U;
    t->d   = bcd2bin(b[4] & 0x3FU);
    t->mo  = bcd2bin(b[5] & 0x1FU);
    t->y   = bcd2bin(b[6]);
}

/* Escribe los 7 registros juntos. CH = 0 arranca el oscilador y el bit 6 de horas en 0 fija 24 h. */
static bool rtc_write(const rtc_t *t)
{
    uint8_t b[7];

    b[0] = bin2bcd(t->s) & 0x7FU;
    b[1] = bin2bcd(t->m);
    b[2] = bin2bcd(t->h) & 0x3FU;
    b[3] = t->dow;
    b[4] = bin2bcd(t->d);
    b[5] = bin2bcd(t->mo);
    b[6] = bin2bcd(t->y);
    HAL_StatusTypeDef status;
    uint32_t start = HAL_GetTick();

    /* Misma protección que en rtc_read: sin trama de la tira y sin interrupciones. */
    while (ws2812_is_busy() && ((HAL_GetTick() - start) < 2U)) {
    }
    __set_BASEPRI(1U << (8U - __NVIC_PRIO_BITS));
    status = HAL_I2C_Mem_Write(&hi2c1, RTC_ADDR, 0x00U, I2C_MEMADD_SIZE_8BIT, b, 7U, RTC_TIMEOUT_MS);
    __set_BASEPRI(0U);

    if (status != HAL_OK) {
        i2c_bus_recover(&hi2c1);
        return false;
    }
    /* La pantalla y los comandos usan la copia guardada, así que se actualiza de una vez. */
    last_time = *t;
    last_halted = false;
    fail_count = 0U;
    return true;
}

/* 0x45 -> 4 * 10 + 5 = 45 */
static uint8_t bcd2bin(uint8_t v)
{
    return (uint8_t)(((v >> 4) * 10U) + (v & 0x0FU));
}

/* 45 -> (4 << 4) | 5 = 0x45 */
static uint8_t bin2bcd(uint8_t v)
{
    return (uint8_t)(((v / 10U) << 4) | (v % 10U));
}

/* Método de Sakamoto: devuelve 0 = domingo; el DS1307 usa 1..7, por eso se suma 1. */
static uint8_t day_of_week(uint8_t d, uint8_t mo, uint8_t y)
{
    static const int offset[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    int year = 2000 + (int)y;

    if (mo < 3U) {
        year--;
    }
    return (uint8_t)(((year + (year / 4) - (year / 100) + (year / 400) +
                       offset[mo - 1U] + (int)d) % 7) + 1);
}

/* El compilador deja la fecha y hora en __DATE__ = "Dec  7 2026" y __TIME__ = "13:45:07". */
static void rtc_from_compile(rtc_t *t)
{
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";

    t->mo = 1U;
    for (uint8_t i = 0U; i < 12U; i++) {
        if (strncmp(__DATE__, &months[3U * i], 3U) == 0) {
            t->mo = (uint8_t)(i + 1U);
        }
    }
    t->d = (uint8_t)(((__DATE__[4] == ' ') ? 0 : ((__DATE__[4] - '0') * 10)) + (__DATE__[5] - '0'));
    t->y = (uint8_t)(((__DATE__[9] - '0') * 10) + (__DATE__[10] - '0'));
    t->h = (uint8_t)(((__TIME__[0] - '0') * 10) + (__TIME__[1] - '0'));
    t->m = (uint8_t)(((__TIME__[3] - '0') * 10) + (__TIME__[4] - '0'));
    t->s = (uint8_t)(((__TIME__[6] - '0') * 10) + (__TIME__[7] - '0'));
    t->dow = day_of_week(t->d, t->mo, t->y);
}
