/* Enlace por radio del carro. El control (Nucleo) transmite cada 10 ms un paquete con lo que la
   usuaria escribió, o un byte 0 de consulta si no escribió nada. El nRF del carro responde cada
   paquete con un ACK automático, y si hay datos cargados con W_ACK_PAYLOAD, los manda dentro de ese
   ACK. Así las respuestas del carro llegan al control sin que el carro tenga que transmitir.

   Paquetes binarios (formato en nrf24.h):
   - El control manda cada 20 ms un paquete de manejo [0xD1, acelerador, dirección, botones]. No es
     texto: se guarda aparte y app.c se lo pasa a drive.c.
   - El carro pone cada 200 ms un paquete de telemetría (batería, estado y posición) en el
     FIFO de ACK, antes que el texto, para que el control lo muestre en su pantalla.

   Interrupción: PA4 (IRQ del nRF, activo en bajo) -> EXTI4 -> radio_flag -> EV_RADIO. */
#include <string.h>
#include "stm32f4xx_hal.h"
#include "radio.h"
#include "nrf24.h"

#define OUT_SIZE        1536U   /* Cola de respuestas (help es la más larga, ~1300 bytes). */
#define LINK_TIMEOUT_MS 1000U
#define CONFIG_PRX      0x0FU   /* Valor de CONFIG que deja nrf24_link_config(true). */
#define CHECK_EVERY     5U      /* radio_check corre cada 100 ms: se revisa el nRF cada 500 ms. */

volatile uint8_t radio_flag = 0U;

static uint8_t  out_buf[OUT_SIZE];      /* Cola circular de bytes por enviar. */
static uint16_t out_head = 0U;          /* Posición donde se escribe. */
static uint16_t out_tail = 0U;          /* Posición desde donde se lee. */
static uint16_t out_count = 0U;
static uint32_t last_rx_ms = 0U;
static bool     link_up = false;
static bool     drive_new = false;      /* Llegó un paquete de manejo que aún no se ha aplicado. */
static int8_t   drive_throttle = 0;
static int8_t   drive_steer = 0;
static uint8_t  drive_buttons = 0U;
static bool     telem_pending = false;  /* Hay telemetría esperando turno en el FIFO de ACK. */
static uint8_t  telem_packet[LINK_TELEM_LEN];
static volatile uint32_t drive_packets = 0U;
static volatile uint32_t rx_packets = 0U;   /* Contadores para ver con el depurador. */
static volatile uint32_t ack_sent = 0U;
static uint32_t reinit_count = 0U;      /* Veces que el nRF se encontró reiniciado y se reconfiguró. */

static void load_ack_payloads(void);

void radio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    nrf24_link_config(true);

    /* PA4 ya es entrada con pull-up (nrf24_init); ahora además genera interrupción al bajar. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin  = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_NVIC_SetPriority(EXTI4_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
}

uint16_t radio_process(uint8_t *data)
{
    uint16_t total = 0U;
    uint8_t status = nrf24_status();
    uint8_t packet[NRF_PAYLOAD_MAX];
    uint8_t len;

    /* Se borran primero las banderas para que el pin IRQ suba y el próximo paquete vuelva a
       generar un flanco. Lo que ya está en el FIFO se lee de todas formas en el ciclo de abajo. */
    nrf24_clear_status(NRF_ST_RX_DR | NRF_ST_TX_DS | NRF_ST_MAX_RT);

    if ((status & NRF_ST_TX_DS) != 0U) {
        ack_sent++;     /* En modo PRX, TX_DS indica que salió un ACK con datos. */
    }

    while ((nrf24_read_reg(NRF_REG_FIFO_STATUS) & NRF_FIFO_RX_EMPTY) == 0U) {
        len = nrf24_read_payload(packet);
        rx_packets++;
        last_rx_ms = HAL_GetTick();
        link_up = true;
        if ((len == LINK_DRIVE_LEN) && (packet[0] == LINK_DRIVE_HDR)) {
            /* Paquete de manejo: se guarda el más reciente (si llegan dos, vale el último). */
            drive_throttle = (int8_t)packet[1];
            drive_steer    = (int8_t)packet[2];
            drive_buttons  = packet[3];
            drive_new = true;
            drive_packets++;
            continue;
        }
        /* El byte 0 es la consulta vacía del control; no se pasa a la línea de comandos. */
        for (uint8_t i = 0U; i < len; i++) {
            if ((packet[i] != 0U) && (total < RADIO_RX_MAX)) {
                data[total] = packet[i];
                total++;
            }
        }
    }

    load_ack_payloads();
    return total;
}

void radio_queue(const uint8_t *data, uint16_t length)
{
    if (!link_up) {
        return;     /* Sin control al otro lado no se acumulan mensajes viejos. */
    }
    for (uint16_t i = 0U; (i < length) && (out_count < OUT_SIZE); i++) {
        out_buf[out_head] = data[i];
        out_head = (uint16_t)((out_head + 1U) % OUT_SIZE);
        out_count++;
    }
}

bool radio_get_drive(int8_t *throttle, int8_t *steer, uint8_t *buttons)
{
    if (!drive_new) {
        return false;
    }
    drive_new = false;
    *throttle = drive_throttle;
    *steer = drive_steer;
    *buttons = drive_buttons;
    return true;
}

void radio_set_telemetry(const uint8_t *packet)
{
    if (!link_up) {
        return;
    }
    memcpy(telem_packet, packet, LINK_TELEM_LEN);
    telem_pending = true;
}

bool radio_link_up(void)
{
    return link_up;
}

void radio_check(void)
{
    if (link_up && ((HAL_GetTick() - last_rx_ms) > LINK_TIMEOUT_MS)) {
        /* El control dejó de consultar: se descarta lo pendiente para no mandar texto viejo. */
        link_up = false;
        out_head = 0U;
        out_tail = 0U;
        out_count = 0U;
        telem_pending = false;
        nrf24_flush_tx();
    }
    if (nrf24_irq_active()) {
        radio_flag = 1U;
    }

    /* Si el voltaje cae (motores arrancando con la batería baja) el nRF se puede reiniciar solo:
       vuelve a sus valores de fábrica (apagado, otra dirección) y el carro queda sordo hasta que
       se reinicie todo. Cada 500 ms se lee CONFIG; si no es el que se configuró, se reconfigura. */
    {
        static uint8_t check_count = 0U;

        check_count++;
        if (check_count >= CHECK_EVERY) {
            check_count = 0U;
            if (nrf24_read_reg(NRF_REG_CONFIG) != CONFIG_PRX) {
                nrf24_link_config(true);
                reinit_count++;
            }
        }
    }
}

uint32_t radio_reinit_count(void)
{
    return reinit_count;
}

/* Mientras el FIFO de transmisión del nRF tenga espacio (3 paquetes) se cargan datos de la cola.
   Cada paquete sale con el ACK del siguiente paquete que mande el control. */
static void load_ack_payloads(void)
{
    uint8_t packet[NRF_PAYLOAD_MAX];
    uint8_t len;

    /* La telemetría va primero y en su propio paquete. */
    if (telem_pending && ((nrf24_read_reg(NRF_REG_FIFO_STATUS) & NRF_FIFO_TX_FULL) == 0U)) {
        nrf24_write_ack_payload(telem_packet, LINK_TELEM_LEN);
        telem_pending = false;
    }

    while ((out_count > 0U) && ((nrf24_read_reg(NRF_REG_FIFO_STATUS) & NRF_FIFO_TX_FULL) == 0U)) {
        len = 0U;
        while ((len < NRF_PAYLOAD_MAX) && (out_count > 0U)) {
            packet[len] = out_buf[out_tail];
            out_tail = (uint16_t)((out_tail + 1U) % OUT_SIZE);
            out_count--;
            len++;
        }
        nrf24_write_ack_payload(packet, len);
    }
}

/* ISR de EXTI4: solo levanta la bandera, la máquina de estados atiende el radio. */
void EXTI4_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_4);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_4) {
        radio_flag = 1U;
    }
}
