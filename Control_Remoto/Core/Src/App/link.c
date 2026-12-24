/* Enlace por radio del control (Nucleo). El nRF24 queda como transmisor (PTX):
   1. Cada 10 ms (link_send) se carga un paquete con hasta 32 bytes de la cola de la usuaria, o un
      byte 0 de consulta, y se transmite. El carro lo confirma con un ACK automático.
   2. Si el carro tenía respuestas cargadas, vienen dentro de ese ACK.
   3. Al terminar, el pin IRQ baja (EXTI4 -> radio_flag) y link_process lee el resultado:
      TX_DS = el carro recibió el paquete; RX_DR = el ACK traía datos; MAX_RT = no hubo respuesta.
   Si no hubo respuesta, el paquete se vuelve a mandar en el siguiente turno (no se pierde lo escrito).
   Los turnos se alternan: uno lleva texto (o la consulta) y el siguiente el paquete de manejo de los
   joysticks (link_send_drive), así el carro recibe acelerador y dirección cada 20 ms.
   El carro manda cada 200 ms un paquete de telemetría (batería, estado y posición) dentro de un ACK. */
#include "stm32f4xx_hal.h"
#include "link.h"
#include "nrf24.h"

#define TELEM_TIMEOUT_MS 2000U  /* Sin telemetría en este tiempo, el voltaje mostrado ya no vale. */
#define OUT_SIZE        512U    /* Lo que escribe la usuaria y aún no llega al carro. */
#define BUSY_TIMEOUT_MS 50U     /* Si el IRQ nunca llega, se libera el radio. */
#define LOST_AFTER      20U     /* 20 fallos seguidos (~0.3 s) = enlace perdido. */

volatile uint8_t radio_flag = 0U;

static uint8_t  out_buf[OUT_SIZE];
static uint16_t out_head = 0U;
static uint16_t out_tail = 0U;
static uint16_t out_count = 0U;
static uint8_t  in_flight = 0U;     /* Bytes de usuaria en el paquete que está en el aire (0 = consulta). */
static bool     busy = false;
static uint32_t sent_ms = 0U;
static uint32_t fail_streak = 0U;
static bool     connected = false;
static uint8_t  pending_event = 0U;
static uint16_t car_mv = 0U;        /* Batería del carro según la última telemetría. */
static uint8_t  car_pct = 0U;
static uint8_t  car_state = 0U;
static uint8_t  car_epoch = 0U;
static int16_t  car_x_cm = 0;
static int16_t  car_y_cm = 0;
static int16_t  car_heading = 0;
static int16_t  car_speed_cms = 0;  /* Velocidad del carro (cm/s) según la última telemetría. */
static uint32_t telem_count = 0U;   /* Aumenta con cada telemetría: la pantalla sabe si hay posición nueva. */
static uint32_t telem_ms = 0U;
static bool     telem_valid = false;
static volatile uint32_t ok_count = 0U;     /* Contadores para ver con el depurador. */
static volatile uint32_t fail_count = 0U;

void link_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    nrf24_link_config(false);

    /* PA4 ya es entrada con pull-up (nrf24_init); ahora además genera interrupción al bajar. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin  = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_NVIC_SetPriority(EXTI4_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
}

void link_queue(const uint8_t *data, uint16_t length)
{
    for (uint16_t i = 0U; (i < length) && (out_count < OUT_SIZE); i++) {
        out_buf[out_head] = data[i];
        out_head = (uint16_t)((out_head + 1U) % OUT_SIZE);
        out_count++;
    }
}

/* true si el radio está libre para un paquete nuevo. Si el IRQ del anterior nunca llegó,
   pasado BUSY_TIMEOUT_MS se limpia el nRF y se libera. */
static bool radio_free(void)
{
    if (busy) {
        if ((HAL_GetTick() - sent_ms) < BUSY_TIMEOUT_MS) {
            return false;   /* Todavía se está esperando el resultado del paquete anterior. */
        }
        nrf24_flush_tx();
        nrf24_clear_status(NRF_ST_RX_DR | NRF_ST_TX_DS | NRF_ST_MAX_RT);
        busy = false;
    }
    return true;
}

void link_send(void)
{
    uint8_t packet[NRF_PAYLOAD_MAX];
    uint16_t pos = out_tail;

    if (!radio_free()) {
        return;
    }

    /* Los bytes se copian sin sacarlos de la cola: solo se borran cuando el carro confirma. */
    in_flight = 0U;
    while ((in_flight < NRF_PAYLOAD_MAX) && (in_flight < out_count)) {
        packet[in_flight] = out_buf[pos];
        pos = (uint16_t)((pos + 1U) % OUT_SIZE);
        in_flight++;
    }
    busy = true;
    sent_ms = HAL_GetTick();
    nrf24_send(packet, in_flight);
}

void link_send_drive(int8_t throttle, int8_t steer, uint8_t buttons)
{
    uint8_t packet[LINK_DRIVE_LEN];

    if (!radio_free()) {
        return;
    }
    packet[0] = LINK_DRIVE_HDR;
    packet[1] = (uint8_t)throttle;
    packet[2] = (uint8_t)steer;
    packet[3] = buttons;
    in_flight = 0U;     /* No lleva texto: al confirmarse no se saca nada de la cola. */
    busy = true;
    sent_ms = HAL_GetTick();
    nrf24_send(packet, LINK_DRIVE_LEN);
}

uint16_t link_process(uint8_t *data)
{
    uint16_t total = 0U;
    uint8_t status = nrf24_status();
    uint8_t len;

    nrf24_clear_status(NRF_ST_RX_DR | NRF_ST_TX_DS | NRF_ST_MAX_RT);

    if ((status & NRF_ST_TX_DS) != 0U) {
        /* El carro recibió el paquete: se sacan de la cola los bytes que iban en él. */
        out_tail = (uint16_t)((out_tail + in_flight) % OUT_SIZE);
        out_count = (uint16_t)(out_count - in_flight);
        in_flight = 0U;
        busy = false;
        ok_count++;
        fail_streak = 0U;
        if (!connected) {
            connected = true;
            pending_event = 1U;
        }
    } else if ((status & NRF_ST_MAX_RT) != 0U) {
        /* Sin respuesta tras los reintentos: se descarta del nRF y se repite en el próximo turno. */
        nrf24_flush_tx();
        in_flight = 0U;
        busy = false;
        fail_count++;
        fail_streak++;
        if (connected && (fail_streak >= LOST_AFTER)) {
            connected = false;
            pending_event = 2U;
        }
    }

    /* Lo que llegó en los ACK: telemetría (paquete binario 0xD2) o texto de respuesta del carro. */
    while ((total <= (LINK_RX_MAX - NRF_PAYLOAD_MAX)) &&
           ((nrf24_read_reg(NRF_REG_FIFO_STATUS) & NRF_FIFO_RX_EMPTY) == 0U)) {
        len = nrf24_read_payload(&data[total]);
        if ((len == LINK_TELEM_LEN) && (data[total] == LINK_TELEM_HDR)) {
            const uint8_t *t = &data[total];

            car_mv      = (uint16_t)(t[1] | ((uint16_t)t[2] << 8));
            car_pct     = t[3];
            car_state   = t[4];
            car_epoch   = t[5];
            car_x_cm    = (int16_t)(t[6] | ((uint16_t)t[7] << 8));
            car_y_cm    = (int16_t)(t[8] | ((uint16_t)t[9] << 8));
            car_heading = (int16_t)(t[10] | ((uint16_t)t[11] << 8));
            car_speed_cms = (int16_t)(t[12] | ((uint16_t)t[13] << 8));
            telem_count++;
            telem_ms = HAL_GetTick();
            telem_valid = true;
        } else {
            total = (uint16_t)(total + len);
        }
    }
    return total;
}

bool link_connected(void)
{
    return connected;
}

bool link_car_mv(uint16_t *mv, uint8_t *pct)
{
    if (telem_valid && ((HAL_GetTick() - telem_ms) > TELEM_TIMEOUT_MS)) {
        telem_valid = false;
    }
    *mv = car_mv;
    *pct = car_pct;
    return telem_valid;
}

bool link_car_speed(int16_t *cms)
{
    *cms = car_speed_cms;
    return telem_valid;
}

bool link_car_joystick(void)
{
    return telem_valid && ((car_state & LINK_ST_JOYSTICK) != 0U);
}

bool link_car_home(void)
{
    return telem_valid && ((car_state & LINK_ST_HOME) != 0U);
}

bool link_car_pi(void)
{
    return telem_valid && ((car_state & LINK_ST_PI) != 0U);
}

uint32_t link_car_pose(int16_t *x_cm, int16_t *y_cm, int16_t *heading_deg, uint8_t *epoch)
{
    *x_cm = car_x_cm;
    *y_cm = car_y_cm;
    *heading_deg = car_heading;
    *epoch = car_epoch;
    return telem_count;
}

uint8_t link_event(void)
{
    uint8_t ev = pending_event;

    pending_event = 0U;
    return ev;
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
