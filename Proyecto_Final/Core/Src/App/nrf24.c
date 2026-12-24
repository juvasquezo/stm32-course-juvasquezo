/* Comunicación básica con el nRF24L01. Cada comando SPI empieza bajando CSN y termina subiéndolo.
   El primer byte que devuelve el módulo siempre es el registro STATUS.
     leer registro    : 0b000rrrrr (R_REGISTER)
     escribir registro: 0b001rrrrr (W_REGISTER)
   SPI2 está en APB1 (50 MHz); con prescaler /8 la SCK va a 6.25 MHz (el nRF acepta hasta 10 MHz).
   Modo SPI 0: reloj en reposo bajo y lectura en el flanco de subida. */
#include "stm32f4xx_hal.h"
#include "nrf24.h"
#include "system.h"

#define CMD_R_REGISTER  0x00U
#define CMD_W_REGISTER  0x20U
#define CMD_R_RX_PAYLOAD 0x61U
#define CMD_W_TX_PAYLOAD 0xA0U
#define CMD_FLUSH_TX    0xE1U
#define CMD_FLUSH_RX    0xE2U
#define CMD_R_RX_PL_WID 0x60U
#define CMD_W_ACK_PAYLOAD_P0 0xA8U
#define CMD_ACTIVATE    0x50U
#define CMD_NOP         0xFFU

#define CSN_PORT  GPIOB
#define CSN_PIN   GPIO_PIN_1
#define CE_PORT   GPIOB
#define CE_PIN    GPIO_PIN_0
#define IRQ_PORT  GPIOA
#define IRQ_PIN   GPIO_PIN_4

static SPI_HandleTypeDef hspi_nrf;
static volatile uint8_t selftest_result = 0U;  /* 1 = ok, 2 = falló. Se puede leer con el depurador. */

/* Dirección del enlace (5 bytes): debe ser igual en el carro y en el control. */
static const uint8_t link_addr[5] = { 'C', 'A', 'R', 'R', 'O' };

static void csn_low(void)  { HAL_GPIO_WritePin(CSN_PORT, CSN_PIN, GPIO_PIN_RESET); }
static void csn_high(void) { HAL_GPIO_WritePin(CSN_PORT, CSN_PIN, GPIO_PIN_SET); }
static void ce_low(void)   { HAL_GPIO_WritePin(CE_PORT, CE_PIN, GPIO_PIN_RESET); }
static void ce_high(void)  { HAL_GPIO_WritePin(CE_PORT, CE_PIN, GPIO_PIN_SET); }
static void write_cmd(uint8_t cmd);
static void write_buf(uint8_t cmd, const uint8_t *data, uint8_t len);

bool nrf24_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    /* CSN arriba (módulo no seleccionado) y CE abajo (radio en reposo) antes de configurar los pines. */
    csn_high();
    HAL_GPIO_WritePin(CE_PORT, CE_PIN, GPIO_PIN_RESET);
    gpio.Pin   = CSN_PIN | CE_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* IRQ es salida de colector abierto del nRF: necesita pull-up. */
    gpio.Pin  = IRQ_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(IRQ_PORT, &gpio);

    /* PB13 SCK, PB14 MISO, PB15 MOSI en AF5 (SPI2). */
    gpio.Pin       = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    hspi_nrf.Instance               = SPI2;
    hspi_nrf.Init.Mode              = SPI_MODE_MASTER;
    hspi_nrf.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi_nrf.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi_nrf.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi_nrf.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi_nrf.Init.NSS               = SPI_NSS_SOFT;
    hspi_nrf.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    hspi_nrf.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi_nrf.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi_nrf.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi_nrf.Init.CRCPolynomial     = 7U;
    if (HAL_SPI_Init(&hspi_nrf) != HAL_OK) {
        Error_Handler();
    }

    /* El nRF necesita ~100 ms desde que recibe alimentación antes de aceptar comandos. */
    HAL_Delay(100U);
    return nrf24_selftest();
}

uint8_t nrf24_read_reg(uint8_t reg)
{
    uint8_t tx[2] = { (uint8_t)(CMD_R_REGISTER | (reg & 0x1FU)), CMD_NOP };
    uint8_t rx[2] = { 0U, 0U };

    csn_low();
    (void)HAL_SPI_TransmitReceive(&hspi_nrf, tx, rx, 2U, 10U);
    csn_high();
    return rx[1];
}

void nrf24_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { (uint8_t)(CMD_W_REGISTER | (reg & 0x1FU)), value };
    uint8_t rx[2];

    csn_low();
    (void)HAL_SPI_TransmitReceive(&hspi_nrf, tx, rx, 2U, 10U);
    csn_high();
}

/* Escribe un valor de prueba en RF_CH, lo lee de vuelta y deja el valor original.
   Si el módulo no está conectado, MISO lee 0x00 o 0xFF y la prueba falla. */
bool nrf24_selftest(void)
{
    uint8_t original = nrf24_read_reg(NRF_REG_RF_CH);
    uint8_t readback;

    nrf24_write_reg(NRF_REG_RF_CH, 0x5AU & 0x7FU);
    readback = nrf24_read_reg(NRF_REG_RF_CH);
    nrf24_write_reg(NRF_REG_RF_CH, original);
    selftest_result = (readback == (0x5AU & 0x7FU)) ? 1U : 2U;
    return selftest_result == 1U;
}

bool nrf24_irq_active(void)
{
    return HAL_GPIO_ReadPin(IRQ_PORT, IRQ_PIN) == GPIO_PIN_RESET;
}

void nrf24_link_config(bool prx)
{
    ce_low();
    nrf24_write_reg(NRF_REG_CONFIG, 0x0CU);         /* Apagado mientras se configura (CRC de 2 bytes). */
    nrf24_write_reg(NRF_REG_SETUP_AW, 0x03U);       /* Direcciones de 5 bytes. */
    write_buf((uint8_t)(CMD_W_REGISTER | NRF_REG_RX_ADDR_P0), link_addr, 5U);
    write_buf((uint8_t)(CMD_W_REGISTER | NRF_REG_TX_ADDR), link_addr, 5U);
    nrf24_write_reg(NRF_REG_EN_AA, 0x01U);          /* ACK automático en el canal 0. */
    nrf24_write_reg(NRF_REG_EN_RXADDR, 0x01U);      /* Solo se usa el canal (pipe) 0. */
    /* Reintentos: espera 750 us entre intentos (con ACK payload largo a 1 Mbps hacen falta >= 500 us)
       y hasta 15 intentos. */
    nrf24_write_reg(NRF_REG_SETUP_RETR, 0x2FU);
    nrf24_write_reg(NRF_REG_RF_CH, NRF_CHANNEL);
    nrf24_write_reg(NRF_REG_RF_SETUP, 0x06U);       /* 1 Mbps, potencia máxima (0 dBm). */
    nrf24_write_reg(NRF_REG_FEATURE, 0x06U);        /* Paquete de tamaño dinámico + ACK payload. */
    if (nrf24_read_reg(NRF_REG_FEATURE) != 0x06U) {
        /* Algunos módulos (nRF24L01 sin "+", y clones) ignoran FEATURE y DYNPD hasta recibir el
           comando ACTIVATE (0x50 seguido de 0x73). Se manda y se vuelve a escribir. */
        uint8_t activate[2] = { CMD_ACTIVATE, 0x73U };
        csn_low();
        (void)HAL_SPI_Transmit(&hspi_nrf, activate, 2U, 10U);
        csn_high();
        nrf24_write_reg(NRF_REG_FEATURE, 0x06U);
    }
    nrf24_write_reg(NRF_REG_DYNPD, 0x01U);          /* Tamaño dinámico en el canal 0. */
    nrf24_flush_tx();
    nrf24_flush_rx();
    nrf24_clear_status(NRF_ST_RX_DR | NRF_ST_TX_DS | NRF_ST_MAX_RT);

    /* PWR_UP = 1 y PRIM_RX según el papel. El oscilador del nRF tarda ~1.5 ms en estabilizarse. */
    nrf24_write_reg(NRF_REG_CONFIG, prx ? 0x0FU : 0x0EU);
    HAL_Delay(2U);
    if (prx) {
        ce_high();      /* En recepción CE queda siempre en alto: el radio escucha. */
    }
    nrf24_dump();
}

/* Copia los registros del nRF en nrf_regs[] para revisarlos con el depurador. */
volatile uint8_t nrf_regs[0x20];
void nrf24_dump(void)
{
    for (uint8_t r = 0U; r < 0x1EU; r++) {
        nrf_regs[r] = nrf24_read_reg(r);
    }
}

uint8_t nrf24_status(void)
{
    uint8_t tx = CMD_NOP;
    uint8_t rx = 0U;

    csn_low();
    (void)HAL_SPI_TransmitReceive(&hspi_nrf, &tx, &rx, 1U, 10U);
    csn_high();
    return rx;
}

void nrf24_clear_status(uint8_t bits)
{
    /* Los bits de interrupción se borran escribiendo 1. */
    nrf24_write_reg(NRF_REG_STATUS, bits);
}

uint8_t nrf24_read_payload(uint8_t *data)
{
    uint8_t cmd[2] = { CMD_R_RX_PL_WID, CMD_NOP };
    uint8_t rsp[2] = { 0U, 0U };
    uint8_t len;

    csn_low();
    (void)HAL_SPI_TransmitReceive(&hspi_nrf, cmd, rsp, 2U, 10U);
    csn_high();
    len = rsp[1];
    if (len > NRF_PAYLOAD_MAX) {
        /* Un tamaño mayor a 32 indica un paquete dañado: la hoja de datos pide vaciar el FIFO. */
        nrf24_flush_rx();
        return 0U;
    }
    if (len == 0U) {
        return 0U;
    }
    csn_low();
    cmd[0] = CMD_R_RX_PAYLOAD;
    (void)HAL_SPI_Transmit(&hspi_nrf, cmd, 1U, 10U);
    (void)HAL_SPI_Receive(&hspi_nrf, data, len, 10U);
    csn_high();
    return len;
}

void nrf24_send(const uint8_t *data, uint8_t len)
{
    uint8_t empty = 0U;

    /* Un paquete de tamaño 0 no es válido con payload dinámico: la consulta lleva un byte en 0. */
    if (len == 0U) {
        data = &empty;
        len = 1U;
    }
    write_buf(CMD_W_TX_PAYLOAD, data, len);
    /* Pulso de al menos 10 us en CE para que el radio transmita. */
    ce_high();
    for (volatile uint32_t d = 0U; d < 300U; d++) { }
    ce_low();
}

void nrf24_write_ack_payload(const uint8_t *data, uint8_t len)
{
    write_buf(CMD_W_ACK_PAYLOAD_P0, data, len);
}

void nrf24_flush_tx(void)
{
    write_cmd(CMD_FLUSH_TX);
}

void nrf24_flush_rx(void)
{
    write_cmd(CMD_FLUSH_RX);
}

static void write_cmd(uint8_t cmd)
{
    csn_low();
    (void)HAL_SPI_Transmit(&hspi_nrf, &cmd, 1U, 10U);
    csn_high();
}

/* Manda un comando seguido de varios bytes en la misma transacción (CSN en bajo todo el tiempo). */
static void write_buf(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    csn_low();
    (void)HAL_SPI_Transmit(&hspi_nrf, &cmd, 1U, 10U);
    (void)HAL_SPI_Transmit(&hspi_nrf, (uint8_t *)data, len, 10U);
    csn_high();
}
