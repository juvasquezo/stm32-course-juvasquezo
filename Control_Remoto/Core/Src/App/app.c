/* Control remoto (Nucleo-F411RE): puente entre el monitor serial del computador y el carro.
   Lo que se escribe en el monitor serial (USART2, el USB de la Nucleo) se manda por radio al carro,
   y lo que el carro responde llega en los ACK del nRF24 y se escribe en el monitor serial.
   Para la usuaria es como estar conectada por cable a la Black Pill: los comandos (help, m, vbat,
   imu, servo...) los ejecuta el carro.
   Además lee los dos joysticks (ADC1 + DMA) y cada 20 ms le manda al carro un paquete de manejo
   con acelerador y dirección. Los turnos de radio de 10 ms se alternan: texto, manejo, texto...
   El botón azul B1 de la Nucleo activa o apaga la impresión de los joysticks en el monitor serial.
   Si hay una OLED en I2C1 (PB6/PB7) muestra el enlace y la batería del carro (pantalla 1) o el
   mapa de la ruta del carro (pantalla 2) o su posición (pantalla 3); el SW del joystick derecho
   cambia de pantalla y el SW izquierdo abre un menú (volver a home, detener, borrar mapa...).
   Heartbeat (LED externo en PH1): parpadeo rápido (100 ms) = buscando el carro,
   lento (500 ms) = carro conectado.

   Misma estructura de la Tarea 2 y del parcial: las interrupciones solo levantan banderas,
   get_next_event() las revisa en orden de prioridad y todos los estados vuelven a IDLE.
   La UART es la del parcial (recepción ping-pong con DMA y transmisión con DMA).

   INTERRUPCIONES (qué bandera levanta cada una)
   - TIM11 (250 ms, heartbeat.c) ......... blink_flag          -> EV_BLINK
   - TIM10 (10 ms, tick.c) ............... link_flag           -> EV_LINK
                       (cada 50 ms) ...... display_flag        -> EV_DISPLAY
   - EXTI4 (IRQ del nRF24 en PA4) ........ radio_flag          -> EV_RADIO
   - USART2 IDLE / DMA1 Stream5 .......... rx_block[i].ready   -> EV_UART_RX
   - DMA1 Stream6 (fin de transmisión) ... tx_busy = false     -> permite EV_UART_TX
   - Errores de UART ..................... rx_error_count      -> EV_UART_ERROR
   ADC1 + DMA2 Stream0 (joysticks) trabajan solos, sin interrupción.

   MÁQUINA DE ESTADOS
     IDLE        : espera un evento sin bloquear (get_next_event)
     UART_RX     : pasa los bytes recibidos a la cola del radio (EV_UART_RX)
     UART_ERROR  : informa errores o pausas de la recepción (EV_UART_ERROR)
     RADIO       : resultado del último envío y respuestas del carro (EV_RADIO)
     LINK        : manda el siguiente paquete al carro: texto o manejo, alternados (EV_LINK, 10 ms)
     DISPLAY     : dibuja o envía una página de la OLED (EV_DISPLAY, 50 ms)
     UART_TX     : arranca el DMA con el texto pendiente (EV_UART_TX)
     BLINK       : invierte el LED del heartbeat en PH1 (EV_BLINK)
     ERROR       : estado inválido, se recupera hacia IDLE */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"
#include "heartbeat.h"
#include "tick.h"
#include "nrf24.h"
#include "link.h"
#include "joystick.h"
#include "screen.h"

#define RX_BLOCK_SIZE   32U     /* DMA termina la recepción al llenar estos 32 bytes o al detectar inactividad. */
#define TX_BUF_SIZE     2048U   /* Máximo de bytes que se agrupan antes de iniciar una transmisión DMA. */
#define HB_SEARCHING_MS 100U    /* LED de PH1: rápido mientras no hay carro... */
#define HB_CONNECTED_MS 500U    /* ...y lento cuando el carro responde. */
#define JOY_PRINT_EVERY 10U     /* Con B1 activo se imprime 1 de cada 10 paquetes de manejo (200 ms). */
#define B1_PORT         GPIOC   /* Botón azul de la Nucleo: 0 = presionado. */
#define B1_PIN          GPIO_PIN_13

typedef enum {
    STATE_IDLE,             /* Reposo: espera un evento sin bloquear */
    STATE_UART_RX,
    STATE_UART_ERROR,
    STATE_RADIO,
    STATE_LINK,
    STATE_DISPLAY,
    STATE_UART_TX,
    STATE_BLINK,
    STATE_ERROR,            /* Estado inválido: se recupera hacia STATE_IDLE */
    NUM_STATES              /* Centinela: cantidad de estados, valida el rango */
} State_t;

typedef enum {
    EV_NONE,
    EV_UART_RX,
    EV_UART_ERROR,
    EV_RADIO,
    EV_LINK,
    EV_DISPLAY,
    EV_UART_TX,
    EV_BLINK
} Event_t;

typedef struct {
    uint8_t data[RX_BLOCK_SIZE];    /* DMA deposita aquí los bytes que llegan por UART. */
    volatile uint16_t size;         /* Número de bytes válidos cuando ready está activo. */
    volatile bool ready;            /* La ISR lo pone en true: el bloque está listo para procesarse. */
} rx_block_t;

static UART_HandleTypeDef huart2;           /* Estructura HAL con la configuración, registros y estado de USART2. */
static DMA_HandleTypeDef hdma_usart2_rx;    /* Canal que mueve datos desde USART2 hacia la memoria. */
static DMA_HandleTypeDef hdma_usart2_tx;    /* Canal que mueve datos desde la memoria hacia USART2. */
static rx_block_t rx_block[2];              /* Un bloque se procesa mientras DMA puede llenar el otro. */
static uint8_t rx_read_index = 0U;          /* Bloque que la máquina de estados debe procesar a continuación. */
static volatile uint8_t rx_dma_index = 0U;  /* Índice del bloque que DMA está llenando actualmente. */
static volatile bool rx_paused = false;     /* Se activa si ambos bloques quedaron pendientes de procesar. */
static volatile uint32_t rx_pause_count = 0U;
static volatile uint32_t rx_error_count = 0U;
static volatile uint32_t rx_last_error = 0U;
static uint32_t reported_errors = 0U;       /* Errores ya informados por UART. */
static uint32_t reported_pauses = 0U;

static uint8_t tx_fill[TX_BUF_SIZE];        /* Respuestas pendientes de enviar cuando el DMA de transmisión quede libre. */
static uint16_t tx_fill_len = 0U;
static uint8_t tx_dma_buf[TX_BUF_SIZE];     /* Buffer que DMA lee mientras transmite; no debe cambiar durante el envío. */
static volatile bool tx_busy = false;       /* Evita iniciar una segunda transmisión mientras la primera sigue activa. */
static bool nrf_ok = false;                 /* Sin radio se siguen leyendo los joysticks, pero no se transmite. */


static uint8_t state_entry_flag = 1U;       /* 1 mientras se entra a un estado nuevo */
static State_t current_state = STATE_IDLE;
static Event_t current_event = EV_NONE;

static Event_t get_next_event(void);
static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_bytes(const uint8_t *data, uint16_t length);
static void uart2_send_text(const char *text);
static void uart2_flush(void);
static void uart_rx_process(void);
static void uart_report_errors(void);
static void radio_task(void);
static void link_task(void);
static void joystick_print(void);
static void report_status(bool ok, const char *name);

/* Se ejecuta una vez al arrancar. Prepara la UART, el radio y la base de tiempo. */
void app_init(void)
{
    char msg[96];

    /* La UART debe estar lista antes de escribir el mensaje inicial o configurar sus canales DMA. */
    uart2_init();
    uart2_send_text("\r\nRemote control: everything you type goes to the car by radio\r\n");

    /* Joysticks: se calibra el centro ahora, por eso no se deben tocar al encender. */
    joystick_init();
    (void)snprintf(msg, sizeof msg, "joystick centers: L x%u y%u  R x%u y%u%s\r\n",
                   joystick_center(JOY_L_X), joystick_center(JOY_L_Y),
                   joystick_center(JOY_R_X), joystick_center(JOY_R_Y),
                   (joystick_axis_ok(JOY_L_X) && joystick_axis_ok(JOY_R_Y)) ? "" :
                   "  (an axis is off-center: check wiring, that axis sends 0)");
    uart2_send_text(msg);
    uart2_send_text("press B1 (blue button) to print the joysticks\r\n");
    {
        GPIO_InitTypeDef gpio = {0};

        __HAL_RCC_GPIOC_CLK_ENABLE();
        gpio.Pin  = B1_PIN;     /* B1 ya tiene pull-up en la tarjeta. */
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(B1_PORT, &gpio);
    }
    report_status(screen_init(), "oled (i2c1 pb6/pb7)");

    nrf_ok = nrf24_init();
    report_status(nrf_ok, "nrf24l01");
    if (nrf_ok) {
        link_init();    /* Transmisor en el canal 76, interrupción en PA4. */
        uart2_send_text("waiting for the car...\r\n");
    } else {
        uart2_send_text("check the nRF24 wiring (SPI2 PB13/PB14/PB15, CSN PB1, CE PB0, IRQ PA4)\r\n");
    }
    tick_init();        /* TIM10: turno de radio cada 10 ms y pantalla cada 50 ms. */
    (void)heartbeat_set_period(HB_SEARCHING_MS);
    uart2_start_rx();

    /* Si el estado inicial no es válido se pasa a ERROR */
    if (current_state >= NUM_STATES) {
        current_state = STATE_ERROR;
        state_entry_flag = 1U;
    }
}

/* main.c llama esta función dentro de while(1): cada llamada ejecuta un paso de la máquina de estados. */
void app_loop(void)
{
    switch (current_state) {
    case STATE_IDLE:
        current_event = get_next_event();

        /* Según el evento se pasa al estado que lo atiende */
        if (current_event == EV_UART_RX) {
            current_state = STATE_UART_RX;
            state_entry_flag = 1U;
        } else if (current_event == EV_UART_ERROR) {
            current_state = STATE_UART_ERROR;
            state_entry_flag = 1U;
        } else if (current_event == EV_RADIO) {
            current_state = STATE_RADIO;
            state_entry_flag = 1U;
        } else if (current_event == EV_LINK) {
            current_state = STATE_LINK;
            state_entry_flag = 1U;
        } else if (current_event == EV_DISPLAY) {
            current_state = STATE_DISPLAY;
            state_entry_flag = 1U;
        } else if (current_event == EV_UART_TX) {
            current_state = STATE_UART_TX;
            state_entry_flag = 1U;
        } else if (current_event == EV_BLINK) {
            current_state = STATE_BLINK;
            state_entry_flag = 1U;
        }
        break;

    case STATE_UART_RX:
        if (state_entry_flag) {
            uart_rx_process();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_UART_ERROR:
        if (state_entry_flag) {
            uart_report_errors();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_RADIO:
        if (state_entry_flag) {
            radio_task();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_LINK:
        if (state_entry_flag) {
            link_task();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_DISPLAY:
        if (state_entry_flag) {
            screen_task();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_UART_TX:
        if (state_entry_flag) {
            uart2_flush();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_BLINK:
        if (state_entry_flag) {
            heartbeat_toggle();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_ERROR:
    default:
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;
    }
}

/* Devuelve el siguiente evento pendiente. Orden de prioridad: datos recibidos, errores de UART,
   radio, envío al carro (10 ms), pantalla (50 ms), blinky y transmisión. */
static Event_t get_next_event(void)
{
    if (rx_block[rx_read_index].ready) {
        return EV_UART_RX;          /* La bandera se limpia al terminar de procesar el bloque. */
    }

    if ((rx_error_count != reported_errors) || (rx_pause_count != reported_pauses)) {
        return EV_UART_ERROR;
    }

    if (radio_flag == 1U) {
        radio_flag = 0U;
        return EV_RADIO;
    }

    if (link_flag == 1U) {
        link_flag = 0U;
        return EV_LINK;
    }

    if (display_flag == 1U) {
        display_flag = 0U;
        return EV_DISPLAY;
    }

    if (blink_flag == 1U) {
        blink_flag = 0U;
        return EV_BLINK;
    }

    /* La transmisión no usa bandera propia: hay evento si hay bytes en cola y el DMA quedó libre. */
    if ((!tx_busy) && (tx_fill_len > 0U)) {
        return EV_UART_TX;
    }

    return EV_NONE;
}

/* Estado RADIO: lo que respondió el carro se escribe tal cual en el monitor serial. */
static void radio_task(void)
{
    static uint8_t data[LINK_RX_MAX];
    uint16_t n = link_process(data);
    uint8_t ev;

    if (n > 0U) {
        uart2_send_bytes(data, n);
    }
    ev = link_event();
    if (ev == 1U) {
        uart2_send_text("\r\n[car connected]\r\n");
        (void)heartbeat_set_period(HB_CONNECTED_MS);
    } else if (ev == 2U) {
        uart2_send_text("\r\n[car not answering: check that it is on]\r\n");
        (void)heartbeat_set_period(HB_SEARCHING_MS);
    }
}

/* Estado LINK (cada 10 ms): un turno manda texto (o la consulta) y el siguiente el paquete de
   manejo con los joysticks recién leídos, así el carro recibe acelerador y dirección cada 20 ms. */
static void link_task(void)
{
    static bool drive_turn = false;

    drive_turn = !drive_turn;
    if (!drive_turn) {
        if (nrf_ok) {
            link_send();
        }
        return;
    }
    joystick_update();
    if (nrf_ok) {
        if (screen_menu_open()) {
            /* Con el menú abierto los joysticks mueven el cursor, no el carro. */
            link_send_drive(0, 0, 0U);
        } else {
            link_send_drive(joystick_throttle(), joystick_steer(), joystick_buttons());
        }
    }
    joystick_print();
}

/* B1 activa o apaga la impresión de los joysticks (se detecta el flanco al presionar). Sirve para
   ver los valores crudos, el centro y lo que se le manda al carro. */
static void joystick_print(void)
{
    static bool printing = false;
    static bool b1_was_down = false;
    static uint8_t count = 0U;
    bool b1_down = (HAL_GPIO_ReadPin(B1_PORT, B1_PIN) == GPIO_PIN_RESET);
    char msg[96];

    if (b1_down && !b1_was_down) {
        printing = !printing;
        uart2_send_text(printing ? "\r\n[joystick print on]\r\n" : "\r\n[joystick print off]\r\n");
    }
    b1_was_down = b1_down;

    count++;
    if (printing && (count >= JOY_PRINT_EVERY)) {
        count = 0U;
        (void)snprintf(msg, sizeof msg, "L x%4u y%4u  R x%4u y%4u | throttle %+4d steer %+4d sw %u%u\r\n",
                       joystick_raw(JOY_L_X), joystick_raw(JOY_L_Y),
                       joystick_raw(JOY_R_X), joystick_raw(JOY_R_Y),
                       (int)joystick_throttle(), (int)joystick_steer(),
                       (unsigned)((joystick_buttons() & 0x01U) != 0U),
                       (unsigned)((joystick_buttons() & 0x02U) != 0U));
        uart2_send_text(msg);
    }
}

/* Estado UART_RX: los bytes del bloque listo se pasan a la cola del radio. El eco de lo escrito
   lo hace el carro, así se ve en pantalla solo lo que realmente le llegó. */
static void uart_rx_process(void)
{
    bool restart_aux;

    link_queue(rx_block[rx_read_index].data, rx_block[rx_read_index].size);

    /* Protegemos este cambio breve para que la interrupción no reutilice el bloque a medias. */
    __disable_irq();
    rx_block[rx_read_index].ready = false;
    restart_aux = rx_paused;
    rx_paused = false;
    __enable_irq();

    if (restart_aux) {
        rx_dma_index = rx_read_index;
        uart2_start_rx();
    }
    /* Alternamos entre los dos buffers: 0, 1, 0, 1. */
    rx_read_index = (uint8_t)(1U - rx_read_index);
}

/* Estado UART_ERROR: los errores y pausas se cuentan en interrupciones y se muestran aquí. */
static void uart_report_errors(void)
{
    char msg[64];

    if (rx_error_count != reported_errors) {
        reported_errors = rx_error_count;
        (void)snprintf(msg, sizeof msg, "\r\n[uart error 0x%02lX, reception restarted]\r\n",
                       (unsigned long)rx_last_error);
        uart2_send_text(msg);
    }
    if (rx_pause_count != reported_pauses) {
        reported_pauses = rx_pause_count;
        uart2_send_text("\r\n[reception paused: both blocks busy, data lost]\r\n");
    }
}

/* Las siguientes funciones son llamadas por el hardware cuando ocurren eventos de UART o DMA. */

/* USART2 avisa aquí cuando detecta línea inactiva, recepción completa o un error. */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* DMA1 Stream5 informa que el buffer de recepción terminó o que ocurrió un error. */
void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* DMA1 Stream6 informa que la transmisión de una respuesta ya terminó. */
void DMA1_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* La HAL llama esta función durante la inicialización para preparar relojes, pines, DMA e interrupciones de USART2. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != USART2) {
        return;
    }

    /* Activamos todos los periféricos que participarán en la comunicación. */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* PA2 transmite y PA3 recibe; AF7 conecta ambos pines internamente a USART2.
       Sin AF7 seguirían siendo GPIO normales y USART2 no tendría acceso físico a ellos. */
    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Stream5 y canal4 corresponden a USART2_RX. DMA mantiene fija la dirección
       del registro UART y avanza una posición de memoria por cada byte recibido. */
    hdma_usart2_rx.Instance                 = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode                = DMA_NORMAL;
    hdma_usart2_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_usart2_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
        Error_Handler();
    }
    /* Vinculamos el DMA al manejador UART para que la HAL pueda usar ambos juntos. */
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

    /* Stream6 y canal4 corresponden a USART2_TX: la memoria avanza por el mensaje,
       mientras la dirección del registro de datos UART permanece fija. */
    hdma_usart2_tx.Instance                 = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode                = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;
    hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);

    /* Registramos en NVIC las interrupciones de los dos streams y de USART2. */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* La HAL ejecuta esta función al terminar un bloque por inactividad o por llenarse.
   IDLE permite procesar comandos cortos sin esperar a completar los 32 bytes. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((huart->Instance == USART2) &&
        (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) {
        uint8_t filled_index = rx_dma_index;
        uint8_t other_index = (uint8_t)(1U - filled_index);

        rx_block[filled_index].size = Size;
        rx_block[filled_index].ready = true;
        if (!rx_block[other_index].ready) {
            rx_dma_index = other_index;
            uart2_start_rx();
        } else {
            /* Si no hay buffer libre, se detiene temporalmente la recepción para no sobrescribir datos. */
            rx_paused = true;
            rx_pause_count++;
        }
    }
}

/* Al salir el último byte, liberamos el canal para poder transmitir la siguiente respuesta. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        tx_busy = false;
    }
}

/* Guarda el error reportado por UART/DMA y vuelve a iniciar la recepción cuando es posible. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_last_error = HAL_UART_GetError(huart);
        rx_error_count++;
        if (huart->gState == HAL_UART_STATE_READY) {
            tx_busy = false;
        }
        if (!rx_paused) {
            uart2_start_rx();
        }
    }
}

/* Funciones auxiliares usadas solamente por esta aplicación. */

/* Completa los parámetros de USART2: 115200 baudios, ocho bits, sin paridad y un bit de parada.
   Es el formato 115200 8N1, por lo que debe coincidir con el monitor serial. */
static void uart2_init(void)
{
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200U;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

/* Inicia DMA sobre el buffer libre. La recepción finaliza al llenarlo o cuando la línea queda inactiva.
   Se desactiva HT porque la aplicación trabaja con bloques completos, no con medias transferencias. */
static void uart2_start_rx(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_block[rx_dma_index].data,
                                     RX_BLOCK_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
}

/* Agrega datos a la cola de transmisión. Si no caben completos se descartan para no enviar mensajes cortados. */
static void uart2_send_bytes(const uint8_t *data, uint16_t length)
{
    if (length > (TX_BUF_SIZE - tx_fill_len)) {
        return;
    }
    memcpy(&tx_fill[tx_fill_len], data, length);
    tx_fill_len = (uint16_t)(tx_fill_len + length);
}

/* Convierte una cadena terminada en '\0' en bytes pendientes de transmisión. */
static void uart2_send_text(const char *text)
{
    uart2_send_bytes((const uint8_t *)text, (uint16_t)strlen(text));
}

/* Copia el mensaje a un buffer exclusivo de DMA y comienza a enviarlo cuando el canal queda disponible.
   La copia evita que el contenido cambie mientras DMA todavía lo está leyendo. */
static void uart2_flush(void)
{
    if ((!tx_busy) && (tx_fill_len > 0U)) {
        memcpy(tx_dma_buf, tx_fill, tx_fill_len);
        tx_busy = true;
        if (HAL_UART_Transmit_DMA(&huart2, tx_dma_buf, tx_fill_len) == HAL_OK) {
            tx_fill_len = 0U;
        } else {
            tx_busy = false;
        }
    }
}

/* Mensaje de arranque para saber si el radio respondió (igual que en el parcial). */
static void report_status(bool ok, const char *name)
{
    uart2_send_text(name);
    uart2_send_text(ok ? ": ok\r\n" : ": not found\r\n");
}
