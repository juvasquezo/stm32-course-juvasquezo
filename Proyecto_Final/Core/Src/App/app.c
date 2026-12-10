/* Aplicación principal organizada como máquina de estados, con la misma estructura de la Tarea 2:
   las interrupciones solo levantan banderas, get_next_event() revisa las banderas en orden de
   prioridad y la máquina de estados pasa al estado que atiende cada evento. Al terminar su acción,
   todos los estados vuelven a IDLE.

   La comunicación UART es la de la tarea 3 (recepción ping-pong con DMA y transmisión con DMA).

   INTERRUPCIONES (qué bandera levanta cada una)
   - TIM11 (250 ms, heartbeat.c) ......... blink_flag          -> EV_BLINK
   - TIM10 (10 ms, tick.c) ............... led_flag (20 ms)    -> EV_LED
                                           display_flag (200 ms) -> EV_DISPLAY
                                           rate_flag (1 s)     -> EV_RATE
   - USART2 IDLE / DMA1 Stream5 .......... rx_block[i].ready   -> EV_UART_RX
   - DMA1 Stream6 (fin de transmisión) ... tx_busy = false     -> permite EV_UART_TX
   - Errores de UART ..................... rx_error_count      -> EV_UART_ERROR
   - EXTI2 (INT del MPU, PD2, 1 kHz) ..... inicia la lectura I2C2 por DMA
   - DMA1 Stream2 (lectura del MPU) ...... guarda la muestra; capture_done_flag -> EV_CAPTURE_DONE
   - DMA2 Stream4 (fin de trama WS2812) .. libera el buffer de la tira

   MÁQUINA DE ESTADOS
     IDLE          : espera un evento sin bloquear (get_next_event)
     UART_RX       : procesa un bloque recibido y ejecuta los comandos completos (EV_UART_RX)
     UART_ERROR    : informa errores o pausas de la recepción (EV_UART_ERROR)
     CAPTURE_DONE  : avisa que terminó la captura de 512 muestras (EV_CAPTURE_DONE)
     LED_UPDATE    : calcula y envía el color de la tira (EV_LED)
     UART_TX       : arranca el DMA con las respuestas pendientes (EV_UART_TX)
     DUMP          : agrega más líneas del comando adump a la cola de transmisión (EV_DUMP)
     STREAM        : envía las muestras en vivo del comando astream (EV_STREAM)
     OLED_PAGE     : envía una página de la pantalla (EV_OLED_PAGE)
     DISPLAY_DRAW  : dibuja la pantalla en memoria (EV_DISPLAY, cada 200 ms) y lee el RTC cada 600 ms
     RATE          : mide la frecuencia real de muestreo del MPU (EV_RATE)
     BLINK         : invierte el LED de estado (EV_BLINK)
     ERROR         : estado inválido, se recupera hacia IDLE */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "stm32f4xx_hal.h"
#include "app.h"
#include "system.h"
#include "cmd_parser.h"
#include "commands.h"
#include "heartbeat.h"
#include "tick.h"
#include "mco.h"
#include "i2c_bus.h"
#include "rtc.h"
#include "mpu6050.h"
#include "ws2812.h"
#include "display.h"

#define RX_BLOCK_SIZE   32U     /* DMA termina la recepción al llenar estos 32 bytes o al detectar inactividad. */
#define TX_BUF_SIZE     2048U   /* Máximo de bytes que se agrupan antes de iniciar una transmisión DMA. */
#define REPLY_SIZE      1024U   /* La respuesta más larga es la del comando help. */
#define DUMP_LINE_MAX   32U     /* Tamaño de una línea "n,x,y,z" del comando adump. */
#define LINE_MAX_LEN    63U     /* Máxima cantidad de caracteres aceptados antes del terminador de cadena. */

typedef enum {
    STATE_IDLE,             /* Reposo: espera un evento sin bloquear */
    STATE_UART_RX,
    STATE_UART_ERROR,
    STATE_CAPTURE_DONE,
    STATE_LED_UPDATE,
    STATE_UART_TX,
    STATE_DUMP,
    STATE_STREAM,
    STATE_OLED_PAGE,
    STATE_DISPLAY_DRAW,
    STATE_RATE,
    STATE_BLINK,
    STATE_ERROR,            /* Estado inválido: se recupera hacia STATE_IDLE */
    NUM_STATES              /* Centinela: cantidad de estados, valida el rango */
} State_t;

typedef enum {
    EV_NONE,
    EV_UART_RX,
    EV_UART_ERROR,
    EV_CAPTURE_DONE,
    EV_LED,
    EV_UART_TX,
    EV_DUMP,
    EV_STREAM,
    EV_OLED_PAGE,
    EV_DISPLAY,
    EV_RATE,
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

static bool dump_active = false;            /* El comando adump está imprimiendo los datos. */
static uint16_t dump_index = 0U;            /* Siguiente muestra que se va a imprimir. */

static char line[LINE_MAX_LEN + 1U];
static uint16_t line_len = 0U;
static bool line_too_long = false;

static uint8_t state_entry_flag = 1U;       /* 1 mientras se entra a un estado nuevo */
static State_t current_state = STATE_IDLE;
static Event_t current_event = EV_NONE;

static Event_t get_next_event(void);
static void uart2_init(void);
static void uart2_start_rx(void);
static void uart2_send_bytes(const uint8_t *data, uint16_t length);
static void uart2_send_text(const char *text);
static void uart2_flush(void);
static uint16_t uart2_tx_free(void);
static void uart_rx_process(void);
static void uart_report_errors(void);
static void dump_lines(void);
static void stream_lines(void);
static void report_status(bool ok, const char *name);
static void line_add_byte(uint8_t new_byte);
static void line_execute(void);

/* Se ejecuta una vez al arrancar. Prepara UART, buses I2C, sensores, pantalla, tira LED y la base de tiempo. */
void app_init(void)
{
    /* La UART debe estar lista antes de escribir el mensaje inicial o configurar sus canales DMA. */
    uart2_init();
    uart2_send_text("\r\nTaller V exam: accelerometer + OLED + WS2812 (type help)\r\n");

    mco_init();                                /* MCO1 en PA8: PLL / 4 = 25 MHz. */
    i2c_bus_init();                            /* I2C1 a 100 kHz e I2C2 a 400 kHz. */
    report_status(rtc_init(), "rtc ds1307");
    report_status(display_init(), "oled sh1106");
    report_status(mpu6050_init(), "mpu6050");
    ws2812_init();                             /* La tira arranca en modo auto. */
    tick_init();                               /* TIM10: banderas de 20 ms, 200 ms y 1 s. */

    uart2_send_text("> ");
    uart2_start_rx();

    /* Si el estado inicial no es válido se pasa a ERROR */
    if (current_state >= NUM_STATES) {
        current_state = STATE_ERROR;
        state_entry_flag = 1U;
    }
}

/* Comando adump: deja lista la impresión, que se hace por partes en el estado DUMP. */
void app_dump_start(void)
{
    dump_index = 0U;
    dump_active = true;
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
        } else if (current_event == EV_CAPTURE_DONE) {
            current_state = STATE_CAPTURE_DONE;
            state_entry_flag = 1U;
        } else if (current_event == EV_LED) {
            current_state = STATE_LED_UPDATE;
            state_entry_flag = 1U;
        } else if (current_event == EV_UART_TX) {
            current_state = STATE_UART_TX;
            state_entry_flag = 1U;
        } else if (current_event == EV_DUMP) {
            current_state = STATE_DUMP;
            state_entry_flag = 1U;
        } else if (current_event == EV_STREAM) {
            current_state = STATE_STREAM;
            state_entry_flag = 1U;
        } else if (current_event == EV_OLED_PAGE) {
            current_state = STATE_OLED_PAGE;
            state_entry_flag = 1U;
        } else if (current_event == EV_DISPLAY) {
            current_state = STATE_DISPLAY_DRAW;
            state_entry_flag = 1U;
        } else if (current_event == EV_RATE) {
            current_state = STATE_RATE;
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

    case STATE_CAPTURE_DONE:
        if (state_entry_flag) {
            const mpu_analysis_t *an;
            char msg[96];

            /* Se analiza la captura (eje que más vibra y su frecuencia) y se informa. */
            mpu6050_analyze();
            an = mpu6050_get_analysis();
            (void)snprintf(msg, sizeof msg,
                           "\r\nacap: 512 samples ready, axis %c, freq %lu.%lu Hz, p-p %ld mg (type adump)\r\n> ",
                           an->axis, (unsigned long)(an->freq_x10 / 10U),
                           (unsigned long)(an->freq_x10 % 10U), (long)an->p2p_mg);
            uart2_send_text(msg);
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_LED_UPDATE:
        if (state_entry_flag) {
            ws2812_update();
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

    case STATE_DUMP:
        if (state_entry_flag) {
            dump_lines();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_STREAM:
        if (state_entry_flag) {
            stream_lines();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_OLED_PAGE:
        if (state_entry_flag) {
            display_send_page();
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_DISPLAY_DRAW:
        if (state_entry_flag) {
            static uint8_t draw_count = 0U;

            /* La pantalla se redibuja cada 200 ms, pero el RTC solo se lee cada 600 ms (1 de cada 3). */
            if ((draw_count % 3U) == 0U) {
                rtc_update();
            }
            draw_count++;
            display_draw();     /* Dibuja en memoria; las páginas se envían en OLED_PAGE. */
            state_entry_flag = 0U;
        }
        current_state = STATE_IDLE;
        state_entry_flag = 1U;
        break;

    case STATE_RATE:
        if (state_entry_flag) {
            mpu6050_rate_update();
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
   fin de captura, blinky, medición de frecuencia, tira LED, transmisión, adump,
   páginas de la OLED y pantalla. */
static Event_t get_next_event(void)
{
    if (rx_block[rx_read_index].ready) {
        return EV_UART_RX;          /* La bandera se limpia al terminar de procesar el bloque. */
    }

    if ((rx_error_count != reported_errors) || (rx_pause_count != reported_pauses)) {
        return EV_UART_ERROR;
    }

    if (capture_done_flag == 1U) {
        capture_done_flag = 0U;
        return EV_CAPTURE_DONE;
    }

    /* BLINK y RATE son muy cortos y deben atenderse a tiempo; van antes que la pantalla, que es
       lo más lento (cada página tarda unos 12 ms) y podría acaparar la máquina de estados. */
    if (blink_flag == 1U) {
        blink_flag = 0U;
        return EV_BLINK;
    }

    if (rate_flag == 1U) {
        rate_flag = 0U;
        return EV_RATE;
    }

    if (led_flag == 1U) {
        led_flag = 0U;
        return EV_LED;
    }

    /* La transmisión no usa bandera propia: hay evento si hay bytes en cola y el DMA quedó libre. */
    if ((!tx_busy) && (tx_fill_len > 0U)) {
        return EV_UART_TX;
    }

    /* adump continúa solo si queda al menos la mitad de la cola libre para otras respuestas. */
    if (dump_active && (uart2_tx_free() >= (TX_BUF_SIZE / 2U))) {
        return EV_DUMP;
    }

    /* Hay muestras en vivo esperando y espacio en la cola de transmisión. */
    if (mpu6050_stream_available() && (uart2_tx_free() >= (2U * DUMP_LINE_MAX))) {
        return EV_STREAM;
    }

    if (display_page_pending()) {
        return EV_OLED_PAGE;
    }

    if (display_flag == 1U) {
        display_flag = 0U;
        return EV_DISPLAY;
    }

    return EV_NONE;
}

/* Estado UART_RX: procesa byte a byte el bloque listo, fuera de la interrupción,
   para no retrasar la llegada de nuevos datos. */
static void uart_rx_process(void)
{
    bool restart_aux;

    for (uint16_t i = 0U; i < rx_block[rx_read_index].size; i++) {
        line_add_byte(rx_block[rx_read_index].data[i]);
    }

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

/* Bytes libres en la cola de transmisión. */
static uint16_t uart2_tx_free(void)
{
    return (uint16_t)(TX_BUF_SIZE - tx_fill_len);
}

/* Estado DUMP: imprime las muestras capturadas sin bloquear. Agrega líneas mientras quede
   la mitad de la cola libre; el DMA las envía y el evento EV_DUMP vuelve a aparecer. */
static void dump_lines(void)
{
    char text[DUMP_LINE_MAX];
    int16_t x, y, z;

    while (dump_active && (uart2_tx_free() >= (TX_BUF_SIZE / 2U))) {
        if (dump_index >= mpu6050_capture_count()) {
            dump_active = false;
            uart2_send_text("adump: end\r\n> ");
            break;
        }
        mpu6050_get_sample(dump_index, &x, &y, &z);
        (void)snprintf(text, sizeof text, "%u,%d,%d,%d\r\n", dump_index, x, y, z);
        uart2_send_text(text);
        dump_index++;
    }
}

/* Estado STREAM: pasa las muestras de la cola en vivo a la cola de transmisión mientras haya
   espacio. Formato: "mag" -> |a| en mg; "xyz" -> x,y,z en cuentas (16384 = 1 g). */
static void stream_lines(void)
{
    char text[DUMP_LINE_MAX];
    int16_t x, y, z;

    while ((uart2_tx_free() >= DUMP_LINE_MAX) && mpu6050_stream_pop(&x, &y, &z)) {
        if (mpu6050_stream_get() == STREAM_MAG) {
            float fx = (float)x, fy = (float)y, fz = (float)z;
            long mg = (long)((sqrtf((fx * fx) + (fy * fy) + (fz * fz)) * 1000.0f) / (float)MPU_LSB_PER_G);
            (void)snprintf(text, sizeof text, "%ld\r\n", mg);
        } else {
            (void)snprintf(text, sizeof text, "%d,%d,%d\r\n", x, y, z);
        }
        uart2_send_text(text);
    }
}

/* Mensaje de arranque para saber qué dispositivo respondió. */
static void report_status(bool ok, const char *name)
{
    uart2_send_text(name);
    uart2_send_text(ok ? ": ok\r\n" : ": not found\r\n");
}

/* Construye una línea de comando byte a byte y devuelve al monitor los caracteres escritos. */
static void line_add_byte(uint8_t new_byte)
{
    static uint8_t previous_byte = 0U;

    if ((new_byte == '\n') && (previous_byte == '\r')) {
        previous_byte = new_byte;
        return;
    }
    previous_byte = new_byte;

    if ((new_byte == '\r') || (new_byte == '\n')) {
        uart2_send_text("\r\n");
        line_execute();
        /* Durante adump el indicador "> " se escribe al terminar la impresión. */
        if (!dump_active) {
            uart2_send_text("> ");
        }
    } else if (line_len < LINE_MAX_LEN) {
        line[line_len] = (char)new_byte;
        line_len++;
        uart2_send_bytes(&new_byte, 1U);
    } else {
        /* Leemos hasta el final para mantener sincronía, pero la orden demasiado larga se rechazará. */
        line_too_long = true;
    }
}

/* Termina la cadena, separa las palabras y ejecuta el comando reconocido antes de limpiar la línea. */
static void line_execute(void)
{
    cmd_t cmd;
    static char reply[REPLY_SIZE];  /* static: no ocupa la pila en cada llamada. */

    if (line_too_long) {
        uart2_send_text("error: line too long\r\n");
    } else {
        line[line_len] = '\0';
        if (cmd_parse(line, &cmd)) {
            commands_execute(&cmd, reply, sizeof reply);
            uart2_send_text(reply);
            uart2_send_text("\r\n");
        }
    }
    line_len = 0U;
    line_too_long = false;
}
