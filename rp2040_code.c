/* Kernel includes */
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <queue.h>

/* Library includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <pico/stdlib.h>
#include <hardware/uart.h>
#include <hardware/irq.h>
#include <hardware/adc.h>
#include <hardware/gpio.h>

/* ------------------------------------------------------------------ */
/* Configuración de hardware                                            */
/* ------------------------------------------------------------------ */
#define UART_ID      uart0
#define UART_TX_PIN  0
#define UART_RX_PIN  1
#define UART_BAUD    115200
#define UART_IRQ     UART0_IRQ
#define LED_PIN      25
#define ADC_TEMP_CH  4

/* ------------------------------------------------------------------ */
/* Buffers y cola RPC                                                   */
/* ------------------------------------------------------------------ */
#define RPC_MSG_LEN   64
#define RPC_Q_DEPTH   8

/* Buffer circular para ISR → tarea */
#define RX_BUF_SIZE  256
static volatile char     rxBuf[RX_BUF_SIZE];
static volatile uint16_t rxHead = 0;
static volatile uint16_t rxTail = 0;

typedef char rpc_msg_t[RPC_MSG_LEN];

static QueueHandle_t     rpcQueue;
static SemaphoreHandle_t uartTxMutex;
static volatile bool     ledOn = false;

/* ------------------------------------------------------------------ */
/* Prototipos                                                           */
/* ------------------------------------------------------------------ */
static void uartRxTask   (void *param);
static void rpcWorkerTask(void *param);
static void parseAndDispatch(char *msg);
static void serveTemp(const char *id, const char *func);
static void serveLed (const char *id, const char *func, const char *params);
static void servePi  (const char *id, const char *func, const char *params);
static double calcPi (uint32_t n, uint32_t start, uint32_t stop);
static float  readTemp(void);
static void   uartWriteLine(const char *line);
static void   onUartRxIRQ(void);

/* ------------------------------------------------------------------ */
/* ISR de recepción UART — alimenta el buffer circular                  */
/* ------------------------------------------------------------------ */
static void onUartRxIRQ(void) {
    while (uart_is_readable(UART_ID)) {
        char c = (char)uart_getc(UART_ID);
        uint16_t next = (rxHead + 1) % RX_BUF_SIZE;
        if (next != rxTail) {   /* Descartar si buffer lleno */
            rxBuf[rxHead] = c;
            rxHead = next;
        }
    }
}

/* ------------------------------------------------------------------ */
/* main                                                                 */
/* ------------------------------------------------------------------ */
void main(void) {
    stdio_init_all();

    /* UART0: GPIO0=TX, GPIO1=RX */
    uart_init(UART_ID, UART_BAUD);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    uart_set_hw_flow(UART_ID, false, false);
    uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(UART_ID, true);

    /* Habilitar IRQ de recepción UART */
    irq_set_exclusive_handler(UART_IRQ, onUartRxIRQ);
    irq_set_enabled(UART_IRQ, true);
    uart_set_irq_enables(UART_ID, true, false);  /* RX=true, TX=false */

    /* ADC: sensor de temperatura interno */
    adc_init();
    adc_set_temp_sensor_enabled(true);

    /* LED interno */
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 0);

    /* Objetos FreeRTOS */
    rpcQueue    = xQueueCreate(RPC_Q_DEPTH, sizeof(rpc_msg_t));
    uartTxMutex = xSemaphoreCreateMutex();

    /* uartRxTask: lee del buffer circular y mete RPCs a la cola */
    xTaskCreate(uartRxTask,    "uart_rx",  512, NULL, 2, NULL);

    /* Dos workers — FreeRTOS SMP los distribuye en ambos cores */
    xTaskCreate(rpcWorkerTask, "worker_0", 1024, NULL, 1, NULL);
    xTaskCreate(rpcWorkerTask, "worker_1", 1024, NULL, 1, NULL);

    vTaskStartScheduler();
    for(;;);
}

/* ------------------------------------------------------------------ */
/* uartRxTask                                                           */
/* Lee el buffer circular (llenado por ISR), acumula líneas y las      */
/* mete a la cola RPC.                                                  */
/* ------------------------------------------------------------------ */
static void uartRxTask(void *param) {
    char    line[RPC_MSG_LEN];
    uint8_t idx = 0;

    while (true) {
        /* Leer todos los bytes disponibles en el buffer circular */
        while (rxTail != rxHead) {
            char c = rxBuf[rxTail];
            rxTail = (rxTail + 1) % RX_BUF_SIZE;

            if (c == '\n' || c == '\r') {
                if (idx > 0) {
                    line[idx] = '\0';
                    xQueueSend(rpcQueue, line, 0);
                    idx = 0;
                }
            } else if (c >= 32 && c <= 126 && idx < RPC_MSG_LEN - 1) {
                line[idx++] = c;
            }
        }
        vTaskDelay(1);  /* 1ms — evita busy-loop y libera el core */
    }
}

/* ------------------------------------------------------------------ */
/* rpcWorkerTask                                                        */
/* Consume RPCs de la cola. Con 2 instancias y SMP, los dos cores      */
/* pueden procesar peticiones de pi en paralelo.                        */
/* ------------------------------------------------------------------ */
static void rpcWorkerTask(void *param) {
    rpc_msg_t msg;
    while (true) {
        if (xQueueReceive(rpcQueue, &msg, portMAX_DELAY) == pdTRUE) {
            parseAndDispatch(msg);
        }
    }
}

/* ------------------------------------------------------------------ */
/* parseAndDispatch — formato: "id:func:params"                        */
/* ------------------------------------------------------------------ */
static void parseAndDispatch(char *msg) {
    char *p1 = strchr(msg, ':');
    if (!p1) return;
    *p1 = '\0';
    const char *id   = msg;
    char       *rest = p1 + 1;

    char *p2 = strchr(rest, ':');
    const char *params = "";
    if (p2) {
        *p2    = '\0';
        params = p2 + 1;
    }
    const char *func = rest;

    if      (strcmp(func, "temp") == 0) serveTemp(id, func);
    else if (strcmp(func, "led")  == 0) serveLed (id, func, params);
    else if (strcmp(func, "pi")   == 0) servePi  (id, func, params);
}

/* ------------------------------------------------------------------ */
/* uartWriteLine — protegida con mutex para uso desde ambos cores      */
/* ------------------------------------------------------------------ */
static void uartWriteLine(const char *line) {
    xSemaphoreTake(uartTxMutex, portMAX_DELAY);
    uart_puts(UART_ID, line);
    xSemaphoreGive(uartTxMutex);
}

/* ------------------------------------------------------------------ */
/* readTemp — sensor interno RP2040                                    */
/* ------------------------------------------------------------------ */
static float readTemp(void) {
    adc_select_input(ADC_TEMP_CH);
    uint16_t raw     = adc_read();
    float    voltage = raw * (3.3f / (1 << 12));
    return 27.0f - (voltage - 0.706f) / 0.001721f;
}

/* ------------------------------------------------------------------ */
/* serveTemp                                                            */
/* ------------------------------------------------------------------ */
static void serveTemp(const char *id, const char *func) {
    float temp = readTemp();
    char  buf[64];
    snprintf(buf, sizeof(buf), "%s:%s:%.2f\n", id, func, temp);
    uartWriteLine(buf);
}

/* ------------------------------------------------------------------ */
/* serveLed                                                             */
/* ------------------------------------------------------------------ */
static void serveLed(const char *id, const char *func, const char *params) {
    if (params && *params != '\0') {
        ledOn = (params[0] == '1');
        gpio_put(LED_PIN, ledOn ? 1 : 0);
    }
    char buf[64];
    snprintf(buf, sizeof(buf), "%s:%s:%d\n", id, func, ledOn ? 1 : 0);
    uartWriteLine(buf);
}

/* ------------------------------------------------------------------ */
/* calcPi — método del rectángulo medio                                 */
/* ------------------------------------------------------------------ */
static double calcPi(uint32_t n, uint32_t start, uint32_t stop) {
    double sum = 0.0;
    double dx  = 1.0 / n;
    for (uint32_t i = start; i < stop; ++i) {
        double x = (i + 0.5) * dx;
        sum += 4.0 / (1.0 + x * x);
    }
    return dx * sum;
}

/* ------------------------------------------------------------------ */
/* servePi — params: "n,start,stop"                                    */
/* Parseo manual para evitar strtok (no reentrante en SMP)             */
/* ------------------------------------------------------------------ */
static void servePi(const char *id, const char *func, const char *params) {
    if (!params || *params == '\0') return;

    const char *p = params;
    char tmp[16];
    uint8_t ti;

    /* n */
    ti = 0;
    while (*p && *p != ',') tmp[ti++] = *p++;
    tmp[ti] = '\0';
    uint32_t n = (uint32_t)atoi(tmp);
    if (*p == ',') ++p;

    /* start */
    ti = 0;
    while (*p && *p != ',') tmp[ti++] = *p++;
    tmp[ti] = '\0';
    uint32_t start = (uint32_t)atoi(tmp);
    if (*p == ',') ++p;

    /* stop */
    ti = 0;
    while (*p) tmp[ti++] = *p++;
    tmp[ti] = '\0';
    uint32_t stop = (uint32_t)atoi(tmp);

    double result = calcPi(n, start, stop);

    char buf[64];
    snprintf(buf, sizeof(buf), "%s:%s:%.10f\n", id, func, result);
    uartWriteLine(buf);
}

/* ------------------------------------------------------------------ */
/* Hooks requeridos por FreeRTOSConfig.h                               */
/* ------------------------------------------------------------------ */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    panic("Stack overflow en tarea: %s\n", name);
}

void vApplicationTickHook(void) {
    /* Sin uso — requerido por configUSE_TICK_HOOK=1 */
}

void vApplicationMallocFailedHook(void) {
    panic("FreeRTOS: malloc failed\n");
}