#include "comm.h"
#include <stdarg.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "mcp2515.h"
#include "lp_can.h"
#include "obstacle.h"
#include "rtos_stats.h"

#define POSE_QUEUE_LEN   8
#define LOG_QUEUE_LEN    32
#define GOTO_QUEUE_LEN   4
#define TONE_QUEUE_LEN   4
#define TX_QUEUE_LEN     4
#define LOG_TEXT_LEN     128
#define CHECK_PERIOD_MS  500    // revisión del MCP2515 y mensajes de estado
#define NO_POSE_MS       1000   // sin pose por más de esto: avisar y mostrar errores CAN
#define MAX_FRAMES       4      // por pasada: si MISO quedara en alto (módulo sin energía)
                                // READ STATUS diría siempre "hay mensaje"
#define ALERT_PERIOD_MS  10     // periodo de la tarea obstacle (intermitentes y buzzer)

// Tareas del núcleo 1. obstacle tiene la prioridad más alta para que nada alargue los
// pulsos IR de su medición (~7 ms cada OBST_PERIOD_MS); log la más baja: imprime solo
// cuando el núcleo 1 no tiene otra cosa que hacer.
#define PRIO_OBSTACLE    4
#define PRIO_CAN         3
#define PRIO_LOG         1
#define STACK_CAN        1024   // palabras de 4 bytes (printf de los errores CAN)
#define STACK_OBSTACLE   512
#define STACK_LOG        1024   // printf con floats
#define CORE1            (1u << 1)

typedef enum { LOG_TEXT, LOG_SAMPLE } log_kind_t;

typedef struct {
    log_kind_t kind;
    union {
        char text[LOG_TEXT_LEN];
        lap_sample_t sample;
    };
} log_msg_t;

static QueueHandle_t pose_q;   // tarea can -> tarea control
static QueueHandle_t log_q;    // tarea control -> tarea log
static QueueHandle_t goto_q;   // tarea can -> tarea control, uint8_t del WP_GOTO
static QueueHandle_t tone_q;   // tarea can -> tarea control, uint8_t del WP_TONE
static QueueHandle_t tx_q;     // tarea control -> tarea can, can_frame_t a enviar
// SPI0 lo usan dos tareas del núcleo 1: can (MCP2515) y obstacle (LEDs RGB). El mutex
// evita que una interrumpa a la otra a media transacción (con herencia de prioridad).
static SemaphoreHandle_t spi_mutex;
static TaskHandle_t can_task;

static exec_time_t et_can = EXEC_TIME("can"), et_obst = EXEC_TIME("obstaculo"),
                   et_log = EXEC_TIME("log");

// Cada contador lo escribe una sola tarea; las demás solo lo leen (lectura de 32 bits atómica).
static volatile uint32_t pose_overflow;   // escribe can
static uint32_t pose_replaced;            // escribe control
static uint32_t log_dropped;              // escribe control
// Obstáculo al frente: obstacle mide y avisa; control decide si frena y prende la
// alerta (solo durante un recorrido). Variables de un byte, un solo escritor.
static volatile uint8_t front_level;      // escribe obstacle
static volatile bool obstacle;            // escribe obstacle
static volatile bool alert_on;            // escribe control

// ---------------------------------------------------------------- núcleo 0 ----

bool comm_take_pose(pose_msg_t *out) {
    int n = 0;
    while (xQueueReceive(pose_q, out, 0) == pdTRUE) n++;
    if (n > 1) pose_replaced += n - 1;
    return n > 0;
}

uint32_t comm_replaced_poses(void) { return pose_replaced + pose_overflow; }

uint32_t comm_dropped_logs(void) { return log_dropped; }

bool comm_obstacle(void) { return obstacle; }

uint8_t comm_front_level(void) { return front_level; }

void comm_set_alert(bool on) { alert_on = on; }

bool comm_take_goto(uint8_t *waypoint) {
    bool got = false;
    while (xQueueReceive(goto_q, waypoint, 0) == pdTRUE) got = true;   // solo cuenta el último
    return got;
}

bool comm_take_tone(uint8_t *tone) {
    bool got = false;
    while (xQueueReceive(tone_q, tone, 0) == pdTRUE) got = true;   // solo cuenta el último
    return got;
}

void comm_send_status(const wp_status_t *st) {
    can_frame_t frame = wp_status_frame(st);
    if (xQueueSend(tx_q, &frame, 0) != pdTRUE) log_printf("# WP_STATUS descartado: cola CAN llena\n");
    else xTaskNotifyGive(can_task);               // despierta a can para enviarlo ya
}

static void log_push(const log_msg_t *m) {
    if (xQueueSend(log_q, m, 0) != pdTRUE) log_dropped++;
}

void log_printf(const char *fmt, ...) {
    log_msg_t m = { .kind = LOG_TEXT };
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(m.text, sizeof m.text, fmt, ap);
    va_end(ap);
    log_push(&m);
}

void log_sample(const lap_sample_t *s) {
    log_msg_t m = { .kind = LOG_SAMPLE, .sample = *s };
    log_push(&m);
}

// ---------------------------------------------------------------- núcleo 1 ----

static const mcp2515_pins_t PINS = MCP2515_PINS_ZUMO;

static void spi_lock(void) { xSemaphoreTake(spi_mutex, portMAX_DELAY); }
static void spi_unlock(void) { xSemaphoreGive(spi_mutex); }

// La interrupción solo anota la hora y despierta a la tarea can (notificación): el SPI
// se usa únicamente desde las tareas, así nunca hay dos accesos al MCP2515 a la vez.
static volatile uint32_t irq_t_us;
static void on_can_irq(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    irq_t_us = time_us_32();
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(can_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static void print_can_errors(void) {
    // CNF2 distingue un MCP2515 sano sin tráfico (0x90 y errores en 0) de un MISO
    // muerto (todo se lee 0x00).
    printf("# CAN: EFLG=0x%02X TEC=%u REC=%u CANSTAT=0x%02X CNF2=0x%02X (debe ser 0x90)\n",
           mcp2515_read_register(MCP2515_EFLG), mcp2515_read_register(MCP2515_TEC),
           mcp2515_read_register(MCP2515_REC), mcp2515_read_register(MCP2515_CANSTAT),
           mcp2515_read_register(MCP2515_CNF2));
}

static void push_pose(const pose_msg_t *m) {
    // Cola llena (control no ha leído): se tira la más vieja, nunca la nueva.
    if (xQueueSend(pose_q, m, 0) != pdTRUE) {
        pose_msg_t old;
        if (xQueueReceive(pose_q, &old, 0) == pdTRUE) pose_overflow++;
        xQueueSend(pose_q, m, 0);
    }
}

// Lee los mensajes pendientes; devuelve true si llegó al menos una pose.
static bool read_frames(void) {
    bool got = false;
    uint32_t now = time_us_32();
    // Si no hubo flanco reciente (p. ej. el mensaje ya estaba al habilitar la
    // interrupción) se usa la hora actual.
    uint32_t t = (now - irq_t_us < 50000u) ? irq_t_us : now;
    can_frame_t rx;
    for (int n = 0; n < MAX_FRAMES && mcp2515_read_message(&rx); n++) {
        pose_msg_t m = { .t_us = t };
        uint8_t b;
        if (lp_decode(&rx, &m.pose)) { push_pose(&m); got = true; }
        else if (wp_goto_decode(&rx, &b) && xQueueSend(goto_q, &b, 0) != pdTRUE)
            printf("# WP_GOTO %u descartado: cola llena\n", b);
        else if (wp_tone_decode(&rx, &b) && xQueueSend(tone_q, &b, 0) != pdTRUE)
            printf("# WP_TONE %u descartado: cola llena\n", b);
    }
    return got;
}

// Tarea can: dueña del MCP2515. Duerme hasta que la interrupción INT avisa que llegó
// un mensaje, control pide enviar un WP_STATUS o pasan CHECK_PERIOD_MS.
static void can_task_fn(void *arg) {
    (void)arg;
    // En la PCB el MCP2515 se alimenta de VSW: con el switch del Zumo en OFF no
    // responde, así que el arranque se reintenta cada CHECK_PERIOD_MS.
    spi_lock();
    bool can_ready = mcp2515_start();
    spi_unlock();
    if (!can_ready)
        printf("MCP2515 no responde: revisar switch del Zumo en ON (alimenta la PCB) y el header SPI\n");
    gpio_set_irq_enabled_with_callback(PINS.irq, GPIO_IRQ_EDGE_FALL, true, on_can_irq);

    uint32_t last_pose_ms = 0, last_check_ms = 0;
    while (true) {
        // Si INT sigue en bajo quedan mensajes (más de MAX_FRAMES o uno que llegó durante
        // la lectura, sin flanco nuevo): se vuelve a leer en el siguiente tick.
        bool pending = can_ready && !gpio_get(PINS.irq);
        ulTaskNotifyTake(pdTRUE, pending ? 1 : pdMS_TO_TICKS(CHECK_PERIOD_MS));
        exec_begin(&et_can);
        uint32_t now = to_ms_since_boot(get_absolute_time());
        spi_lock();
        if (can_ready && !gpio_get(PINS.irq) && read_frames()) last_pose_ms = now;

        if (now - last_check_ms >= CHECK_PERIOD_MS) {
            last_check_ms = now;
            if (!can_ready) {
                can_ready = mcp2515_start();
                printf(can_ready ? "MCP2515 listo\n" : "MCP2515 no responde: switch del Zumo en ON?\n");
            } else if (!mcp2515_in_normal_mode()) {
                // Un bajón en la alimentación del MCP2515 lo reinicia en modo
                // configuración: deja de recibir y de dar ACK. Se reconfigura.
                printf("# MCP2515 fuera de modo normal (CANSTAT=0x%02X): reconfigurando\n",
                       mcp2515_read_register(MCP2515_CANSTAT));
                can_ready = mcp2515_start();
            } else if (now - last_pose_ms > NO_POSE_MS) {
                printf("esperando LPdata por CAN (ID 0x%03X)...\n", LP_CAN_ID);
                print_can_errors();
            }
        }

        can_frame_t tx;
        while (xQueueReceive(tx_q, &tx, 0) == pdTRUE)
            if (!(can_ready && mcp2515_send_message(&tx)))
                printf("# CAN 0x%03lX sin ACK de la Pico\n", (unsigned long)tx.id);
        spi_unlock();
        exec_end(&et_can);
    }
}

// Tarea obstacle: cada ALERT_PERIOD_MS actualiza intermitentes y buzzer y, cada
// OBST_PERIOD_MS, mide el sensor del frente.
static void obstacle_task_fn(void *arg) {
    (void)arg;
    spi_lock();
    obstacle_init();                   // escribe los LEDs RGB por SPI0
    spi_unlock();
    TickType_t wake = xTaskGetTickCount();
    int ticks = 0;
    while (true) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (++ticks >= OBST_PERIOD_MS / ALERT_PERIOD_MS) {
            ticks = 0;
            exec_begin(&et_obst);
            front_level = obstacle_front_level();
            obstacle = obstacle_detect(front_level, now);
            exec_end(&et_obst);
        }
        spi_lock();
        obstacle_alert(alert_on, now);
        spi_unlock();
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(ALERT_PERIOD_MS));
    }
}

static void print_log(const log_msg_t *m) {
    if (m->kind == LOG_TEXT) { fputs(m->text, stdout); return; }
    const lap_sample_t *s = &m->sample;
    printf("L,%lu,%.3f,%.3f,%.1f,%d,%.2f,%.0f,%.3f,%.3f\n",
           (unsigned long)s->t_ms, s->pose.x, s->pose.y, s->pose.theta * 57.2958f,
           s->seg, s->t, s->e_y * 1000.0f, s->v_left, s->v_right);
}

// Tarea log: única que escribe la telemetría al serial USB; duerme hasta que llega
// un mensaje a la cola.
static void log_task_fn(void *arg) {
    (void)arg;
    log_msg_t m;
    while (true) {
        xQueueReceive(log_q, &m, portMAX_DELAY);
        exec_begin(&et_log);
        print_log(&m);
        exec_end(&et_log);
    }
}

void comm_start(void) {
    pose_q = xQueueCreate(POSE_QUEUE_LEN, sizeof(pose_msg_t));
    log_q = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_msg_t));
    goto_q = xQueueCreate(GOTO_QUEUE_LEN, sizeof(uint8_t));
    tone_q = xQueueCreate(TONE_QUEUE_LEN, sizeof(uint8_t));
    tx_q = xQueueCreate(TX_QUEUE_LEN, sizeof(can_frame_t));
    spi_mutex = xSemaphoreCreateMutex();
    mcp2515_init(PINS);
    exec_register(&et_can);
    exec_register(&et_obst);
    exec_register(&et_log);
    xTaskCreateAffinitySet(can_task_fn, "can", STACK_CAN, NULL, PRIO_CAN, CORE1, &can_task);
    xTaskCreateAffinitySet(obstacle_task_fn, "obstacle", STACK_OBSTACLE, NULL, PRIO_OBSTACLE, CORE1, NULL);
    xTaskCreateAffinitySet(log_task_fn, "log", STACK_LOG, NULL, PRIO_LOG, CORE1, NULL);
}
