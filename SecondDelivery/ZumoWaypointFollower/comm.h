// Núcleo 1 del Zumo: comunicación, con tres tareas de FreeRTOS fijas a ese núcleo.
//
//   can      (prioridad 3): única dueña del MCP2515. Duerme hasta que la interrupción
//            INT la despierta (notificación de tarea) y toma la hora de llegada.
//   obstacle (prioridad 4): sensor de proximidad del frente cada 50 ms, intermitentes
//            y buzzer cada 10 ms (xTaskDelayUntil).
//   log      (prioridad 1): única que escribe al serial USB; duerme en su cola.
//
// Así ni la espera del SPI ni un printf lento pueden frenar la tarea control (núcleo 0,
// main.c). Las tareas se comunican con colas de FreeRTOS (xQueueSend / xQueueReceive,
// sin bloquear a quien envía):
//
//   can     --(cola de poses, con la hora de llegada)--> control
//   can     --(cola de WP_GOTO de la GUI)--------------> control
//   can     --(cola de WP_TONE del micrófono)-----------> control
//   control --(cola de telemetría: muestras y texto)----> log --> printf
//   control --(cola de frames CAN a enviar: WP_STATUS)--> can --> MCP2515
//
// Los LEDs RGB comparten SPI0 con el MCP2515, así que can y obstacle se turnan el SPI
// con un mutex (herencia de prioridad). Entre obstacle y control bastan banderas de un
// byte con un solo escritor (obstáculo: obstacle → control; alerta: control → obstacle).
#ifndef COMM_H
#define COMM_H

#include <stdbool.h>
#include <stdint.h>
#include "follower.h"
#include "lp_can.h"

typedef struct {
    pose_t pose;
    uint32_t t_us;   // llegada al MCP2515 (interrupción en INT), time_us_32()
} pose_msg_t;

// Una línea "L,..." del log de la vuelta (la formatea la tarea log).
typedef struct {
    uint32_t t_ms;
    pose_t pose;
    int8_t seg;
    float t, e_y, v_left, v_right;
} lap_sample_t;

// Crea las colas, el mutex del SPI y las tareas del núcleo 1. Llamarla antes de
// vTaskStartScheduler().
void comm_start(void);

// Toma la pose más reciente y descarta las anteriores que estuvieran en la cola
// (en una ráfaga de WiFi llegan 4-5 seguidas y solo importa la última).
// Devuelve false si no llegó ninguna desde la llamada anterior.
bool comm_take_pose(pose_msg_t *out);

// Poses que no se usaron porque llegó una más nueva antes de procesarlas.
uint32_t comm_replaced_poses(void);

// Último WP_GOTO de la GUI (1..14 = destino, 0 = alto); false si no llegó ninguno
// desde la llamada anterior.
bool comm_take_goto(uint8_t *waypoint);

// Último WP_TONE del micrófono (1 o 2); false si no llegó ninguno desde la llamada
// anterior.
bool comm_take_tone(uint8_t *tone);

// Manda WP_STATUS por CAN (lo envía la tarea can). Nunca bloquea: con la cola llena
// se descarta y se avisa por serial.
void comm_send_status(const wp_status_t *st);

// Obstáculo al frente (con histéresis, ver obstacle.h) y el último nivel medido.
bool comm_obstacle(void);
uint8_t comm_front_level(void);

// Prende o apaga los intermitentes y el buzzer (los maneja la tarea obstacle).
void comm_set_alert(bool on);

// Telemetría desde la tarea control. Nunca bloquea: si la cola está llena el mensaje se
// descarta y se cuenta (comm_dropped_logs).
void log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void log_sample(const lap_sample_t *s);
uint32_t comm_dropped_logs(void);

#endif
