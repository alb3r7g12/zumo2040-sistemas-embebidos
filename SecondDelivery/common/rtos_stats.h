// Medición de tiempos de ejecución para el análisis de eficiencia con FreeRTOS.
//
// Dos fuentes:
//   1. FreeRTOS (configGENERATE_RUN_TIME_STATS): tiempo que cada tarea ocupó su núcleo,
//      con el timer de 1 µs. Da el % de un núcleo que usó cada tarea (las IDLE son lo
//      que sobra), el uso total de cada núcleo y la pila mínima libre de cada tarea.
//   2. exec_time_t: cuánto tarda cada pasada del trabajo de una tarea (promedio y
//      máximo) y cada cuánto se ejecuta (periodo promedio y máximo).
//
// Líneas que imprime rtos_stats_report() (CSV, para pegarlas en el reporte):
//   T,tarea,nucleo,prioridad,cpu_%,pila_libre_palabras   (nucleo * = sin afinidad)
//   C,nucleo_N,uso_%,suma de las tareas fijas al núcleo N
//   E,trabajo,n,prom_us,max_us,periodo_prom_us,periodo_max_us
// Cada reporte cubre lo ocurrido desde el reporte anterior (o desde el arranque).
#ifndef RTOS_STATS_H
#define RTOS_STATS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const char *name;
    // Los escribe solo la tarea medida; el reporte solo los lee y pide reiniciar.
    uint32_t n, sum_us, max_us, period_max_us;
    uint32_t t0_us, first_us, last_start_us;
    volatile bool reset;
} exec_time_t;

#define EXEC_TIME(label) { .name = (label), .reset = true }

// Agrega e a los que imprime rtos_stats_report(). Llamarla antes de vTaskStartScheduler().
void exec_register(exec_time_t *e);

// Inicio y fin de una pasada del trabajo medido (desde la misma tarea).
void exec_begin(exec_time_t *e);
void exec_end(exec_time_t *e);

// Imprime las líneas T,... de todas las tareas y E,... de cada exec_time_t registrado,
// y reinicia los acumulados. emit recibe una línea ya terminada en '\n'; con NULL
// solo reinicia (para medir desde ese momento).
void rtos_stats_report(void (*emit)(const char *line));

#endif
