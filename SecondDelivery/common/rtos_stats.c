#include "rtos_stats.h"
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"

#define MAX_TASKS 16
#define MAX_EXEC  8

static exec_time_t *exec[MAX_EXEC];
static int n_exec;

void exec_register(exec_time_t *e) {
    if (n_exec < MAX_EXEC) exec[n_exec++] = e;
}

void exec_begin(exec_time_t *e) {
    uint32_t now = time_us_32();
    if (e->reset) {
        e->reset = false;
        e->n = e->sum_us = e->max_us = e->period_max_us = 0;
        e->first_us = now;
    } else if (e->n && now - e->last_start_us > e->period_max_us) {
        e->period_max_us = now - e->last_start_us;
    }
    e->last_start_us = e->t0_us = now;
}

void exec_end(exec_time_t *e) {
    uint32_t d = time_us_32() - e->t0_us;
    e->n++;
    e->sum_us += d;
    if (d > e->max_us) e->max_us = d;
}

static char core_of(UBaseType_t mask) {
    if (mask == (1u << 0)) return '0';
    if (mask == (1u << 1)) return '1';
    return '*';   // sin afinidad: cualquiera de los dos
}

static void no_emit(const char *line) { (void)line; }

// Solo la llama una tarea a la vez (el estado del reporte anterior es estático).
void rtos_stats_report(void (*emit)(const char *line)) {
    if (!emit) emit = no_emit;
    static TaskStatus_t st[MAX_TASKS];
    static struct { UBaseType_t id; uint64_t run; } prev[MAX_TASKS];
    static int n_prev;
    static uint64_t prev_total;
    char line[96];

    configRUN_TIME_COUNTER_TYPE total;
    UBaseType_t n = uxTaskGetSystemState(st, MAX_TASKS, &total);
    uint64_t span = total - prev_total;
    float core_pct[2] = { 0.0f, 0.0f };
    emit("T,tarea,nucleo,prioridad,cpu_%,pila_libre_palabras\n");
    for (UBaseType_t i = 0; i < n; i++) {
        uint64_t before = 0;
        for (int j = 0; j < n_prev; j++)
            if (prev[j].id == st[i].xTaskNumber) before = prev[j].run;
        float pct = span ? 100.0f * (float)(st[i].ulRunTimeCounter - before) / (float)span : 0.0f;
        char core = core_of(st[i].uxCoreAffinityMask);
        if (core != '*') core_pct[core - '0'] += pct;
        snprintf(line, sizeof line, "T,%s,%c,%lu,%.2f,%lu\n", st[i].pcTaskName, core,
                 (unsigned long)st[i].uxCurrentPriority, pct,
                 (unsigned long)st[i].usStackHighWaterMark);
        emit(line);
    }
    // Uso de cada núcleo por las tareas fijas a él. Las tareas IDLE (una por núcleo) y
    // las que no tienen afinidad pueden correr en cualquiera y no se suman aquí.
    for (int c = 0; c < 2; c++) {
        snprintf(line, sizeof line, "C,nucleo_%d,uso_%%,%.2f\n", c, core_pct[c]);
        emit(line);
    }
    for (UBaseType_t i = 0; i < n; i++) {
        prev[i].id = st[i].xTaskNumber;
        prev[i].run = st[i].ulRunTimeCounter;
    }
    n_prev = (int)n;
    prev_total = total;

    emit("E,trabajo,n,prom_us,max_us,periodo_prom_us,periodo_max_us\n");
    for (int i = 0; i < n_exec; i++) {
        const exec_time_t *e = exec[i];
        uint32_t cnt = e->n;
        snprintf(line, sizeof line, "E,%s,%lu,%lu,%lu,%lu,%lu\n", e->name, (unsigned long)cnt,
                 (unsigned long)(cnt ? e->sum_us / cnt : 0), (unsigned long)e->max_us,
                 (unsigned long)(cnt > 1 ? (e->last_start_us - e->first_us) / (cnt - 1) : 0),
                 (unsigned long)e->period_max_us);
        emit(line);
        exec[i]->reset = true;
    }
}

// Ganchos de FreeRTOS (configCHECK_FOR_STACK_OVERFLOW y configUSE_MALLOC_FAILED_HOOK):
// detienen todo para que el error no pase desapercibido.
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task;
    panic("FreeRTOS: se desbordo la pila de la tarea %s", name);
}

void vApplicationMallocFailedHook(void) {
    panic("FreeRTOS: no alcanzo el heap (configTOTAL_HEAP_SIZE)");
}
