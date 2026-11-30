// Configuración de FreeRTOS SMP para las dos placas (Zumo 2040 = RP2040 y
// Pico 2 W = RP2350). Basada en pico-examples/freertos/FreeRTOSConfig_examples_common.h.
//
// Un solo kernel corre en los dos núcleos (SMP). Cada tarea se fija a un núcleo con
// xTaskCreateAffinitySet, así el reparto es el mismo que antes con multicore_launch_core1
// (ver "Reparto entre núcleos" en ../README.md).
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

// ---- Planificador ----
#define configUSE_PREEMPTION                    1
#define configUSE_TICKLESS_IDLE                 0
#define configUSE_IDLE_HOOK                     0
#define configUSE_PASSIVE_IDLE_HOOK             0
#define configUSE_TICK_HOOK                     0
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )   // tick de 1 ms
#define configMAX_PRIORITIES                    8
#define configMINIMAL_STACK_SIZE                ( configSTACK_DEPTH_TYPE ) 256
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TIME_SLICING                  1
#define configSTACK_DEPTH_TYPE                  uint32_t

// ---- SMP: dos núcleos, una tarea fija a cada núcleo ----
#define configNUMBER_OF_CORES                   2
#define configTICK_CORE                         0
#define configRUN_MULTIPLE_PRIORITIES           1
#define configUSE_CORE_AFFINITY                 1

// ---- Sincronización ----
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1   // lwIP y async_context (Pico 2 W)
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_TASK_NOTIFICATIONS            1
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_QUEUE_SETS                    0
// Timers: los usan la integración con el Pico SDK (configSUPPORT_PICO_SYNC_INTEROP) y
// el async_context del WiFi (Pico 2 W).
#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               ( configMAX_PRIORITIES - 1 )
#define configTIMER_SERVICE_TASK_CORE_AFFINITY  ( 1u << 0 )   // el núcleo 1 queda para CAN
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            1024

// ---- Memoria ----
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configTOTAL_HEAP_SIZE                   ( 64 * 1024 )   // heap_4
#define configAPPLICATION_ALLOCATED_HEAP        0
#define configCHECK_FOR_STACK_OVERFLOW          2   // vApplicationStackOverflowHook en rtos_stats.c
#define configUSE_MALLOC_FAILED_HOOK            1   // vApplicationMallocFailedHook en rtos_stats.c
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 5   // lwIP los usa
#define configUSE_NEWLIB_REENTRANT              0
#define configENABLE_BACKWARD_COMPATIBILITY     1
#define configMESSAGE_BUFFER_LENGTH_TYPE        size_t

// ---- Medición de tiempos (análisis de eficiencia, ver rtos_stats.h) ----
// El contador de tiempo de ejecución por tarea es el timer del sistema en µs.
#define configGENERATE_RUN_TIME_STATS           1
#define configRUN_TIME_COUNTER_TYPE             uint64_t
#define configUSE_TRACE_FACILITY                1   // uxTaskGetSystemState
#define configUSE_STATS_FORMATTING_FUNCTIONS    0
#ifndef __ASSEMBLER__
#include <stdint.h>
extern uint64_t time_us_64(void);
#endif
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()
#define portGET_RUN_TIME_COUNTER_VALUE()        time_us_64()

// ---- Integración con el Pico SDK ----
// sleep_ms() desde una tarea cede el núcleo (vTaskDelay) si espera 2 ticks o más; las
// esperas cortas (sleep_us del sensor de obstáculos, 1 ms del MCP2515) siguen activas.
#define configSUPPORT_PICO_SYNC_INTEROP         1
#define configSUPPORT_PICO_TIME_INTEROP         1

// ---- Específico del RP2350 (Cortex-M33 de la Pico 2 W) ----
#define configENABLE_MPU                        0
#define configENABLE_FPU                        1
#define configENABLE_TRUSTZONE                  0
#define configRUN_FREERTOS_SECURE_ONLY          1
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    16

#include <assert.h>
#define configASSERT(x)                         assert(x)

// ---- Funciones de la API que se incluyen ----
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTimerPendFunctionCall          1
#define INCLUDE_xTaskAbortDelay                 1
#define INCLUDE_xTaskGetHandle                  1
#define INCLUDE_xTaskResumeFromISR              1
#define INCLUDE_xQueueGetMutexHolder            1

#endif
