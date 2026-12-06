/* SPDX-License-Identifier: MIT */
/* Host model of FreeRTOS.h: only what src/espm_registry.c and src/espm_watchdog.c use. */
#ifndef SIM_FREERTOS_H
#define SIM_FREERTOS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef int32_t  BaseType_t;
typedef uint32_t UBaseType_t;
typedef uint32_t TickType_t;
typedef void    *TaskHandle_t;
typedef void   (*TaskFunction_t)(void *);

#define pdTRUE            1
#define pdFALSE           0
#define pdPASS            1
#define pdFAIL            0
#define portMAX_DELAY     0xFFFFFFFFu
#define tskNO_AFFINITY    ((BaseType_t)0x7FFFFFFF)

/* One tick is one millisecond in the model. */
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))

/* A variable, so one binary can model a single-core and a dual-core chip. */
extern int sim_cores;
#define portNUM_PROCESSORS (sim_cores)

/* portMUX_TYPE is a spinlock on the board. The model runs one thread, so entering one costs nothing; the lock order of the registry is read in the source. */
typedef struct { int sim_unused; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED  { 0 }
#define portENTER_CRITICAL(m)         ((void)(m))
#define portEXIT_CRITICAL(m)          ((void)(m))

#endif
