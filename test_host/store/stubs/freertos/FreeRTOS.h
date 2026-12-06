/* SPDX-License-Identifier: MIT */
/* Host stub: just enough FreeRTOS for src/espm_registry.c to compile. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef void *TaskHandle_t;
typedef void *SemaphoreHandle_t;
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef void (*TaskFunction_t)(void *);
#define portNUM_PROCESSORS 2
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define pdPASS 1
#define pdTRUE 1
#define pdFALSE 0
#define pdFAIL pdFALSE
#define tskNO_AFFINITY (-1)
typedef struct { long opaque[16]; } StaticSemaphore_t;
/* portMUX_TYPE is a spinlock on the board; these binaries run one thread and enter none for real. */
typedef struct { int unused; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED  { 0 }
#define portENTER_CRITICAL(m)         ((void)(m))
#define portEXIT_CRITICAL(m)          ((void)(m))
