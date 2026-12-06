/* SPDX-License-Identifier: MIT */
/* Host model of freertos/semphr.h (mutexes only). Implemented in sim.c. */
#ifndef SIM_FREERTOS_SEMPHR_H
#define SIM_FREERTOS_SEMPHR_H

#include "FreeRTOS.h"

typedef void *SemaphoreHandle_t;

SemaphoreHandle_t xSemaphoreCreateMutex(void);
BaseType_t        xSemaphoreTake(SemaphoreHandle_t h, TickType_t wait);
BaseType_t        xSemaphoreGive(SemaphoreHandle_t h);
void              vSemaphoreDelete(SemaphoreHandle_t h);

#endif
