/* SPDX-License-Identifier: MIT */
#pragma once
#include "FreeRTOS.h"
SemaphoreHandle_t xSemaphoreCreateMutex(void);
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t t);
BaseType_t xSemaphoreGive(SemaphoreHandle_t s);
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf);
SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t *buf);
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t s, BaseType_t *hp);
