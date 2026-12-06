/* SPDX-License-Identifier: MIT */
#pragma once
#include "FreeRTOS.h"
TaskHandle_t xTaskGetCurrentTaskHandle(void);
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t core);
void vTaskDelay(TickType_t t);
void vTaskDelete(TaskHandle_t t);
void vTaskSuspend(TaskHandle_t t);
BaseType_t xTaskCreate(void (*fn)(void *), const char *n, uint32_t s, void *a, unsigned p, TaskHandle_t *h);
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *n, uint32_t s, void *a, unsigned p, TaskHandle_t *h, int core);
uint32_t ulTaskNotifyTake(BaseType_t c, TickType_t t);
BaseType_t xTaskNotifyGive(TaskHandle_t t);
TickType_t xTaskGetTickCount(void);
void vTaskSetThreadLocalStoragePointer(TaskHandle_t t, BaseType_t i, void *v);
void *pvTaskGetThreadLocalStoragePointer(TaskHandle_t t, BaseType_t i);
typedef enum { eRunning = 0, eReady, eBlocked, eSuspended, eDeleted, eInvalid } eTaskState;
eTaskState eTaskGetState(TaskHandle_t t);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t);
