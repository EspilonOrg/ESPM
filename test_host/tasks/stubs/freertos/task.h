/* SPDX-License-Identifier: MIT */
/* Host model of freertos/task.h. Implemented in sim.c. */
#ifndef SIM_FREERTOS_TASK_H
#define SIM_FREERTOS_TASK_H

#include "FreeRTOS.h"

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, UBaseType_t prio, TaskHandle_t *out);
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char *name, uint32_t stack,
                                   void *arg, UBaseType_t prio, TaskHandle_t *out,
                                   BaseType_t core);
void       vTaskDelete(TaskHandle_t h);
void       vTaskSuspend(TaskHandle_t h);     /* NULL: the calling task */
void       vTaskDelay(TickType_t ticks);
TickType_t xTaskGetTickCount(void);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
TaskHandle_t xTaskGetCurrentTaskHandleForCore(BaseType_t core);   /* the task a core is running (ESP-IDF 5.3, idf_additions.h) */
char      *pcTaskGetName(TaskHandle_t h);    /* NULL: the calling task. Kept so the tree from before the "nvsns" group, which calls it, still links. */
void       vTaskSetThreadLocalStoragePointer(TaskHandle_t h, BaseType_t idx, void *v);
void      *pvTaskGetThreadLocalStoragePointer(TaskHandle_t h, BaseType_t idx);
BaseType_t xTaskNotifyGive(TaskHandle_t h);
uint32_t   ulTaskNotifyTake(BaseType_t clear, TickType_t wait);

typedef enum { eRunning = 0, eReady, eBlocked, eSuspended, eDeleted, eInvalid } eTaskState;
eTaskState  eTaskGetState(TaskHandle_t h);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t h);   /* NULL: the calling task. BYTES on the board (StackType_t is uint8_t) */

#endif
