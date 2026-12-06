/* SPDX-License-Identifier: MIT */
#pragma once
#include "FreeRTOS.h"
typedef void *QueueHandle_t;
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t t);
