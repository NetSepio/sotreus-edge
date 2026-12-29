/* Host stand-in for FreeRTOS tasks (tests only). */
#pragma once
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
void vTaskDelay(TickType_t ticks);
static inline void vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *woken) { (void)t; (void)woken; }
