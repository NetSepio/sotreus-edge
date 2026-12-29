/* Host stand-in for FreeRTOS (tests only), 1 ms ticks. */
#pragma once
#include <stdint.h>
typedef int BaseType_t;
typedef uint32_t TickType_t;
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portYIELD_FROM_ISR() ((void)0)
#define IRAM_ATTR
