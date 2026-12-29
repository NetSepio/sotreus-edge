/* Host stand-in for ESP-IDF's esp_log.h (tests only): silent, but still checks the formats. */
#pragma once
#include <stdio.h>
#define ESP_LOG_STUB(tag, ...) do { if (0) { printf("%s", tag); printf(__VA_ARGS__); } } while (0)
#define ESP_LOGE ESP_LOG_STUB
#define ESP_LOGW ESP_LOG_STUB
#define ESP_LOGI ESP_LOG_STUB
