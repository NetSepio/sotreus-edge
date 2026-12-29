/* Host stand-in for ESP-IDF's GPIO driver (tests only). */
#pragma once
#include <stdint.h>
#include "esp_err.h"
typedef enum {
    GPIO_NUM_0 = 0, GPIO_NUM_1, GPIO_NUM_8 = 8, GPIO_NUM_9, GPIO_NUM_10, GPIO_NUM_11, GPIO_NUM_12, GPIO_NUM_13,
    GPIO_NUM_14, GPIO_NUM_17 = 17, GPIO_NUM_18, GPIO_NUM_21 = 21, GPIO_NUM_35 = 35, GPIO_NUM_36, GPIO_NUM_37,
} gpio_num_t;
enum { GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2 };
enum { GPIO_PULLDOWN_ENABLE = 1 };
enum { GPIO_INTR_POSEDGE = 1 };
typedef struct {
    uint64_t pin_bit_mask;
    int mode, pull_up_en, pull_down_en, intr_type;
} gpio_config_t;
static inline esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return ESP_OK; }
static inline esp_err_t gpio_install_isr_service(int flags) { (void)flags; return ESP_OK; }
static inline esp_err_t gpio_isr_handler_add(gpio_num_t p, void (*fn)(void *), void *arg) { (void)p; (void)fn; (void)arg; return ESP_OK; }
esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level);
int gpio_get_level(gpio_num_t pin);
