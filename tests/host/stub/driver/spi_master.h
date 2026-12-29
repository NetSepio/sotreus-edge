/* Host stand-in for ESP-IDF's SPI master driver (tests only). */
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef void *spi_device_handle_t;
typedef struct { size_t length; const void *tx_buffer; void *rx_buffer; } spi_transaction_t;
typedef struct { int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num, max_transfer_sz; } spi_bus_config_t;
typedef struct { int clock_speed_hz, mode, spics_io_num, queue_size; } spi_device_interface_config_t;
enum { SPI2_HOST = 1, SPI_DMA_CH_AUTO = 3 };
static inline esp_err_t spi_bus_initialize(int h, const spi_bus_config_t *c, int dma) { (void)h; (void)c; (void)dma; return ESP_OK; }
static inline esp_err_t spi_bus_add_device(int h, const spi_device_interface_config_t *c, spi_device_handle_t *out) { (void)h; (void)c; *out = NULL; return ESP_OK; }
esp_err_t spi_device_polling_transmit(spi_device_handle_t dev, spi_transaction_t *t);
