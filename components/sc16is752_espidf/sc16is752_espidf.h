#pragma once
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct sc16is752 sc16is752_t;

typedef enum {
    SC16IS752_CH_A = 0,
    SC16IS752_CH_B = 1,
} sc16is752_channel_t;

typedef struct {
    spi_host_device_t host;
    gpio_num_t mosi;
    gpio_num_t miso;
    gpio_num_t sclk;
    gpio_num_t cs;
    int clock_speed_hz;     // e.g. 8*1000*1000
    int queue_size;         // default 4
    uint8_t spi_mode;       // default 0
    bool init_bus;          // init SPI bus if not already
} sc16is752_config_t;

// Lifecycle
esp_err_t sc16is752_create(const sc16is752_config_t *cfg, sc16is752_t **out);
void      sc16is752_destroy(sc16is752_t *dev);

// UART setup
esp_err_t sc16is752_begin(sc16is752_t *dev, sc16is752_channel_t ch, uint32_t baud, uint8_t data_bits /*6..8*/, uint8_t stop_bits /*1|2*/, uint8_t parity /*0:none,1:odd,2:even*/);

// I/O
esp_err_t sc16is752_available(sc16is752_t *dev, sc16is752_channel_t ch, int *out_count);
esp_err_t sc16is752_read_byte(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t *out_byte);
esp_err_t sc16is752_write_byte(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t byte);

// Ping/self-test
esp_err_t sc16is752_ping(sc16is752_t *dev);

// GPIO (SC16IS752 integrated GPIOs)
esp_err_t sc16is752_gpio_set_dir(sc16is752_t *dev, uint8_t pin, bool output);
esp_err_t sc16is752_gpio_write(sc16is752_t *dev, uint8_t pin, bool level);
esp_err_t sc16is752_gpio_read(sc16is752_t *dev, uint8_t pin, bool *level);

#ifdef __cplusplus
}
#endif