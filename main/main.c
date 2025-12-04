#include "sc16is752_espidf.h"
#include "esp_log.h"

#define SPI_HOST_  SPI2_HOST
#define PIN_NUM_MISO 19
#define PIN_NUM_MOSI 23
#define PIN_NUM_SCLK 18
#define PIN_NUM_CS   5

static sc16is752_t *uart_bridge = NULL;

void app_main(void)
{
    sc16is752_config_t cfg = {
        .host = SPI_HOST_,
        .mosi = PIN_NUM_MOSI,
        .miso = PIN_NUM_MISO,
        .sclk = PIN_NUM_SCLK,
        .cs   = PIN_NUM_CS,
        .clock_speed_hz = 8 * 1000 * 1000,
        .queue_size = 4,
        .spi_mode = 0,
        .init_bus = true,
    };
    ESP_ERROR_CHECK(sc16is752_create(&cfg, &uart_bridge));
    ESP_ERROR_CHECK(sc16is752_begin(uart_bridge, SC16IS752_CH_A, 115200, 8, 1, 0));
    ESP_ERROR_CHECK(sc16is752_begin(uart_bridge, SC16IS752_CH_B, 38400, 8, 1, 0));
    ESP_ERROR_CHECK(sc16is752_ping(uart_bridge));

    // Write "Hi" if TX FIFO ready
    if (sc16is752_write_byte(uart_bridge, SC16IS752_CH_A, 'H') == ESP_OK) {
        (void)sc16is752_write_byte(uart_bridge, SC16IS752_CH_A, 'i');
    }

    static char rx_buf[128];
    size_t rx_len = 0;

    while (1) {
        int avail = 0;
        if (sc16is752_available(uart_bridge, SC16IS752_CH_A, &avail) == ESP_OK && avail > 0) {
            while (avail-- > 0) {
                uint8_t c;
                if (sc16is752_read_byte(uart_bridge, SC16IS752_CH_A, &c) != ESP_OK) break;
                char ch = (char)c;
                if (ch == '\r') continue;
                if (ch == '\n' || rx_len >= sizeof(rx_buf) - 1) {
                    rx_buf[rx_len] = '\0';
                    if (rx_len > 0) ESP_LOGI("app", "rxA: %s", rx_buf);
                    rx_len = 0;
                } else {
                    rx_buf[rx_len++] = ch;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}