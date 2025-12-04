#include "sc16is752_espidf.h"
#include "esp_check.h"
#include "esp_log.h"
#include <string.h>

#define TAG "sc16is752"

// Registers
#define REG_RHR      0x00
#define REG_THR      0x00
#define REG_IER      0x01
#define REG_FCR      0x02
#define REG_IIR      0x02
#define REG_LCR      0x03
#define REG_MCR      0x04
#define REG_LSR      0x05
#define REG_MSR      0x06
#define REG_SPR      0x07
#define REG_TXLVL    0x08
#define REG_RXLVL    0x09
#define REG_IODIR    0x0A
#define REG_IOSTATE  0x0B
#define REG_IOINTENA 0x0C
#define REG_IOCONTROL 0x0E
#define REG_EFCR     0x0F
#define REG_DLL      0x00
#define REG_DLH      0x01
#define REG_EFR      0x02
#define REG_TLR      0x07

// Crystal frequency for divisor calculation
#define XTAL_FREQ 1843200UL

struct sc16is752 {
    spi_device_handle_t spi;
    // small caches
};

static inline uint8_t addr_byte(sc16is752_channel_t ch, uint8_t reg, bool read)
{
    uint8_t a = (uint8_t)((reg << 3) | ((uint8_t)ch << 1));
    return read ? (uint8_t)(0x80 | a) : a;
}

static esp_err_t wr_reg(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { addr_byte(ch, reg, false), val };
    spi_transaction_t t = {0};
    t.length = 16;
    t.tx_buffer = tx;
    return spi_device_transmit(dev->spi, &t);
}

static esp_err_t rd_reg(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t reg, uint8_t *out)
{
    uint8_t tx[2] = { addr_byte(ch, reg, true), 0x00 };
    uint8_t rx[2] = {0};
    spi_transaction_t t = {0};
    t.length = 16;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    ESP_RETURN_ON_ERROR(spi_device_transmit(dev->spi, &t), TAG, "spi rd");
    *out = rx[1];
    return ESP_OK;
}

static esp_err_t set_fifo(sc16is752_t *dev, sc16is752_channel_t ch, bool enable)
{
    uint8_t fcr = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, ch, REG_FCR, &fcr), TAG, "fcr rd");
    fcr = enable ? (uint8_t)(fcr | 0x01) : (uint8_t)(fcr & ~0x01);
    return wr_reg(dev, ch, REG_FCR, fcr);
}

static esp_err_t set_line(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t data_bits, uint8_t stop_bits, uint8_t parity)
{
    uint8_t lcr = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, ch, REG_LCR, &lcr), TAG, "lcr rd");
    lcr &= 0xC0;

    switch (data_bits) {
        case 6: lcr |= 0x01; break;
        case 7: lcr |= 0x02; break;
        case 8: default: lcr |= 0x03; break;
    }
    if (stop_bits == 2) lcr |= 0x04;

    switch (parity) {
        case 1: lcr |= 0x08; break;      // odd
        case 2: lcr |= 0x18; break;      // even
        default: break;                  // none
    }
    return wr_reg(dev, ch, REG_LCR, lcr);
}

static esp_err_t set_baud(sc16is752_t *dev, sc16is752_channel_t ch, uint32_t baud)
{
    uint8_t mcr = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, ch, REG_MCR, &mcr), TAG, "mcr rd");
    uint8_t prescaler = ((mcr & 0x80) == 0) ? 1 : 4;
    uint16_t divisor = (uint16_t)((XTAL_FREQ / prescaler) / (baud * 16));

    uint8_t lcr = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, ch, REG_LCR, &lcr), TAG, "lcr rd");
    ESP_RETURN_ON_ERROR(wr_reg(dev, ch, REG_LCR, (uint8_t)(lcr | 0x80)), TAG, "dlab on");
    ESP_RETURN_ON_ERROR(wr_reg(dev, ch, REG_DLL, (uint8_t)divisor), TAG, "dll wr");
    ESP_RETURN_ON_ERROR(wr_reg(dev, ch, REG_DLH, (uint8_t)(divisor >> 8)), TAG, "dlh wr");
    return wr_reg(dev, ch, REG_LCR, (uint8_t)(lcr & ~0x80)); // DLAB off
}

static esp_err_t soft_reset(sc16is752_t *dev)
{
    uint8_t reg = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_A, REG_IOCONTROL, &reg), TAG, "ioc rd");
    reg |= 0x08;
    return wr_reg(dev, SC16IS752_CH_A, REG_IOCONTROL, reg);
}

esp_err_t sc16is752_create(const sc16is752_config_t *cfg, sc16is752_t **out)
{
    ESP_RETURN_ON_FALSE(cfg && out, ESP_ERR_INVALID_ARG, TAG, "bad arg");
    *out = NULL;

    if (cfg->init_bus) {
        spi_bus_config_t bus = {
            .mosi_io_num = cfg->mosi,
            .miso_io_num = cfg->miso,
            .sclk_io_num = cfg->sclk,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
        };
        esp_err_t r = spi_bus_initialize(cfg->host, &bus, SPI_DMA_CH_AUTO);
        if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) ESP_RETURN_ON_ERROR(r, TAG, "bus init");
    }

    sc16is752_t *dev = (sc16is752_t *)calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "oom");

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = cfg->clock_speed_hz > 0 ? cfg->clock_speed_hz : (8 * 1000 * 1000),
        .mode = cfg->spi_mode,
        .spics_io_num = cfg->cs,
        .queue_size = cfg->queue_size > 0 ? cfg->queue_size : 4,
    };
    esp_err_t r = spi_bus_add_device(cfg->host, &devcfg, &dev->spi);
    if (r != ESP_OK) { free(dev); ESP_RETURN_ON_ERROR(r, TAG, "add dev"); }

    ESP_RETURN_ON_ERROR(soft_reset(dev), TAG, "reset");
    *out = dev;
    return ESP_OK;
}

void sc16is752_destroy(sc16is752_t *dev)
{
    if (!dev) return;
    if (dev->spi) spi_bus_remove_device(dev->spi);
    free(dev);
}

esp_err_t sc16is752_begin(sc16is752_t *dev, sc16is752_channel_t ch, uint32_t baud, uint8_t data_bits, uint8_t stop_bits, uint8_t parity)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, TAG, "null dev");
    ESP_RETURN_ON_ERROR(set_fifo(dev, ch, true), TAG, "fifo");
    ESP_RETURN_ON_ERROR(set_baud(dev, ch, baud), TAG, "baud");
    return set_line(dev, ch, data_bits, stop_bits, parity);
}

esp_err_t sc16is752_available(sc16is752_t *dev, sc16is752_channel_t ch, int *out_count)
{
    ESP_RETURN_ON_FALSE(dev && out_count, ESP_ERR_INVALID_ARG, TAG, "bad arg");
    uint8_t lvl = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, ch, REG_RXLVL, &lvl), TAG, "rxlvl");
    *out_count = (int)lvl;
    return ESP_OK;
}

esp_err_t sc16is752_read_byte(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t *out_byte)
{
    ESP_RETURN_ON_FALSE(dev && out_byte, ESP_ERR_INVALID_ARG, TAG, "bad arg");
    return rd_reg(dev, ch, REG_RHR, out_byte);
}

esp_err_t sc16is752_write_byte(sc16is752_t *dev, sc16is752_channel_t ch, uint8_t byte)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, TAG, "null dev");
    uint8_t lsr = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, ch, REG_LSR, &lsr), TAG, "lsr");
    if ((lsr & 0x20) == 0) return ESP_ERR_INVALID_STATE; // THR not empty, caller should retry
    return wr_reg(dev, ch, REG_THR, byte);
}

esp_err_t sc16is752_ping(sc16is752_t *dev)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, TAG, "null dev");
    uint8_t r = 0;
    ESP_RETURN_ON_ERROR(wr_reg(dev, SC16IS752_CH_A, REG_SPR, 0x55), TAG, "sprA wr");
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_A, REG_SPR, &r), TAG, "sprA rd");
    if (r != 0x55) return ESP_ERR_INVALID_RESPONSE;
    ESP_RETURN_ON_ERROR(wr_reg(dev, SC16IS752_CH_A, REG_SPR, 0xAA), TAG, "sprA wr2");
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_A, REG_SPR, &r), TAG, "sprA rd2");
    if (r != 0xAA) return ESP_ERR_INVALID_RESPONSE;

    ESP_RETURN_ON_ERROR(wr_reg(dev, SC16IS752_CH_B, REG_SPR, 0x55), TAG, "sprB wr");
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_B, REG_SPR, &r), TAG, "sprB rd");
    if (r != 0x55) return ESP_ERR_INVALID_RESPONSE;
    ESP_RETURN_ON_ERROR(wr_reg(dev, SC16IS752_CH_B, REG_SPR, 0xAA), TAG, "sprB wr2");
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_B, REG_SPR, &r), TAG, "sprB rd2");
    if (r != 0xAA) return ESP_ERR_INVALID_RESPONSE;

    return ESP_OK;
}

// GPIO
esp_err_t sc16is752_gpio_set_dir(sc16is752_t *dev, uint8_t pin, bool output)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, TAG, "null dev");
    uint8_t dir = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_A, REG_IODIR, &dir), TAG, "iodir rd");
    if (output) dir |= (uint8_t)(1u << pin);
    else dir &= (uint8_t)~(1u << pin);
    return wr_reg(dev, SC16IS752_CH_A, REG_IODIR, dir);
}

esp_err_t sc16is752_gpio_write(sc16is752_t *dev, uint8_t pin, bool level)
{
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_INVALID_ARG, TAG, "null dev");
    uint8_t state = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_A, REG_IOSTATE, &state), TAG, "iostat rd");
    if (level) state |= (uint8_t)(1u << pin);
    else state &= (uint8_t)~(1u << pin);
    return wr_reg(dev, SC16IS752_CH_A, REG_IOSTATE, state);
}

esp_err_t sc16is752_gpio_read(sc16is752_t *dev, uint8_t pin, bool *level)
{
    ESP_RETURN_ON_FALSE(dev && level, ESP_ERR_INVALID_ARG, TAG, "bad arg");
    uint8_t state = 0;
    ESP_RETURN_ON_ERROR(rd_reg(dev, SC16IS752_CH_A, REG_IOSTATE, &state), TAG, "iostat rd");
    *level = ((state >> pin) & 0x1) != 0;
    return ESP_OK;
}