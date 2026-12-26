/*
 * Reads the logic analyzer in the FPGA of the LilyGO T-FPGA over SPI. The commands are
 * described in fpga/la.v. Four of the six wires between the chips are used.
 */
#include "fpga_la.h"
#include "app-config.h"

#if CONFIG_BOARD_LILYGO_T_FPGA
#include <string.h>
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "fpga";

#define SPI_HZ  (8 * 1000 * 1000)       // la.v allows 10 MHz
enum { CMD_CONFIG = 0x02, CMD_READ = 0x03, CMD_STATE = 0x05, CMD_START = 0x06, CMD_FORCE = 0x07, CMD_ID = 0x9F };

static spi_device_handle_t dev;
static bool present;                    // loaded, and passed the self test
static volatile fpga_la_mode_t mode = FPGA_LA_OFF;

static esp_err_t command(uint8_t cmd, const void *tx, size_t tx_len, void *rx, size_t rx_len)
{
    spi_transaction_t t = {
        .cmd = cmd, .length = 8 * tx_len, .tx_buffer = tx, .rxlength = 8 * rx_len, .rx_buffer = rx,
    };
    return spi_device_transmit(dev, &t);
}

static esp_err_t short_read(uint8_t cmd, void *out, size_t len)     // up to 4 bytes
{
    spi_transaction_t t = { .flags = SPI_TRANS_USE_RXDATA, .cmd = cmd, .rxlength = 8 * len };
    esp_err_t err = spi_device_transmit(dev, &t);
    memcpy(out, t.rx_data, len);
    return err;
}

esp_err_t fpga_la_init(void)
{
    if (!dev) {
        const spi_bus_config_t bus = {
            .sclk_io_num = FPGA_SCK_PIN, .mosi_io_num = FPGA_MOSI_PIN, .miso_io_num = FPGA_MISO_PIN,
            .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = FPGA_LA_SAMPLES,
        };
        const spi_device_interface_config_t dc = {
            .command_bits = 8, .mode = 0, .clock_speed_hz = SPI_HZ, .spics_io_num = FPGA_CS_PIN,
            .cs_ena_pretrans = 2, .cs_ena_posttrans = 2, .queue_size = 1, .flags = SPI_DEVICE_HALFDUPLEX,
        };
        esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
        if (err == ESP_OK) err = spi_bus_add_device(SPI2_HOST, &dc, &dev);
        if (err != ESP_OK) return err;
    }
    uint8_t id[4] = { 0 };
    esp_err_t err = short_read(CMD_ID, id, 4);
    if (err != ESP_OK) return err;
    if (id[0] != 'L' || id[1] != 'A' || id[2] != 2 || (1 << id[3]) != FPGA_LA_SAMPLES) {
        ESP_LOGW(TAG, "no logic analyzer (id %02x %02x %02x %02x): load fpga/build/la_top.fs, then reset",
                 id[0], id[1], id[2], id[3]);
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t fpga_la_start(const fpga_la_config_t *c)
{
    if (c->pretrigger < 1 || c->pretrigger > FPGA_LA_SAMPLES - 2) return ESP_ERR_INVALID_ARG;
    const uint8_t b[9] = { c->test | c->link << 1, c->divider >> 8, c->divider & 0xff, c->mask, c->value,
                           c->rise, c->fall, c->pretrigger >> 8, c->pretrigger & 0xff };
    esp_err_t err = command(CMD_CONFIG, b, sizeof b, NULL, 0);
    return err == ESP_OK ? command(CMD_START, NULL, 0, NULL, 0) : err;
}

esp_err_t fpga_la_force(void) { return command(CMD_FORCE, NULL, 0, NULL, 0); }

esp_err_t fpga_la_state(fpga_la_state_t *state)
{
    uint8_t s = 0;
    esp_err_t err = short_read(CMD_STATE, &s, 1);
    *state = (fpga_la_state_t)s;
    return err;
}

esp_err_t fpga_la_read(uint8_t *buf) { return command(CMD_READ, NULL, 0, buf, FPGA_LA_SAMPLES); }

static bool wait_done(int ms)
{
    fpga_la_state_t s;
    for (int64_t end = esp_timer_get_time() + ms * 1000; esp_timer_get_time() < end; ) {
        if (fpga_la_state(&s) == ESP_OK && s == FPGA_LA_DONE) return true;
    }
    return false;
}

// Records the counter of the FPGA with different settings and checks every sample
bool fpga_la_self_test(void)
{
    uint8_t *buf = heap_caps_malloc(FPGA_LA_SAMPLES, MALLOC_CAP_DMA);
    if (!buf) { ESP_LOGE(TAG, "self test: no memory"); return false; }
    const int runs = 20;
    int good = 0, wrong = 0, late = 0, bad_samples = 0;
    int64_t read_us = 0;
    for (int i = 0; i < runs; i++) {
        const fpga_la_config_t c = {
            .test = true, .divider = i % 4 == 3 ? i * 5 : 0, .mask = 0xff, .value = (uint8_t)(i * 37),
            .pretrigger = 1 + i * 862,
        };
        if (fpga_la_start(&c) != ESP_OK || !wait_done(200)) { late++; continue; }
        const int64_t t = esp_timer_get_time();
        if (fpga_la_read(buf) != ESP_OK) { late++; continue; }
        read_us += esp_timer_get_time() - t;
        int bad = 0;
        for (int k = 0; k < FPGA_LA_SAMPLES; k++) bad += buf[k] != (uint8_t)(c.value + k - c.pretrigger);
        if (bad && !wrong) {
            ESP_LOGW(TAG, "run %d: %d bad samples, starts %02x %02x %02x %02x, expected %02x", i, bad,
                     buf[0], buf[1], buf[2], buf[3], (uint8_t)(c.value - c.pretrigger));
        }
        bad_samples += bad;
        if (bad) wrong++; else good++;
        if (i % 10 == 9) vTaskDelay(1);
    }
    ESP_LOGI(TAG, "self test %s: %d of %d captures right, %d wrong (%d samples), %d not finished; reading takes %d us",
             good == runs ? "ok" : "FAILED", good, runs, wrong, bad_samples, late,
             good + wrong ? (int)(read_us / (good + wrong)) : 0);

    // The real inputs, triggered at once. Pulled down in the FPGA, so 00 with nothing connected
    const fpga_la_config_t in = { .pretrigger = 1 };
    if (fpga_la_start(&in) == ESP_OK && wait_done(200) && fpga_la_read(buf) == ESP_OK) {
        uint8_t high = 0, low = 0;
        for (int k = 0; k < FPGA_LA_SAMPLES; k++) { high |= buf[k]; low |= ~buf[k]; }
        ESP_LOGI(TAG, "inputs D0-D7 (P5): were high %02x, were low %02x", high, low);
    }
    heap_caps_free(buf);
    present = good == runs;
    return present;
}

bool fpga_la_set_mode(fpga_la_mode_t m)
{
    if (m != FPGA_LA_OFF && !present) return false;
    mode = m;
    return true;
}
fpga_la_mode_t fpga_la_get_mode(void) { return mode; }
#endif
