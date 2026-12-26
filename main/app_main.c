/*
MIT License

Copyright (c) 2020 Olof Astrand (Ebiroll)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include <string.h>
#include "board_power.h"
#include "fpga_la.h"
#include "usb_scpi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "soc/soc_caps.h"
#include "soc/gpio_reg.h"
#include "esp_rom_gpio.h"
#include "app-config.h"
#include "Header.h"
#include "analog.h"
#include "display.h"
#include "wifi_sta.h"
#include "siggen.h"
#include "scpi_server.h"
#include "ota_server.h"

#if defined(SUMP_ON_NETWORK) || defined(SUMP_OVER_UART)
#include "esp32_sump.h"
void sump_server_init(void);
#endif

static const char *TAG = "sigrok";

TaskHandle_t xTaskList[20];
uint8_t xtaskListCounter = 0;

void KillAllThreads(void)
{
    for (uint8_t i = 0; i < xtaskListCounter; i++) {
        if (xTaskList[i] != NULL) {
            vTaskDelete(xTaskList[i]);
        }
    }
}

#if UART_TEST_OUTPUT
// "sump UUU" 8N1 every ~72 ms, a recognisable test pattern. Its speed is set with :TEST:BAUD.
// The frames are bit-banged with the RMT peripheral rather than sent by a
// UART: the waveform is the same, and the emulator (esp-emu) models RMT
// output on the pad, while it carries UART1 data at the byte level only.
static volatile int test_baud = UART_TEST_BAUD;

void test_baud_set(int baud) { if (baud >= 300 && baud <= UART_TEST_MAX_BAUD) test_baud = baud; }
int test_baud_get(void) { return test_baud; }

// Fine steps for fast bits; slow ones would not fit in the 15 bits of a duration then
static uint32_t rmt_resolution(int baud) { return baud > 1000000 ? 80000000 : baud >= 9600 ? 10000000 : 1000000; }

static size_t uart_to_rmt(const char *msg, int baud, rmt_symbol_word_t *sym, size_t max)
{
    // Collect the line levels bit by bit, then merge runs into RMT symbols
    uint8_t bits[160];
    size_t nb = 0;
    for (const char *p = msg; *p && nb + 10 <= sizeof(bits); p++) {
        bits[nb++] = 0;                                  // start bit
        for (int b = 0; b < 8; b++) bits[nb++] = (*p >> b) & 1;
        bits[nb++] = 1;                                  // stop bit
    }
    const uint32_t res = rmt_resolution(baud);
    size_t ns = 0;
    int half = 0;
    for (size_t i = 0; i < nb && ns < max;) {
        size_t j = i;
        while (j < nb && bits[j] == bits[i]) j++;
        // From rounded edge times, so the error does not add up
        uint32_t dur = (uint32_t)(((uint64_t)j * res + baud / 2) / baud - ((uint64_t)i * res + baud / 2) / baud);
        if (half == 0) {
            sym[ns].level0 = bits[i];
            sym[ns].duration0 = dur;
            half = 1;
        } else {
            sym[ns].level1 = bits[i];
            sym[ns].duration1 = dur;
            ns++;
            half = 0;
        }
        i = j;
    }
    if (half) {                                          // pad the last symbol
        sym[ns].level1 = 1;
        sym[ns].duration1 = res / baud;
        ns++;
    }
    return ns;
}

static rmt_channel_handle_t tx;
static rmt_encoder_handle_t enc;

static void uart_test_open(int baud)
{
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = UART_OUTPUT_PIN,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = rmt_resolution(baud),
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = 2,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &tx));
    rmt_copy_encoder_config_t enc_cfg = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&enc_cfg, &enc));
    ESP_ERROR_CHECK(rmt_enable(tx));
#if CONFIG_BOARD_LILYGO_T_FPGA
    // The same signal on the wire to the FPGA
    gpio_set_direction(FPGA_TEST_PIN, GPIO_MODE_OUTPUT);
    esp_rom_gpio_connect_out_signal(FPGA_TEST_PIN, REG_GET_FIELD(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * UART_OUTPUT_PIN,
                                                                  GPIO_FUNC0_OUT_SEL), false, false);
#endif
}

static void uart_test_close(void)
{
    rmt_disable(tx);
    rmt_del_encoder(enc);
    rmt_del_channel(tx);
    logic_pin_restore(UART_OUTPUT_PIN);
#if CONFIG_BOARD_LILYGO_T_FPGA
    logic_pin_restore(FPGA_TEST_PIN);
#endif
}

static void uart_test_send(int baud)
{
    static rmt_symbol_word_t sym[80];
    static size_t ns;
    static int sym_baud;
    if (sym_baud != baud) ns = uart_to_rmt("sump UUU", baud, sym, 80);
    sym_baud = baud;
    rmt_transmit_config_t tcfg = { .loop_count = 0, .flags.eot_level = 1 };
    rmt_transmit(tx, enc, sym, ns * sizeof(sym[0]), &tcfg);
    rmt_tx_wait_all_done(tx, portMAX_DELAY);
}
#endif

#if PWM_TEST_OUTPUT
static void pwm_test_init(void)
{
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_TEST_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));
    ledc_channel_config_t ch = {
        .gpio_num = PULSE_PIN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 512,                        // 50 %
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}
#endif

// Both test signals can be switched off (:TEST:OUTPut OFF); their pins float then.
static volatile bool test_wanted = true;

void test_outputs_set(bool on) { test_wanted = on; }
bool test_outputs_get(void) { return test_wanted; }

static void test_task(void *arg)
{
    bool on = false;
#if UART_TEST_OUTPUT
    int baud = test_baud;
#endif
    for (;;) {
        if (test_wanted != on) {
            on = !on;
#if PWM_TEST_OUTPUT
            if (on) {
                pwm_test_init();
            } else {
                ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
                logic_pin_restore(PULSE_PIN);
            }
#endif
#if UART_TEST_OUTPUT
            if (on) uart_test_open(baud = test_baud); else uart_test_close();
#endif
            ESP_LOGI(TAG, "test signals %s", on ? "on" : "off");
        }
#if UART_TEST_OUTPUT
        if (on && baud != test_baud) {
            uart_test_close();
            uart_test_open(baud = test_baud);
            ESP_LOGI(TAG, "UART test signal: %d baud", baud);
        }
        if (on) uart_test_send(baud);
        const int busy = 80 * 1000 / baud;                  // ms for the 80 bits
        vTaskDelay(pdMS_TO_TICKS(busy < 62 ? 72 - busy : 10));
#else
        vTaskDelay(pdMS_TO_TICKS(72));
#endif
    }
}

void app_main(void)
{
#if USB_SCPI
    usb_console_init();
#endif
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    err = board_power_init();
#if CONFIG_BOARD_LILYGO_T_FPGA
    if (err == ESP_OK && fpga_la_init() == ESP_OK && fpga_la_self_test()) fpga_la_set_mode(FPGA_LA_ON);
#endif
    display_init();

    siggen_init();
    xTaskCreate(test_task, "test_out", 3072, NULL, 3, &xTaskList[xtaskListCounter++]);

    wifi_sta_start();

#ifdef OTA_RUN_SERVER
    xTaskCreate(&ota_server_task, "ota_server_task", 4096, NULL, 15, NULL);
#endif

#ifdef SCPI_ON_NETWORK
    // Power up in RUN like a real scope, so a client sees live data at once.
    start_sampling(false);
    scpi_server_init(NULL);
#if USB_SCPI
    usb_scpi_ready();
#endif
#endif
#if defined(SUMP_ON_NETWORK) || defined(SUMP_OVER_UART)
    sump_init();
#endif
#if defined(SUMP_ON_NETWORK) || defined(DEBUG_SUMP)
    sump_server_init();
#endif
#if defined(SUMP_OVER_UART)
    sump_uart();
#endif
}
