/*
 * Continuous sampling of the logic inputs with DMA.
 *
 * Classic ESP32: I2S0 runs in its camera mode: on every pixel clock it stores the 16 data
 * inputs, and the DMA writes them to memory without the CPU. LEDC makes the
 * clock. The GPIO matrix connects the logic inputs to the data inputs, so bit n
 * of a sample is Dn. The descriptors form a circle, so sampling never stops;
 * the reader has to keep up, see dma_poll().
 *
 * The register setup follows Espressif's camera driver (esp32-camera, ll_cam.c)
 * and EUA/ESP32_LogicAnalyzer.
 *
 * ESP32-S31: the parallel input PARLIO, with the driver of ESP-IDF. It makes the
 * clock itself and needs no pin for it. The setup follows Espressif's example
 * peripherals/parlio/parlio_rx/logic_analyzer.
 */
#include "digital_dma.h"

#if DIGITAL_DMA
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/gpio_pins.h"
#include "soc/gpio_sig_map.h"
#if CONFIG_IDF_TARGET_ESP32
#include "driver/ledc.h"
#include "esp_private/periph_ctrl.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_rom_lldesc.h"
#include "hal/i2s_ll.h"
#include "soc/i2s_struct.h"
#else
#include "driver/parlio_rx.h"
#include "hal/parlio_periph.h"
#include "soc/parl_io_struct.h"
#endif
#include "dma_ring.h"

static const char *TAG = "dma";

static uint32_t *ring;
static int blocks;
static const int8_t *data_pins;
static bool swapped = true;
static int cur_period;
static int min_period = 1000;                   // ns, the fastest that passed the self test

static bool testing;                            // data input 15 belongs to the self test
static int64_t done, valid_from, last_poll_us;

#if CONFIG_IDF_TARGET_ESP32
// ---------------------------------------------------------------- hardware: I2S0
#define ADDR_MASK   0xfffff                     // the DMA registers hold 20 address bits
#define TEST_WRAP   0

static DMA_ATTR lldesc_t desc[DMA_MAX_BLOCKS];
static int clk_pin = -1;
static int next_block;                          // block the DMA is writing to

static bool hw_start(int period_ns)
{
    ledc_timer_config_t t = {
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_1_BIT,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = (uint32_t)((1000000000LL + period_ns / 2) / period_ns),
        .clk_cfg = LEDC_USE_APB_CLK,
    };
    if (ledc_timer_config(&t) != ESP_OK) return false;
    ledc_channel_config_t c = {
        .gpio_num = clk_pin,
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_1,
        .duty = 1,                              // 50 %
    };
    esp_gpio_revoke(BIT64(clk_pin));            // ours since the last start: no warning about it
    if (ledc_channel_config(&c) != ESP_OK) return false;
    gpio_input_enable(clk_pin);                 // the clock goes out to the pad and back in
    esp_rom_gpio_connect_in_signal(clk_pin, I2S0I_WS_IN_IDX, false);

    for (int i = 0; i < 16; i++) {
        esp_rom_gpio_connect_in_signal(data_pins[i] >= 0 ? data_pins[i] : GPIO_MATRIX_CONST_ZERO_INPUT,
                                       I2S0I_DATA_IN0_IDX + i, false);
    }
    // Sampling is enabled while these three are high
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2S0I_V_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2S0I_H_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2S0I_H_ENABLE_IDX, false);

    PERIPH_RCC_ATOMIC() {
        i2s_ll_enable_bus_clock(0, true);
        i2s_ll_reset_register(0);
    }
    I2S0.conf.val = 0;
    I2S0.conf.rx_slave_mod = 1;                 // clock from outside
    I2S0.conf2.val = 0;
    I2S0.conf2.lcd_en = 1;
    I2S0.conf2.camera_en = 1;
    I2S0.clkm_conf.val = 0;
    I2S0.clkm_conf.clkm_div_num = 2;
    I2S0.clkm_conf.clk_en = 1;
    I2S0.fifo_conf.val = 0;
    I2S0.fifo_conf.rx_data_num = 32;
    I2S0.fifo_conf.dscr_en = 1;                 // FIFO to DMA
    I2S0.fifo_conf.rx_fifo_mod = 1;             // two 16-bit samples per word
    I2S0.fifo_conf.rx_fifo_mod_force_en = 1;
    I2S0.conf_chan.val = 0;
    I2S0.conf_chan.rx_chan_mod = 1;
    I2S0.sample_rate_conf.rx_bits_mod = 0;
    I2S0.timing.val = 0;
    I2S0.timing.rx_dsync_sw = 1;

    I2S0.conf.rx_reset = 1;
    I2S0.conf.rx_reset = 0;
    I2S0.conf.rx_fifo_reset = 1;
    I2S0.conf.rx_fifo_reset = 0;
    I2S0.lc_conf.in_rst = 1;
    I2S0.lc_conf.in_rst = 0;
    I2S0.lc_conf.ahbm_fifo_rst = 1;
    I2S0.lc_conf.ahbm_fifo_rst = 0;
    I2S0.lc_conf.ahbm_rst = 1;
    I2S0.lc_conf.ahbm_rst = 0;

    for (int i = 0; i < blocks; i++) {
        memset(&desc[i], 0, sizeof(desc[i]));
        desc[i].size = desc[i].length = DMA_BLOCK * 2;
        desc[i].owner = 1;
        desc[i].buf = (uint8_t *)ring + i * DMA_BLOCK * 2;
        desc[i].qe.stqe_next = &desc[(i + 1) % blocks];
    }
    I2S0.int_ena.val = 0;                       // polled, no interrupts
    I2S0.int_clr.val = 0xffffffff;
    I2S0.rx_eof_num = DMA_BLOCK / 2;            // words: every block ends with an EOF
    I2S0.in_link.addr = (uint32_t)&desc[0] & ADDR_MASK;
    I2S0.in_link.start = 1;
    I2S0.conf.rx_start = 1;
    next_block = 0;
    return true;
}

static void hw_stop(void)
{
    I2S0.conf.rx_start = 0;
    I2S0.in_link.stop = 1;
    ledc_stop(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_1, 0);
}

// The block that was completed last, -1 if none yet
static int hw_last_block(void)
{
    if (!I2S0.int_raw.in_suc_eof) return -1;
    int i = (int)((I2S0.in_eof_des_addr & ADDR_MASK) - ((uint32_t)&desc[0] & ADDR_MASK)) / (int)sizeof(lldesc_t);
    return i >= 0 && i < blocks ? i : -1;
}

// Self test: a level on data input 15, made inside the chip
static void hw_test_level(int level)
{
    esp_rom_gpio_connect_in_signal(level ? GPIO_MATRIX_CONST_ONE_INPUT : GPIO_MATRIX_CONST_ZERO_INPUT,
                                   I2S0I_DATA_IN15_IDX, false);
}

static void hw_describe(char *s, size_t len)
{
    snprintf(s, len, "clock on GPIO%d, int 0x%x", clk_pin, (unsigned)I2S0.int_raw.val);
}

static void hw_give_up(void) { gpio_reset_pin(clk_pin); }

static bool hw_set_clock_pin(int attempt)
{
    // GPIO20 is not connected to a pin on most ESP32s, so nobody notices the clock there
    static const int8_t pins[] = { 20, 33 };
    if (attempt >= (int)sizeof(pins)) return false;
    if (clk_pin >= 0) gpio_reset_pin(clk_pin);
    clk_pin = pins[attempt];
    return true;
}

int64_t dma_poll(int64_t *oldest)
{
    const int64_t size = (int64_t)blocks * DMA_BLOCK;
    const int64_t now = esp_timer_get_time();
    const int last = hw_last_block();
    if (last >= 0) {
        const int next = (last + 1) % blocks;
        done += (int64_t)((next - next_block + blocks) % blocks) * DMA_BLOCK;
        next_block = next;
        if ((now - last_poll_us) * 1000 > (size - 2 * DMA_BLOCK) * cur_period) {
            // Not polled for so long that it may have gone round: start all over from here
            done += size;
            valid_from = done;
        }
        // The next block is being written, and the one after it may be soon
        if (done - size + 2 * DMA_BLOCK > valid_from) valid_from = done - size + 2 * DMA_BLOCK;
    }
    last_poll_us = now;
    *oldest = valid_from;
    return done;
}

#else
// ---------------------------------------------------------------- hardware: PARLIO
#define TEST_WRAP   1                           // the self tests include the end of the ring

static parlio_rx_unit_handle_t unit;
static parlio_rx_delimiter_handle_t delimiter;
static volatile uint32_t rx_bytes;              // counted by the interrupt, wraps around
static uint32_t seen_bytes;
static int64_t start_us;

// The DMA has filled a part of the ring, up to 4 kB
static bool IRAM_ATTR on_part(parlio_rx_unit_handle_t u, const parlio_rx_event_data_t *e, void *arg)
{
    rx_bytes += e->recv_bytes;
    return false;
}

// Self test: a level on data input 15, made inside the chip
static void hw_test_level(int level)
{
    esp_rom_gpio_connect_in_signal(level ? GPIO_MATRIX_CONST_ONE_INPUT : GPIO_MATRIX_CONST_ZERO_INPUT,
                                   soc_parlio_signals[0].rx_units[0].data_sigs[15], false);
}

static void hw_stop(void)
{
    if (unit) {
        if (delimiter) parlio_rx_soft_delimiter_start_stop(unit, delimiter, false);
        parlio_rx_unit_disable(unit);           // an error if it was not enabled yet, which is fine
        parlio_del_rx_unit(unit);
        unit = NULL;
    }
    if (delimiter) {
        parlio_del_rx_delimiter(delimiter);
        delimiter = NULL;
    }
}

// The driver waits for this bit without a time limit. So look first whether the hardware
// answers: an emulator without PARLIO does not, and the scope would hang.
static bool hw_answers(void)
{
    const int64_t until = esp_timer_get_time() + 1000;
    PARL_IO.reg_update.rx_reg_update = 1;
    while (PARL_IO.reg_update.rx_reg_update) {
        if (esp_timer_get_time() > until) return false;
    }
    return true;
}

// The clock is fixed when the unit is made, so there is a new one for every start
static bool hw_start(int period_ns)
{
    const size_t bytes = (size_t)blocks * DMA_BLOCK * 2;
    parlio_rx_unit_config_t c = {
        .trans_queue_depth = 1,
        .max_recv_size = bytes,
        .data_width = 16,
        // The divider goes up to 256: the 160 MHz PLL is too fast for the slow rates
        .clk_src = period_ns <= 1600 ? PARLIO_CLK_SRC_PLL_F160M : PARLIO_CLK_SRC_XTAL,
        .exp_clk_freq_hz = (uint32_t)((1000000000LL + period_ns / 2) / period_ns),
        .clk_in_gpio_num = -1,
        .clk_out_gpio_num = -1,
        .valid_gpio_num = -1,
    };
    for (int i = 0; i < 16; i++) c.data_gpio_nums[i] = data_pins[i];
    // The end-of-data event closes a DMA descriptor, so it has to be at the end of the ring
    const parlio_rx_soft_delimiter_config_t d = {
        .sample_edge = PARLIO_SAMPLE_EDGE_POS,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
        .eof_data_len = bytes,
    };
    const parlio_rx_event_callbacks_t cbs = { .on_partial_receive = on_part };
    if (parlio_new_rx_unit(&c, &unit) != ESP_OK) { unit = NULL; return false; }
    if (!hw_answers()) {
        ESP_LOGW(TAG, "PARLIO does not answer");
        parlio_del_rx_unit(unit);
        unit = NULL;
        return false;
    }
    if (testing) hw_test_level(0);
    rx_bytes = seen_bytes = 0;
    esp_err_t err = parlio_new_rx_soft_delimiter(&d, &delimiter);
    if (err == ESP_OK) err = parlio_rx_unit_register_event_callbacks(unit, &cbs, NULL);
    if (err == ESP_OK) err = parlio_rx_unit_enable(unit, true);
    if (err == ESP_OK) err = parlio_rx_soft_delimiter_start_stop(unit, delimiter, true);
    const parlio_receive_config_t r = { .delimiter = delimiter, .flags.partial_rx_en = true };  // endless
    start_us = esp_timer_get_time();
    if (err == ESP_OK) err = parlio_rx_unit_receive(unit, ring, bytes, &r);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PARLIO: %s", esp_err_to_name(err));
        hw_stop();
        return false;
    }
    return true;
}

static void hw_describe(char *s, size_t len)
{
    snprintf(s, len, "PARLIO, %u bytes", (unsigned)rx_bytes);
}

static void hw_give_up(void) { }
static bool hw_set_clock_pin(int attempt) { return attempt == 0; }     // needs none

// The interrupt tells what is complete. The time tells how far the DMA can be, and so
// what it may have overwritten: that also holds while interrupts are late or get lost.
// Both clocks come from the same crystal.
int64_t dma_poll(int64_t *oldest)
{
    const int64_t size = (int64_t)blocks * DMA_BLOCK;
    const uint32_t b = rx_bytes;
    const bool moved = b != seen_bytes;
    done += (b - seen_bytes) / 2;
    seen_bytes = b;
    last_poll_us = esp_timer_get_time();
    const int64_t reached = (last_poll_us - start_us) * 1000 / cur_period + 256;    // and a margin
    if (reached - size > valid_from) valid_from = reached - size;
    *oldest = valid_from;
    if (moved && unit && reached - done > 5 * DMA_BLOCK) {
        // Many interrupts were lost, the ring is hardly usable: the caller starts again
        dma_stop();
        *oldest = done + size;
    }
    return done;
}
#endif
// ---------------------------------------------------------------- end of hardware

int dma_period(void) { return cur_period; }
int dma_min_period(void) { return min_period; }
bool dma_swapped(void) { return swapped; }

bool dma_start(int period_ns)
{
    if (cur_period) dma_stop();
    done = valid_from = 0;
    if (!hw_start(period_ns)) return false;
    last_poll_us = esp_timer_get_time();        // after the setup, which takes a while itself
    cur_period = period_ns;
    return true;
}

void dma_stop(void)
{
    if (!cur_period) return;
    hw_stop();
    cur_period = 0;
}

int64_t dma_stop_poll(int64_t *oldest)
{
    hw_stop();                                  // nothing is overwritten from here on
    const int64_t n = dma_poll(oldest);
    cur_period = 0;
    return n;
}

// ---------------------------------------------------------------- self test
// Toggles one data input every 7 us at 1 MS/s. This shows whether samples arrive,
// at the right speed, and which half of a word comes first.
// Positions of the first 'max' edges. Returns the number of all edges.
static int find_edges(bool swap, int64_t from, int64_t to, int32_t *pos, int max)
{
    const uint32_t words = blocks * DMA_BLOCK / 2;
    uint16_t s[2];
    int n = 0;
    for (int64_t p = from; (p = ring_find_edge(ring, words, swap, p, to, 0x8000, 0x8000)) >= 0; p = (p | 1) + 1) {
        if (n < max) pos[n] = (int32_t)p;
        n++;
        if (p & 1) continue;
        ring_copy(ring, words, swap, p, s, 2);  // the odd position after it
        if ((s[0] ^ s[1]) & 0x8000) {
            if (n < max) pos[n] = (int32_t)p + 1;
            n++;
        }
    }
    return n;
}

static int count_edges(bool swap, int64_t from, int64_t to, int64_t *first, int64_t *last)
{
    int n = 0;
    int64_t p = from;
    *first = *last = 0;
    while ((p = ring_find_edge(ring, blocks * DMA_BLOCK / 2, swap, p, to, 0x8000, 0x8000)) >= 0) {
        // find_edge starts at an even position: look at the odd one after this hit too
        const int64_t q = p | 1;
        if (!n) *first = p;
        *last = p;
        n++;
        if (q != p) {
            uint16_t s[2];
            ring_copy(ring, blocks * DMA_BLOCK / 2, swap, p, s, 2);
            if ((s[0] ^ s[1]) & 0x8000) { n++; *last = q; }
        }
        p = q + 1;
    }
    return n;
}

static bool self_test(void)
{
    enum { TOGGLES = 200, STEP_US = 7 };
    const int64_t size = (int64_t)blocks * DMA_BLOCK;
    // With TEST_WRAP the middle edge is where the ring starts over
    const int64_t skip = TEST_WRAP ? size - TOGGLES * STEP_US / 2 : 0;
    int64_t oldest, got = 0;
    char hw[48];
    if (!dma_start(1000)) return false;
    const int64_t begin = last_poll_us;
    hw_test_level(0);
    vTaskDelay(pdMS_TO_TICKS(2));
    while (esp_timer_get_time() < begin + skip) {
        if (esp_timer_get_time() < begin + skip - 12000) vTaskDelay(1);
    }
    int64_t t_first = 0, t = 0;
    for (int i = 0; i < TOGGLES; i++) {
        t = esp_timer_get_time();
        hw_test_level((i & 1) == 0);
        if (i == 0) t_first = t;
        while (esp_timer_get_time() < t + STEP_US) { }
    }
    // until the last edge is in a complete block
    const int64_t wait = esp_timer_get_time() + 2 * DMA_BLOCK + 2000;
    while (esp_timer_get_time() < wait) vTaskDelay(1);
    got = dma_poll(&oldest);
    hw_describe(hw, sizeof(hw));
    dma_stop();

    int64_t f[2], l[2];
    const int64_t from = skip > 1000 ? skip - 1000 : 2;
    if (got > from + size) got = from + size;
    const int n0 = count_edges(false, from, got, &f[0], &l[0]), n1 = count_edges(true, from, got, &f[1], &l[1]);
    // In the wrong order, an edge inside a pair of samples looks like three
    const int d0 = abs(n0 - TOGGLES), d1 = abs(n1 - TOGGLES);
    swapped = d1 <= d0;
    const int best = swapped ? 1 : 0;
    const int span = (int)(l[best] - f[best]), want = (int)(t - t_first);
    const bool ok = (swapped ? d1 : d0) <= 4 && abs(span - want) <= want / 50 + 4;
    ESP_LOGI(TAG, "self test, %s: %s (%d samples, edges %d/%d of %d, %d us measured as %d)",
             hw, ok ? "ok" : "FAILED", (int)got, n0, n1, TOGGLES, want, span);
    return ok;
}

// The same at full speed, with the time of every edge. The ring lasts only 1 ms at 20 MS/s,
// so the CPU must not be interrupted for long.
static bool speed_test(int period_ns)
{
    enum { TOGGLES = 80, STEP_US = 7, AVG = 20 };
    const int64_t size = (int64_t)blocks * DMA_BLOCK;
    int32_t *t = malloc(2 * TOGGLES * sizeof(int32_t));
    if (!t) return false;
    int32_t *pos = t + TOGGLES;
    const int64_t skip = TEST_WRAP ? size - TOGGLES * STEP_US * 1000 / 2 / period_ns : 0;
    const int64_t from = skip > 1000 ? skip - 1000 : 2;
    bool ok = false;
    for (int attempt = 0; attempt < 3 && !ok; attempt++) {
        if (attempt) vTaskDelay(1);
        if (!dma_start(period_ns)) break;
        const int64_t begin = last_poll_us;
        hw_test_level(0);
        int64_t now, next = esp_timer_get_time() + skip * period_ns / 1000 + (TEST_WRAP ? 0 : 2 * DMA_BLOCK * period_ns / 1000 + 10);
        for (int i = 0; i < TOGGLES; i++) {
            while ((now = esp_timer_get_time()) < next) { }
            hw_test_level((i & 1) == 0);
            t[i] = (int32_t)(now - begin);
            next = now + STEP_US;
        }
        next = now + 3 * DMA_BLOCK * period_ns / 1000 + 10;
        while (esp_timer_get_time() < next) { }
        int64_t oldest;
        const int64_t got = dma_poll(&oldest);
        const int64_t took = esp_timer_get_time() - begin;
        dma_stop();
        // Interrupted so long that the start is overwritten: try again
        if (took * 1000 >= (from + size - 2 * DMA_BLOCK) * period_ns) {
            ESP_LOGI(TAG, "speed test %.0f MS/s: interrupted, took %d us", 1000.0f / period_ns, (int)took);
            continue;
        }

        const int n = find_edges(swapped, from, got, pos, TOGGLES);
        float drift = 0;
        if (n == TOGGLES) {
            // Lost samples make the last edges come too early
            for (int i = 0; i < AVG; i++) {
                const int j = TOGGLES - AVG + i;
                drift += (pos[j] - pos[i]) * (period_ns / 1000.0f) - (t[j] - t[i]);
            }
            drift /= AVG;
            ok = fabsf(drift) < 2;
        }
        ESP_LOGI(TAG, "speed test %.0f MS/s: %s (edges %d of %d, drift %.1f us)",
                 1000.0f / period_ns, ok ? "ok" : "FAILED", n, TOGGLES, drift);
    }
    free(t);
    return ok;
}

bool dma_init(uint32_t *buf, int samples, const int8_t pins[16])
{
    static int state = 0;                       // 1 = works, -1 = does not
    if (state) return state > 0;
    ring = buf;
    blocks = DMA_BLOCKS(samples);
    data_pins = pins;
    state = -1;
    testing = true;
#if !CONFIG_IDF_TARGET_ESP32
    esp_log_level_set("parlio", ESP_LOG_ERROR);  // no "precision loss" with every frame
#endif
    if (blocks < 4 || blocks > DMA_MAX_BLOCKS) return false;
    for (int i = 0; state < 0 && hw_set_clock_pin(i); i++) {
        if (self_test()) state = 1;
    }
    if (state > 0) {
        // How fast can it go without losing samples?
        static const int16_t periods[] = { DMA_MIN_NS, 100, 200, 500 };
        for (int i = 0; i < (int)(sizeof(periods) / sizeof(periods[0])); i++) {
            if (speed_test(periods[i])) { min_period = periods[i]; break; }
        }
        ESP_LOGI(TAG, "fastest sampling: %.0f MS/s", 1000.0f / min_period);
    }
    testing = false;
    if (state < 0) {
        hw_give_up();
        ESP_LOGW(TAG, "DMA sampling does not work here, the CPU samples instead");
    }
    return state > 0;
}
#endif
