/*
 * Software sampler and trigger for the Rigol emulation.
 *
 * One task samples CH1/CH2 (ADC one-shot) and 16 logic inputs (GPIO input
 * registers) on a fixed time grid given by the timebase: 100 samples per
 * division, i.e. sample period = time scale / 100.
 *
 * Capture works like a real scope: samples go into a ring buffer while the
 * trigger is armed. Once the pre-trigger part is filled, an edge on the
 * trigger source (CH1, CH2 or D0..D15, with hysteresis for the analog
 * channels) fixes the trigger point; the post-trigger part is then filled and
 * the ring is published so the trigger sits at the screen centre, shifted by
 * the timebase offset. AUTO sweep forces a capture when no edge comes, NORMAL
 * waits, SINGLE captures once and stops.
 *
 * When neither CH1 nor CH2 is needed, fast time scales don't sample here:
 * - classic ESP32 and ESP32-S31: capture_dma(). The hardware samples without a break into a ring
 *   buffer (digital_dma.c), the trigger is searched for in what it has written.
 * - ESP32-S3, or when the DMA does not work: capture_fast(), a loop in IRAM that
 *   reads the GPIO input register on a grid of CPU cycles.
 *
 * Portable between ESP32, ESP32-S3 and ESP32-S31 (IDF >= 5.x).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "analog.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_cpu.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include <math.h>
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#include "soc/soc_caps.h"
#include "hal/adc_ll.h"
#include "hal/adc_hal_common.h"
#include "app-config.h"
#if CONFIG_BOARD_LILYGO_T_FPGA
#include "fpga_la.h"
#endif
#if DIGITAL_DMA
#include "digital_dma.h"
#include "dma_ring.h"
#endif

static const char *TAG = "sampler";

static const int8_t logic_pins[16] = LOGIC_PINS;

#if SOC_ADC_ATTEN_NUM > 1
#define CH_ATTEN ADC_ATTEN_DB_12       // ~0-3.1 V
#else
#define CH_ATTEN ADC_ATTEN_DB_0        // ESP32-S31: single input range, 0-2 V
#endif
#define ADC_FULL_SCALE ((1 << ADC_LL_RTC_MAX_BITWIDTH) - 1)

// ---------------------------------------------------------------- settings
float ch1_scale_value = 0.5f;           // V/div
float ch1_offset_value = -1.65f;        // V
float ch2_scale_value = 0.5f;
float ch2_offset_value = -1.65f;

static volatile bool ch_on[2] = { true, true };
static volatile bool ch_inv[2] = { false, false };

static volatile int trig_src = TRIG_SRC_CH1;
static volatile TrigType_t trig_slope = Pos;
static volatile float trig_level_v = 1.65f;
static volatile sweep_t sweep = SWEEP_AUTO;
static volatile float time_offset_s = 0.0f;
static volatile bool force_trig = false;
static volatile float holdoff_s = 0.0f;         // no new trigger for this long after a trigger
static int64_t holdoff_until = 0;               // us
static volatile uint32_t cfg_gen = 0;           // bumped by every setting that changes a capture

static int maxSamples = 1400;
static int64_t sample_period_ns = 100000;          // 10 ms/div default

// ---------------------------------------------------------------- buffers
// Ring buffers written while capturing
static union {
    int16_t  mv[2][NUM_SAMPLES];
    uint32_t raw[NUM_SAMPLES];                  // capture_fast(): GPIO input register
                                                // capture_dma(): 2 * NUM_SAMPLES logic samples
} ring __attribute__((aligned(64)));
#define ring_mv ring.mv
static uint16_t digital_buf[2][NUM_SAMPLES];
static uint16_t *ring_dig = digital_buf[0];    // being filled; capture_dma() swaps the two
// Published capture, read by SCPI and the display
static uint8_t  analog_bytes[2][NUM_SAMPLES];  // Rigol byte format, 127 = centre
static uint16_t *digital_in_values = digital_buf[1];
static volatile int last_samples = 0;
static int64_t pub_period_ns = 100000;
static int pub_pre = 0;                        // samples before the trigger
static float pub_rate = 0;                     // samples/s that were really taken
static SemaphoreHandle_t pub_mutex;            // held while a capture is published or sent

static volatile TrigState_t g_trig_state = Stopped;
static volatile bool stop_aq = false;
static volatile bool single_shot = false;
static TaskHandle_t sample_task = NULL;
static volatile uint32_t capture_count = 0;
static volatile float achieved_rate = 0;        // real ADC reads per second, last capture

// ---------------------------------------------------------------- ADC
static adc_oneshot_unit_handle_t adc_handle;
static const adc_channel_t adc_chan[2] = { ANALOG_CH1_CHAN, ANALOG_CH2_CHAN };

static bool adc_cali_ok = false;

#if CONFIG_IDF_TARGET_ESP32S31
// The S31 raw result is a vector of comparator bits with redundant weights
// (2048, 1024, 512, 256, 256, 128, ...), not a number: it cannot be scaled or
// interpolated, every sample goes through the bit weights. Range is 0..2 V.
static adc_cali_handle_t cali_handle;

static inline int raw_to_mv(int ch, int raw)
{
    int mv = 0;
    if (adc_cali_ok && adc_cali_chan_raw_to_voltage(cali_handle, adc_chan[ch], raw, &mv) == ESP_OK) {
        return mv;
    }
    // No calibration eFuses: nominal transfer function of IDF's S31 scheme.
    // Even channels are the inverted (N) side of the differential input.
    const int zero = 2197;
    int code = (int)adc_hal_sw_weight_apply(ANALOG_CH1_UNIT, (uint32_t)raw);
    if ((adc_chan[ch] & 1) == 0) code = code >= zero ? zero : 2 * zero - code;
    return code * 4000 / 4393 - 2000;
}
#else
// raw -> mV as a piecewise-linear table built once from the calibration
// scheme, so the sampling loop does not call the calibration driver.
#define CALI_SEGS 64
static int32_t cali_mv[2][CALI_SEGS + 1];

static inline int raw_to_mv(int ch, int raw)
{
    if (raw < 0) raw = 0;
    if (raw > ADC_FULL_SCALE) raw = ADC_FULL_SCALE;
    const int step = (ADC_FULL_SCALE + 1) / CALI_SEGS;
    int s = raw / step, f = raw % step;
    return cali_mv[ch][s] + (cali_mv[ch][s + 1] - cali_mv[ch][s]) * f / step;
}
#endif

static inline int adc_read_mv_ch(int ch)
{
    int raw = 0;
    if (adc_oneshot_read(adc_handle, adc_chan[ch], &raw) != ESP_OK) {
        return 0;
    }
    return raw_to_mv(ch, raw);
}

static void setup_calibration(void)
{
#if CONFIG_IDF_TARGET_ESP32S31
    adc_cali_line_fitting_config_t cfg = {
        .unit_id = ANALOG_CH1_UNIT, .atten = CH_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    adc_cali_ok = adc_cali_create_scheme_line_fitting(&cfg, &cali_handle) == ESP_OK;
#else
    adc_cali_handle_t cali = NULL;          // same unit and attenuation for both channels
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED     // ESP32-S3
    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = ANALOG_CH1_UNIT, .chan = ANALOG_CH1_CHAN, .atten = CH_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    adc_cali_ok = adc_cali_create_scheme_curve_fitting(&cfg, &cali) == ESP_OK;
#else
    adc_cali_line_fitting_config_t cfg = {
        .unit_id = ANALOG_CH1_UNIT, .atten = CH_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100,               // mV, for old chips without calibration eFuses
    };
    adc_cali_ok = adc_cali_create_scheme_line_fitting(&cfg, &cali) == ESP_OK;
#endif
    const int step = (ADC_FULL_SCALE + 1) / CALI_SEGS;
    for (int s = 0; s <= CALI_SEGS; s++) {
        int raw = s * step, mv = 0;
        if (raw > ADC_FULL_SCALE) raw = ADC_FULL_SCALE;
        if (!adc_cali_ok || adc_cali_raw_to_voltage(cali, raw, &mv) != ESP_OK) {
            mv = raw * 3300 / ADC_FULL_SCALE;
        }
        cali_mv[0][s] = cali_mv[1][s] = mv;
    }
#endif
}

int logic_pin_gpio(int bit)
{
    return (bit >= 0 && bit < 16) ? logic_pins[bit] : -1;
}

void logic_pin_restore(int gpio)
{
    gpio_reset_pin(gpio);
    gpio_set_direction(gpio, GPIO_MODE_INPUT);
    gpio_set_pull_mode(gpio, GPIO_FLOATING);
}

static inline uint16_t logic_read(void)
{
#if CONFIG_BOARD_LILYGO_T_FPGA
    if (fpga_la_get_mode() != FPGA_LA_OFF) return 0;    // D0-D7 are P5, only the FPGA sees them
#endif
    uint64_t in = ((uint64_t)REG_READ(GPIO_IN1_REG) << 32) | REG_READ(GPIO_IN_REG);
    uint16_t v = 0;
    for (int i = 0; i < 16; i++) {
        if (logic_pins[i] >= 0 && ((in >> logic_pins[i]) & 1)) {
            v |= 1u << i;
        }
    }
    return v;
}

static void setup_io(void)
{
    for (int i = 0; i < 16; i++) {
        int pin = logic_pins[i];
        if (pin < 0) continue;
        logic_pin_restore(pin);
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ANALOG_CH1_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = CH_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ANALOG_CH1_CHAN, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ANALOG_CH2_CHAN, &chan_cfg));
    setup_calibration();
    ESP_LOGI(TAG, "CH1 on GPIO%d, CH2 on GPIO%d, calibration %s", ANALOG_CH1_GPIO, ANALOG_CH2_GPIO,
             adc_cali_ok ? "on" : "off");
}

// ---------------------------------------------------------------- settings API
void setTimescale(float scale)
{
    int64_t p = llround((double)scale * 1e9 / 100.0);
    if (p < 10) p = 10;
    sample_period_ns = p;
    cfg_gen++;
    ESP_LOGI(TAG, "timescale %g s/div -> sample period %lld ns", scale, (long long)p);
}

void set_mem_depth(int depth)
{
    if (depth <= 0) return;
    maxSamples = depth < NUM_SAMPLES ? depth : NUM_SAMPLES;
    cfg_gen++;
}
int get_mem_depth(void) { return maxSamples; }

void trig_set_source(int src) { if (src >= TRIG_SRC_CH1 && src <= TRIG_SRC_D0 + 15) { trig_src = src; cfg_gen++; } }
int trig_get_source(void) { return trig_src; }
void trig_set_slope(TrigType_t s) { if (s == Pos || s == Neg || s == RiseFall) { trig_slope = s; cfg_gen++; } }
TrigType_t trig_get_slope(void) { return trig_slope; }
void trig_set_level(float v) { trig_level_v = v; cfg_gen++; }
float trig_get_level(void) { return trig_level_v; }
void trig_set_sweep(sweep_t s) { sweep = s; cfg_gen++; }
sweep_t trig_get_sweep(void) { return sweep; }
void trig_force(void) { force_trig = true; }
void trig_set_holdoff(float s) { holdoff_s = s < 0 ? 0 : s > 10 ? 10 : s; holdoff_until = 0; cfg_gen++; }
float trig_get_holdoff(void) { return holdoff_s; }
void set_time_offset(float s) { time_offset_s = s; cfg_gen++; }
float get_time_offset(void) { return time_offset_s; }
void chan_set_display(int ch, bool on) { if (ch == 0 || ch == 1) ch_on[ch] = on; }
bool chan_get_display(int ch) { return (ch == 0 || ch == 1) && ch_on[ch]; }
void chan_set_invert(int ch, bool inv) { if (ch == 0 || ch == 1) ch_inv[ch] = inv; }
bool chan_get_invert(int ch) { return (ch == 0 || ch == 1) && ch_inv[ch]; }

TrigState_t get_trig_state(void) { return g_trig_state; }
uint32_t get_capture_count(void) { return capture_count; }
int64_t get_sample_period_ns(void) { return sample_period_ns; }
void capture_lock(void) { if (pub_mutex) xSemaphoreTake(pub_mutex, portMAX_DELAY); }
void capture_unlock(void) { if (pub_mutex) xSemaphoreGive(pub_mutex); }
float get_achieved_rate(void) { return achieved_rate; }

// Number of samples before the trigger point, from the timebase offset:
// the screen centre is at trigger time + offset.
// sigrok's Rigol driver has some peculiarities:
// - it gets only the first half of the logic samples. So put the trigger near the start.
// - it knows no sample rate, and can't decode, unless CH1 or CH2 is on. So don't let these
//   prevent fast digital sampling; at such speeds the ADC can't follow anyway.
static volatile bool sigrok_client = false;

void set_sigrok_client(bool on)
{
    if (on != sigrok_client) { sigrok_client = on; cfg_gen++; }
}

static bool digital_only(int64_t period)
{
    if (trig_src < TRIG_SRC_D0) return false;
    return (!ch_on[0] && !ch_on[1]) || (sigrok_client && period <= 20000);
}

static int pre_trigger_samples(int n, int64_t period)
{
    if (sigrok_client) return n / 20;
    int pre = n / 2 - (int)(time_offset_s * 1e9f / (float)period);
    if (pre < 0) pre = 0;
    if (pre > n - 1) pre = n - 1;
    return pre;
}

// Time of the first published sample relative to the trigger
float get_xorigin(void)
{
    int n = last_samples > 0 ? last_samples : maxSamples;
    return -(float)pre_trigger_samples(n, pub_period_ns) * (float)pub_period_ns * 1e-9f;
}

// ---------------------------------------------------------------- conversion
static float ch_scale(int ch) { float s = ch ? ch2_scale_value : ch1_scale_value; return s > 0.0001f ? s : 0.5f; }
static float ch_offset(int ch) { return ch ? ch2_offset_value : ch1_offset_value; }

static uint8_t mv_to_byte(int ch, int mv)
{
    float volts = mv / 1000.0f;
    if (ch_inv[ch]) volts = -volts;
    float v = (volts + ch_offset(ch)) / ch_scale(ch) * 25.0f + 127.0f;
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

static float byte_to_volts(int ch, uint8_t b)
{
    float v = ((int)b - 127) / 25.0f * ch_scale(ch) - ch_offset(ch);
    return ch_inv[ch] ? -v : v;
}

// ---------------------------------------------------------------- capture
// Wait until 'deadline' (us). Sleeps when far away, spins when close.
static inline void wait_until(int64_t deadline)
{
    for (;;) {
        int64_t left = deadline - esp_timer_get_time();
        if (left <= 0 || stop_aq) return;
        if (left > 2000) {
            TickType_t ticks = pdMS_TO_TICKS(left / 1000 - 1);
            vTaskDelay(ticks > 0 ? ticks : 1);
        }
    }
}

#define AUTO_TIMEOUT_US   300000    // AUTO sweep: force a capture after this
#define WAIT_YIELD_US      20000    // while waiting for a trigger, give the CPU away this often

// Edge detector with hysteresis for analog sources
typedef struct {
    int level_mv, hyst_mv;
    bool armed_up, armed_down;
    int prev_dig;
} edge_t;

static void edge_init(edge_t *e, int src)
{
    e->level_mv = 0;
    e->hyst_mv = 0;
    if (src <= TRIG_SRC_CH2) {
        e->level_mv = (int)(trig_level_v * 1000.0f);
        e->hyst_mv = (int)(ch_scale(src) * 1000.0f * 0.1f);   // 0.1 div
        if (e->hyst_mv < 10) e->hyst_mv = 10;
    }
    e->armed_up = e->armed_down = false;
    e->prev_dig = -1;
}

static bool edge_check(edge_t *e, int src, TrigType_t slope, int mv, uint16_t dig)
{
    bool up = false, down = false;
    if (src <= TRIG_SRC_CH2) {
        if (mv < e->level_mv - e->hyst_mv) e->armed_up = true;
        if (mv > e->level_mv + e->hyst_mv) e->armed_down = true;
        if (e->armed_up && mv >= e->level_mv) { up = true; e->armed_up = false; }
        if (e->armed_down && mv <= e->level_mv) { down = true; e->armed_down = false; }
    } else {
        int b = (dig >> (src - TRIG_SRC_D0)) & 1;
        if (e->prev_dig >= 0) {
            up = !e->prev_dig && b;
            down = e->prev_dig && !b;
        }
        e->prev_dig = b;
    }
    switch (slope) {
    case Pos: return up;
    case Neg: return down;
    default:  return up || down;
    }
}

typedef enum { CAP_DONE, CAP_STOPPED, CAP_RESTART } cap_result_t;

// Capture one frame into the ring. A setting changed while waiting for the
// trigger restarts the frame with the new settings, like a real scope.
static cap_result_t capture_frame(int n, int64_t period, int *trig_k_out, bool *triggered_out, int *pre_out)
{
    const uint32_t gen = cfg_gen;
    const int pre = pre_trigger_samples(n, period);
    const int post = n - pre;                 // samples from the trigger point on
    const int src = trig_src;
    const TrigType_t slope = trig_slope;
    const bool on0 = ch_on[0] || src == TRIG_SRC_CH1;
    const bool on1 = ch_on[1] || src == TRIG_SRC_CH2;
    edge_t edge;
    edge_init(&edge, src);

    int64_t start = esp_timer_get_time();
    const int64_t pre_us = pre * period / 1000;
    int64_t give_up = start + pre_us + AUTO_TIMEOUT_US;
    int64_t next_yield = start + pre_us + WAIT_YIELD_US;
    int trig_k = -1;
    bool triggered = false;
    int reads = 0;
    int16_t a0 = 0, a1 = 0, prev_a0 = 0, prev_a1 = 0;
    uint16_t prev_d = 0;

    int k = 0;                                 // next slot to fill
    while (!stop_aq) {
        wait_until(start + (int64_t)k * period / 1000);
        int64_t now = esp_timer_get_time();
        uint16_t d = logic_read();
        if (on0) a0 = adc_read_mv_ch(0);
        if (on1) a1 = adc_read_mv_ch(1);
        reads++;

        // A read that comes late lands in the slot of the time it was taken.
        // Slots skipped on the way hold the previous sample, so an edge shows
        // up in the slot where it was seen - the trigger slot for the trigger edge.
        int slot = (int)((now - start) * 1000 / period);
        if (slot < k) slot = k;
        if (trig_k >= 0 && slot > trig_k + post - 1) slot = trig_k + post - 1;
        for (int s = (slot - k >= n ? slot - n + 1 : k); s < slot; s++) {
            int r = s % n;
            ring_dig[r] = prev_d;
            ring_mv[0][r] = prev_a0;
            ring_mv[1][r] = prev_a1;
        }
        int r = slot % n;
        ring_dig[r] = d;
        ring_mv[0][r] = a0;
        ring_mv[1][r] = a1;
        prev_d = d; prev_a0 = a0; prev_a1 = a1;
        k = slot + 1;

        if (trig_k < 0 && cfg_gen != gen) {
            return CAP_RESTART;
        }
        if (trig_k < 0) {
            bool hit = edge_check(&edge, src, slope, src == TRIG_SRC_CH2 ? a1 : a0, d);
            if (slot >= pre) {
                if (hit && now >= holdoff_until) {
                    trig_k = slot;
                    triggered = true;
                    holdoff_until = now + (int64_t)(holdoff_s * 1e6f);
                } else if (force_trig || (sweep == SWEEP_AUTO && now > give_up)) {
                    trig_k = slot;              // AUTO / :TFORce: take what is there
                    force_trig = false;
                } else if (now > next_yield) {
                    // NORMAL/SINGLE may wait forever: let the idle task run.
                    if (now - start > pre_us + 50000) g_trig_state = Waiting;
                    vTaskDelay(1);              // an edge during the gap is caught after it
                    next_yield = esp_timer_get_time() + WAIT_YIELD_US;
                }
            }
        }
        if (trig_k >= 0 && k >= trig_k + post) {
            break;
        }
    }
    if (stop_aq) return CAP_STOPPED;

    int64_t span = esp_timer_get_time() - start;
    if (span > 0) achieved_rate = reads * 1e6f / (float)span;
    *trig_k_out = trig_k - pre;               // ring slot of the first published sample
    *triggered_out = triggered;
    *pre_out = pre;
    return CAP_DONE;
}

#if FAST_DIGITAL
// Digital-only capture for fast time scales. The CPU does nothing else than
// reading the GPIO input register every 'cyc' cycles, with interrupts off on
// this core (Wi-Fi is on the other one), in slices short enough for the
// interrupt watchdog. When the time scale asks for more than the loop can do,
// each sample is repeated 'rep' times, so the time axis stays right.
#define FAST_MAX_CAPTURE_US 40000               // longer captures use capture_frame()
#define FAST_SLICE_US       40000               // extra time to wait for the trigger
static int fast_min_ns = 250;                   // raised when the loop turns out to be slower

// Returns the ring index of the oldest sample, -1 without a trigger, -2 if too slow.
static int IRAM_ATTR __attribute__((noinline)) fast_loop(int n, int pre, uint32_t cyc, uint32_t slice,
                                                         uint32_t up, uint32_t down, bool force)
{
    uint32_t *const buf = ring.raw;
    const uint32_t start = esp_cpu_get_cycle_count();
    uint32_t next = start, prev = REG_READ(GPIO_IN_REG);
    int idx = 0, k = 0, end = 0x7fffffff;
    while (k < end) {
        while ((int32_t)(esp_cpu_get_cycle_count() - next) < 0) { }
        const uint32_t v = REG_READ(GPIO_IN_REG);
        buf[idx] = v;
        if (++idx == n) idx = 0;
        if (end == 0x7fffffff && k >= pre) {
            if (force || (v & ~prev & up) || (~v & prev & down)) end = k + n - pre;
            else if (next - start > slice) return -1;
        }
        prev = v;
        k++;
        next += cyc;
    }
    // 'next' is where the clock should be now: more than 2 samples late is too slow
    if ((int32_t)(esp_cpu_get_cycle_count() - next) > (int32_t)(2 * cyc)) return -2;
    return idx;
}

static uint16_t raw_to_logic(uint32_t in)
{
    uint16_t v = 0;
    for (int i = 0; i < 16; i++) {
        if (logic_pins[i] >= 0 && ((in >> logic_pins[i]) & 1)) v |= 1u << i;
    }
    return v;
}

static bool fast_usable(int n, int64_t period)
{
    return digital_only(period) && n * period <= FAST_MAX_CAPTURE_US * 1000LL;
}

// Captures and publishes one frame
static cap_result_t capture_fast(int n, int64_t period, bool *triggered)
{
    const uint32_t gen = cfg_gen;
    const int pre = pre_trigger_samples(n, period);
    const int gpio = logic_pins[trig_src - TRIG_SRC_D0];
    const uint32_t bit = gpio >= 0 ? 1u << gpio : 0;
    const TrigType_t slope = trig_slope;
    const int mhz = esp_rom_get_cpu_ticks_per_us();
    const int64_t begin = esp_timer_get_time();
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

    for (;;) {
        if (stop_aq) return CAP_STOPPED;
        if (cfg_gen != gen) return CAP_RESTART;
        const int rep = period >= fast_min_ns ? 1 : (int)((fast_min_ns + period - 1) / period);
        const int fpre = (pre + rep - 1) / rep, fn = fpre + (n - pre + rep - 1) / rep;
        const uint32_t cyc = (uint32_t)(period * rep * mhz / 1000);
        const int64_t waited = esp_timer_get_time() - begin;
        if (esp_timer_get_time() < holdoff_until) {
            vTaskDelay(1);
            continue;
        }
        const bool force = force_trig || (sweep == SWEEP_AUTO && waited > AUTO_TIMEOUT_US);
        const uint32_t slice = (uint32_t)((fpre * period * rep / 1000 + FAST_SLICE_US) * mhz);

        portENTER_CRITICAL(&mux);
        int first = fast_loop(fn, fpre, cyc, slice, slope != Neg ? bit : 0, slope != Pos ? bit : 0, force);
        portEXIT_CRITICAL(&mux);

        if (first == -2 && fast_min_ns < 2000) {
            fast_min_ns += fast_min_ns / 4;
            ESP_LOGW(TAG, "loop too slow, now %d ns per sample", fast_min_ns);
            vTaskDelay(1);
            continue;
        }
        if (first == -1) {
            if (waited > 50000) g_trig_state = Waiting;
            vTaskDelay(1);                      // let the idle task run
            continue;
        }
        if (first < 0) first = 0;
        force_trig = false;
        *triggered = !force;
        achieved_rate = 1e9f / (float)(period * rep);
        if (!force) holdoff_until = esp_timer_get_time() - (n - pre) * period / 1000 + (int64_t)(holdoff_s * 1e6f);

        capture_lock();
        const uint8_t zero[2] = { mv_to_byte(0, 0), mv_to_byte(1, 0) };
        for (int j = 0; j < n; j++) {
            int s = j - pre + fpre * rep;       // on the grid of 'period', trigger at fpre * rep
            digital_in_values[j] = raw_to_logic(ring.raw[(first + s / rep) % fn]);
        }
        memset(analog_bytes[0], zero[0], n);
        memset(analog_bytes[1], zero[1], n);
        pub_period_ns = period;
        pub_pre = pre;
        pub_rate = achieved_rate;
        last_samples = n;
        capture_count++;
        capture_unlock();
        return CAP_DONE;
    }
}
#endif

#if CONFIG_BOARD_LILYGO_T_FPGA
// D0-D7 from the logic analyzer in the FPGA, up to 100 MS/s
#define FPGA_NS      (1e9f / (float)FPGA_LA_CLOCK)
#define FPGA_MAX_NS  600000                     // its divider has 16 bits

bool logic_use_fpga(int mode)
{
    if (!fpga_la_set_mode((fpga_la_mode_t)mode)) return false;
    cfg_gen++;
    return true;
}

static bool fpga_usable(int n, int64_t period)
{
    return fpga_la_get_mode() != FPGA_LA_OFF && digital_only(period) && period <= FPGA_MAX_NS;
}

// Captures and publishes one frame
static cap_result_t capture_fpga(int n, int64_t period, bool *triggered)
{
    const uint32_t gen = cfg_gen;
    const int pre = pre_trigger_samples(n, period);
    const int bit = trig_src - TRIG_SRC_D0;
    const TrigType_t slope = trig_slope;
    // The FPGA samples at its own clock / div, at least as fast as asked for if that fits. The
    // frame takes the nearest of these samples, so the time axis has no error that adds up.
    int div = (int)(period / FPGA_NS + 0.01f);
    if (div < 1) div = 1;
    if (n * (float)period / (div * FPGA_NS) > FPGA_LA_SAMPLES - 8) div++;
    const float ratio = (float)period / (div * FPGA_NS);
    int fpre = (int)(pre * ratio + 0.5f) + 1;
    if (fpre > FPGA_LA_SAMPLES - 2) fpre = FPGA_LA_SAMPLES - 2;
    const uint8_t mask = bit < 8 ? 1u << bit : 0;
    const fpga_la_config_t c = {
        .link = fpga_la_get_mode() == FPGA_LA_TEST, .divider = (uint16_t)(div - 1),
        // D8-D15 do not exist here: an edge that never comes
        .mask = mask ? 0 : 1, .value = 0,
        // (rises while it is low)
        .rise = !mask ? 1 : slope != Neg ? mask : 0, .fall = slope != Pos ? mask : 0,
        .pretrigger = (uint16_t)fpre,
    };
    while (esp_timer_get_time() < holdoff_until) {
        if (stop_aq) return CAP_STOPPED;
        if (cfg_gen != gen) return CAP_RESTART;
        vTaskDelay(1);
    }
    const int64_t begin = esp_timer_get_time();
    bool forced = false;
    esp_err_t err = fpga_la_start(&c);
    for (;;) {
        if (stop_aq) return CAP_STOPPED;
        if (cfg_gen != gen) return CAP_RESTART;
        fpga_la_state_t state = FPGA_LA_IDLE;
        if (err == ESP_OK) err = fpga_la_state(&state);
        if (err != ESP_OK || state == FPGA_LA_IDLE || state > FPGA_LA_DONE) {
            ESP_LOGE(TAG, "the FPGA does not answer, back to the pins of the ESP32");
            logic_use_fpga(FPGA_LA_OFF);
            return CAP_RESTART;
        }
        if (state == FPGA_LA_DONE) break;
        const int64_t waited = esp_timer_get_time() - begin;
        if (state == FPGA_LA_WAITING) {
            if (waited > 50000) g_trig_state = Waiting;
            if (!forced && (force_trig || (sweep == SWEEP_AUTO && waited > AUTO_TIMEOUT_US))) {
                fpga_la_force();
                forced = true;
                force_trig = false;
            }
        }
        vTaskDelay(1);
    }
    const uint8_t *raw = (const uint8_t *)ring.raw;
    const int64_t end = esp_timer_get_time();
    if (fpga_la_read((uint8_t *)ring.raw) != ESP_OK) return CAP_RESTART;
    if (!forced) {
        holdoff_until = end - (int64_t)((FPGA_LA_SAMPLES - fpre) * (div * FPGA_NS) / 1000)
                        + (int64_t)(holdoff_s * 1e6f);
    }
    capture_lock();
    for (int j = 0; j < n; j++) {
        int s = fpre + (int)lroundf((j - pre) * ratio);
        digital_in_values[j] = raw[s < 0 ? 0 : s >= FPGA_LA_SAMPLES ? FPGA_LA_SAMPLES - 1 : s];
    }
    memset(analog_bytes[0], mv_to_byte(0, 0), n);
    memset(analog_bytes[1], mv_to_byte(1, 0), n);
    pub_period_ns = period;
    pub_pre = pre;
    pub_rate = achieved_rate = 1e9f / (div * FPGA_NS);
    last_samples = n;
    capture_count++;
    capture_unlock();
    *triggered = !forced;
    return CAP_DONE;
}
#endif

#if DIGITAL_DMA
static bool dma_failed = false;

#define DMA_RING (DMA_BLOCKS(2 * NUM_SAMPLES) * DMA_BLOCK)      // samples

// Slower than the hardware can: take every dma_skip()th sample
static int dma_skip(int64_t period) { return (int)((period + DMA_SLOWEST_NS - 1) / DMA_SLOWEST_NS); }

static bool dma_usable(int n, int64_t period)
{
    return !dma_failed && digital_only(period) && period <= DMA_MAX_NS
        && (int64_t)n * dma_skip(period) <= DMA_RING - 4 * DMA_BLOCK;
}

// Captures and publishes one frame. The DMA goes on sampling meanwhile and until the
// next call, so one buffer is filled while the other is sent, and an edge right after
// this frame can trigger the next one.
static cap_result_t capture_dma(int n, int64_t period, bool *triggered)
{
    static int64_t scan;                        // edges before this one are dealt with
    if (!dma_init(ring.raw, 2 * NUM_SAMPLES, logic_pins)) {
        dma_failed = true;
        return CAP_RESTART;
    }
    const uint32_t gen = cfg_gen;
    const int pre = pre_trigger_samples(n, period);
    const uint16_t bit = 1u << (trig_src - TRIG_SRC_D0);
    const TrigType_t slope = trig_slope;
    const uint16_t up = slope != Neg ? bit : 0, down = slope != Pos ? bit : 0;
    // Faster than the hardware can: repeat samples, so the time axis stays right
    const int rep = period >= dma_min_period() ? 1 : (int)((dma_min_period() + period - 1) / period);
    const int skip = dma_skip(period);
    const int fpre = (pre * skip + rep - 1) / rep, fpost = ((n - pre) * skip + rep - 1) / rep;
    const int sp = (int)(period * rep / skip);
    const uint32_t words = DMA_RING / 2;        // two samples each
    // Is there time to copy a frame before the DMA has come round to it?
    const bool stop_to_copy = (int64_t)(DMA_RING - 3 * DMA_BLOCK - fpre - fpost) * sp < 1500000;
    const bool may_sleep = (int64_t)(DMA_RING / 2) * sp > 4000000;     // half the ring lasts 4 ms

    const int64_t begin = esp_timer_get_time();
    int64_t next_yield = begin + WAIT_YIELD_US, progress = begin, seen = -1;
    int64_t trig = -1;
    bool forced = false;
    for (;;) {
        if (stop_aq) return CAP_STOPPED;
        if (cfg_gen != gen) return CAP_RESTART;
        if (dma_period() != sp) {
            if (!dma_start(sp)) { dma_failed = true; return CAP_RESTART; }
            scan = 0;
            trig = -1;
            seen = -1;
            progress = esp_timer_get_time();
        }
        int64_t oldest;
        const int64_t done = dma_poll(&oldest);
        const int64_t now = esp_timer_get_time();
        if (done != seen) {
            seen = done;
            progress = now;
        } else if ((now - progress) * 1000 > 50000000LL + 3LL * DMA_BLOCK * sp) {
            ESP_LOGW(TAG, "DMA stopped, the CPU samples instead");
            dma_stop();
            dma_failed = true;
            return CAP_RESTART;
        }

        if (trig >= 0 && trig - fpre < oldest) trig = -1;       // came too late, take another one
        if (trig < 0) {
            int64_t from = oldest + fpre + DMA_BLOCK;           // and a block to have time for the search
            if (from < scan) from = scan;
            if (now < holdoff_until) from = done;
            else if (done - (now - holdoff_until) * 1000 / sp > from) from = done - (now - holdoff_until) * 1000 / sp;
            if (done > from) {
                trig = ring_find_edge(ring.raw, words, dma_swapped(), from, done, up, down);
                forced = false;
                scan = done;
                if (trig >= 0) holdoff_until = now - (done - trig) * sp / 1000 + (int64_t)(holdoff_s * 1e6f);
            }
            if (trig < 0 && done >= oldest + fpre + fpost
                && (force_trig || (sweep == SWEEP_AUTO && now - begin > AUTO_TIMEOUT_US))) {
                trig = done - fpost;                            // take the latest there is
                forced = true;
                force_trig = false;
            }
        }
        if (trig < 0 || done < trig + fpost) {
            if (trig < 0 && now - begin > 50000) g_trig_state = Waiting;
            if (may_sleep || now > next_yield) {
                vTaskDelay(1);                                  // let the idle task run
                next_yield = esp_timer_get_time() + WAIT_YIELD_US;
            }
            continue;
        }

        if (stop_to_copy) {
            // At 20 MS/s the ring lasts 1 ms: an interruption since the poll above may
            // have been long enough for the DMA to overwrite this frame
            dma_stop_poll(&oldest);
            if (trig - fpre < oldest) { trig = -1; continue; }
        }
        uint16_t *dst = ring_dig;
        if (skip > 1) {
            for (int j = 0; j < n; j++) ring_copy(ring.raw, words, dma_swapped(), trig - fpre + j * skip, &dst[j], 1);
        } else if (rep == 1) {
            ring_copy(ring.raw, words, dma_swapped(), trig - fpre, dst, n);
        } else {
            for (int j = 0; j < n; j++) {
                ring_copy(ring.raw, words, dma_swapped(), trig - fpre + (j - pre + fpre * rep) / rep, &dst[j], 1);
            }
        }
        if (!stop_to_copy) {
            dma_poll(&oldest);
            if (trig - fpre < oldest) { trig = -1; continue; }  // overwritten while copying
        }

        capture_lock();
        ring_dig = digital_in_values;
        digital_in_values = dst;
        const uint8_t zero[2] = { mv_to_byte(0, 0), mv_to_byte(1, 0) };
        memset(analog_bytes[0], zero[0], n);
        memset(analog_bytes[1], zero[1], n);
        pub_period_ns = period;
        pub_pre = pre;
        pub_rate = achieved_rate = 1e9f / ((float)sp * skip);
        last_samples = n;
        capture_count++;
        capture_unlock();
        scan = trig + fpost;
        *triggered = !forced;
        return CAP_DONE;
    }
}
#endif

static void publish(int first, int n, int64_t period, int pre)
{
    capture_lock();
    for (int j = 0; j < n; j++) {
        int r = (first + j) % n;
        digital_in_values[j] = ring_dig[r];
        analog_bytes[0][j] = mv_to_byte(0, ring_mv[0][r]);
        analog_bytes[1][j] = mv_to_byte(1, ring_mv[1][r]);
    }
    pub_period_ns = period;
    pub_pre = pre;
    pub_rate = achieved_rate;
    last_samples = n;
    capture_count++;
    capture_unlock();
}

static void sample_thread(void *param)
{
    (void)param;
    int64_t logged_period = -1;
    do {
        int n = maxSamples;
        int64_t period = sample_period_ns;
        int first;
        bool triggered;
        if (g_trig_state == Stopped) g_trig_state = Running;
        cap_result_t res;
        int pre = 0;
        const char *how = "";
#if DIGITAL_DMA
        if (dma_usable(n, period)) {
            res = capture_dma(n, period, &triggered);
            how = "DMA, ";
        } else
#endif
        {
#if DIGITAL_DMA
            dma_stop();                         // the other ways use the same memory
#endif
#if CONFIG_BOARD_LILYGO_T_FPGA
            if (fpga_usable(n, period)) {
                res = capture_fpga(n, period, &triggered);
                how = "FPGA, ";
            } else
#endif
#if FAST_DIGITAL
            if (fast_usable(n, period)) {
                res = capture_fast(n, period, &triggered);
                how = "fast digital, ";
            } else
#endif
            res = capture_frame(n, period, &first, &triggered, &pre);
        }
        if (res == CAP_STOPPED) break;
        if (res == CAP_RESTART) continue;
        if (!how[0]) publish(first, n, period, pre);
        g_trig_state = triggered ? Triggered : Auto;

        if (period != logged_period) {
            logged_period = period;
            ESP_LOGI(TAG, "%speriod %lld ns (%.0f S/s requested), achieved %.0f S/s%s",
                     how, (long long)period, 1e9 / period, achieved_rate,
                     achieved_rate * period < 0.9e9 ? " - samples repeated" : "");
        }
        if (sweep == SWEEP_SINGLE || single_shot) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(how[0] == 'D' ? 5 : 20));     // let the client fetch the frame
    } while (!stop_aq);
#if DIGITAL_DMA
    dma_stop();
#endif

    g_trig_state = Stopped;
    sample_task = NULL;
    vTaskDelete(NULL);
}

void start_sampling(bool single)
{
    static bool io_ready = false;
    if (!io_ready) {
        pub_mutex = xSemaphoreCreateMutex();
        setup_io();
        io_ready = true;
    }
    // A stop may still be going on: a RUN right after a STOP must not get lost
    for (int i = 0; stop_aq && sample_task != NULL && i < 500; i++) vTaskDelay(1);
    single_shot = single;
    if (sample_task != NULL) {
        return;                 // already running, just update mode
    }
    stop_aq = false;
    g_trig_state = Running;
    // ESP32-S31: core 0, like the esp_timer task. The PHY's PLL tracking timer reads the
    // temperature sensor, which shares the SAR ADC power control. With the
    // sampler on the other core the two spun on the shared lock until the
    // interrupt watchdog fired. Classic ESP32: core 1, away from Wi-Fi.
    xTaskCreatePinnedToCore(sample_thread, "sample", 4096, NULL, 5, &sample_task, SAMPLER_CORE);
}

void stop_aquisition(void)
{
    stop_aq = true;
}

void stop_and_wait(void)
{
    stop_aq = true;
    for (int i = 0; sample_task != NULL && i < 500; i++) vTaskDelay(1);
}

bool samples_finnished(void)
{
    return sample_task == NULL || g_trig_state == Triggered || g_trig_state == Auto;
}

// ---------------------------------------------------------------- measurements
// Frequency of a source in the published frame: rising crossings of the
// middle level (with hysteresis) for analog, rising edges for digital.
float measure_frequency(int src)
{
    int n = last_samples;
    if (n < 3) return 0;
    int first = -1, last = -1, edges = 0;
    if (src <= TRIG_SRC_CH2) {
        const uint8_t *b = analog_bytes[src];
        int lo = 255, hi = 0;
        for (int i = 0; i < n; i++) { if (b[i] < lo) lo = b[i]; if (b[i] > hi) hi = b[i]; }
        if (hi - lo < 4) return 0;
        int mid = (lo + hi) / 2, h = (hi - lo) / 8;
        bool armed = false;
        for (int i = 0; i < n; i++) {
            if (b[i] < mid - h) armed = true;
            else if (armed && b[i] >= mid) {
                armed = false;
                if (first < 0) first = i; else edges++;
                last = i;
            }
        }
    } else {
        int bit = src - TRIG_SRC_D0;
        for (int i = 1; i < n; i++) {
            if (!((digital_in_values[i - 1] >> bit) & 1) && ((digital_in_values[i] >> bit) & 1)) {
                if (first < 0) first = i; else edges++;
                last = i;
            }
        }
    }
    if (edges < 1 || last <= first) return 0;
    return edges * 1e9f / ((last - first) * (float)pub_period_ns);
}

// :TLHAlf - trigger level to the middle of the trigger source's last frame
void trig_level_50(void)
{
    int src = trig_src, n = last_samples;
    if (src > TRIG_SRC_CH2 || n <= 0) return;
    uint8_t lo = 255, hi = 0;
    for (int i = 0; i < n; i++) {
        uint8_t b = analog_bytes[src][i];
        if (b < lo) lo = b;
        if (b > hi) hi = b;
    }
    float a = byte_to_volts(src, lo), b = byte_to_volts(src, hi);
    trig_level_v = (a + b) / 2;
    cfg_gen++;
}

uint8_t *get_values(void) { return analog_bytes[0]; }
uint8_t *get_values_ch(int ch) { return analog_bytes[ch ? 1 : 0]; }
uint16_t *get_digital_values(void) { return digital_in_values; }
int get_last_sample_count(void) { return last_samples; }
void get_capture_info(capture_info_t *info)     // call with the capture locked
{
    info->seq = capture_count;
    info->samples = last_samples;
    info->interval = pub_period_ns * 1e-9f;
    info->xorigin = -(float)pub_pre * pub_period_ns * 1e-9f;
    info->rate = pub_rate;
}
