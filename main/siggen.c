/*
 * Two-channel signal generator on the DAC, controlled with the SCPI
 * commands of Rigol's "-S" scopes (DS1000Z-S, MSO1000Z-S, DS2000A-S):
 *
 *   :SOURce<n>:FUNCtion SINusoid|SQUare|RAMP|DC     (and ?)
 *   :SOURce<n>:FREQuency <Hz>                       (and ?)
 *   :SOURce<n>:VOLTage[:AMPLitude] <Vpp>            (and ?)
 *   :SOURce<n>:VOLTage:OFFSet <V>                   (and ?)
 *   :SOURce<n>:OUTPut[:STATe] ON|OFF                (and ?)
 *
 * A DAC pin is only driven while its output is on; before and after that it is
 * a floating input, because on the classic ESP32 it is also a logic input.
 *
 * The waveform is made by direct digital synthesis in a 20 kHz timer
 * interrupt, so frequencies up to a few kHz are usable. Output range of the
 * DAC is 0..3.3 V; amplitude and offset are clipped to it.
 */
#include <math.h>
#include <string.h>
#include "siggen.h"
#include "app-config.h"
#include "analog.h"
#include "esp_log.h"

#if SIGGEN_CHANNELS > 0

#include "driver/dac_oneshot.h"
#include "driver/gptimer.h"
#include "esp_rom_sys.h"
#include "esp_idf_version.h"

// Renamed in ESP-IDF 6.2; PlatformIO still ships 6.1.1, which only has the old name
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 2, 0)
#define dac_oneshot_output_code dac_oneshot_output_voltage
#endif

static const char *TAG = "siggen";

#define UPDATE_HZ   20000
#define TABLE_BITS  8
#define TABLE_SIZE  (1 << TABLE_BITS)
#define DAC_MAX     ((1 << SOC_DAC_RESOLUTION) - 1)
#define VREF        3.3f

typedef struct {
    siggen_func_t func;
    float freq, vpp, offset;
    volatile bool on;
    // runtime
    uint32_t phase, step;
    uint16_t lo, hi;            // DAC codes of min / max
    dac_oneshot_handle_t dac;
} gen_t;

static gen_t gen[SIGGEN_CHANNELS];
static int16_t sine_q15[TABLE_SIZE];
static gptimer_handle_t timer;
static bool timer_running;
static const int dac_gpio[2] = { DAC1_GPIO, DAC2_GPIO };

static bool on_tick(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *ctx)
{
    for (int c = 0; c < SIGGEN_CHANNELS; c++) {
        gen_t *g = &gen[c];
        if (!g->on || !g->dac) continue;
        g->phase += g->step;
        uint32_t span = g->hi - g->lo;
        uint32_t code;
        switch (g->func) {
        case SIGGEN_SQUARE:
            code = (g->phase & 0x80000000u) ? g->lo : g->hi;
            break;
        case SIGGEN_RAMP:
            code = g->lo + (uint32_t)(((uint64_t)span * (g->phase >> 16)) >> 16);
            break;
        case SIGGEN_DC:
            code = (g->lo + g->hi) / 2;
            break;
        default: {
            int32_t s = sine_q15[g->phase >> (32 - TABLE_BITS)];      // -32767..32767
            code = g->lo + (uint32_t)(((int64_t)(s + 32767) * span) / 65534);
            break;
        }
        }
        dac_oneshot_output_code(g->dac, code);
    }
    return false;
}

static int volts_to_code(float v)
{
    if (v < 0) v = 0;
    if (v > VREF) v = VREF;
    return (int)(v / VREF * DAC_MAX + 0.5f);
}

static void apply(int ch)
{
    gen_t *g = &gen[ch];
    float f = g->freq;
    if (f < 0.01f) f = 0.01f;
    if (f > UPDATE_HZ / 4) f = UPDATE_HZ / 4;
    g->step = (uint32_t)((double)f * 4294967296.0 / UPDATE_HZ);
    float lo = g->offset - g->vpp / 2, hi = g->offset + g->vpp / 2;
    if (g->func == SIGGEN_DC) lo = hi = g->offset;
    g->lo = volts_to_code(lo);
    g->hi = volts_to_code(hi);
    ESP_LOGI(TAG, "CH%d %s %s %.1f Hz %.2f Vpp offset %.2f V", ch + 1, g->on ? "ON" : "off",
             siggen_func_name(g->func), g->freq, g->vpp, g->offset);
}

void siggen_init(void)
{
    for (int i = 0; i < TABLE_SIZE; i++) {
        sine_q15[i] = (int16_t)(32767 * sinf(2 * (float)M_PI * i / TABLE_SIZE));
    }
    for (int c = 0; c < SIGGEN_CHANNELS; c++) {
        gen[c] = (gen_t){ .func = SIGGEN_SINE, .freq = 100, .vpp = 2.0f, .offset = 1.65f };
        apply(c);
    }
    gptimer_config_t tcfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &timer));
    gptimer_alarm_config_t alarm = {
        .alarm_count = 1000000 / UPDATE_HZ,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    gptimer_event_callbacks_t cbs = { .on_alarm = on_tick };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_LOGI(TAG, "DAC generator: CH1 GPIO%d, CH2 GPIO%d", dac_gpio[0], dac_gpio[1]);
}

static gen_t *G(int ch) { return (ch >= 1 && ch <= SIGGEN_CHANNELS) ? &gen[ch - 1] : NULL; }

void siggen_set_func(int ch, siggen_func_t f) { gen_t *g = G(ch); if (g) { g->func = f; apply(ch - 1); } }
void siggen_set_freq(int ch, float hz)        { gen_t *g = G(ch); if (g) { g->freq = hz; apply(ch - 1); } }
void siggen_set_vpp(int ch, float vpp)        { gen_t *g = G(ch); if (g) { g->vpp = vpp; apply(ch - 1); } }
void siggen_set_offset(int ch, float v)       { gen_t *g = G(ch); if (g) { g->offset = v; apply(ch - 1); } }

void siggen_set_output(int ch, bool on)
{
    gen_t *g = G(ch);
    if (!g || g->on == on) return;
    if (on) {
        dac_oneshot_config_t cfg = { .chan_id = (dac_channel_t)(ch - 1) };
        if (dac_oneshot_new_channel(&cfg, &g->dac) != ESP_OK) {
            ESP_LOGE(TAG, "DAC channel %d not available", ch);
            g->dac = NULL;
            return;
        }
        g->phase = 0;
        g->on = true;
    } else {
        g->on = false;
        esp_rom_delay_us(2 * 1000000 / UPDATE_HZ);      // let a running interrupt finish
        dac_oneshot_del_channel(g->dac);
        g->dac = NULL;
        logic_pin_restore(dac_gpio[ch - 1]);
    }
    bool any = false;
    for (int c = 0; c < SIGGEN_CHANNELS; c++) any |= gen[c].on;
    if (any != timer_running) {
        if (any) gptimer_start(timer); else gptimer_stop(timer);
        timer_running = any;
    }
    apply(ch - 1);
}


bool siggen_get(int ch, siggen_state_t *s)
{
    gen_t *g = G(ch);
    if (!g) return false;
    s->func = g->func; s->freq = g->freq; s->vpp = g->vpp; s->offset = g->offset; s->on = g->on;
    return true;
}

#else
void siggen_init(void) {}
void siggen_set_func(int ch, siggen_func_t f) {}
void siggen_set_freq(int ch, float hz) {}
void siggen_set_vpp(int ch, float vpp) {}
void siggen_set_offset(int ch, float v) {}
void siggen_set_output(int ch, bool on) {}
bool siggen_get(int ch, siggen_state_t *s) { return false; }
#endif

const char *siggen_func_name(siggen_func_t f)
{
    switch (f) {
    case SIGGEN_SQUARE: return "SQU";
    case SIGGEN_RAMP:   return "RAMP";
    case SIGGEN_DC:     return "DC";
    default:            return "SIN";
    }
}
