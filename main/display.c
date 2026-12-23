/*
 * On-screen instructions and status for the ESP-Mosaico (ESP32-S31) board:
 * a CO5300 480x480 AMOLED on QSPI, driven through esp_lcd's SPI panel IO.
 *
 * The screen is a 48x24 text grid (10x20 font) plus a small waveform view
 * of the last capture. Lines are rendered into a 480x20 stripe buffer and
 * sent one stripe at a time, so no full frame buffer is needed.
 */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "app-config.h"

#if USE_DISPLAY

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "display.h"
#include "analog.h"
#include "font10x20.h"
#include "siggen.h"

static const char *TAG = "display";

#define COLS (LCD_WIDTH / FONT_W)       // 48
#define ROWS (LCD_HEIGHT / FONT_H)      // 24
#define WAVE_ROW 17                     // text rows >= WAVE_ROW hold the waveform view

#define RGB(r, g, b) ((uint16_t)((((r) & 0xf8) << 8) | (((g) & 0xfc) << 3) | ((b) >> 3)))
#define C_BLACK  RGB(0, 0, 0)
#define C_WHITE  RGB(235, 235, 235)
#define C_GREY   RGB(120, 120, 120)
#define C_DGREY  RGB(40, 40, 40)
#define C_YELLOW RGB(255, 220, 0)
#define C_CYAN   RGB(0, 200, 255)
#define C_GREEN  RGB(60, 220, 90)
#define C_RED    RGB(255, 70, 70)
#define C_BLUE   RGB(20, 60, 160)
#define C_ORANGE RGB(255, 150, 30)

typedef struct {
    char text[COLS + 1];
    uint16_t fg, bg;
    bool dirty;
} line_t;

static line_t lines[ROWS];
static esp_lcd_panel_io_handle_t io;
static uint16_t *stripe;                 // LCD_WIDTH * FONT_H pixels, DMA capable
static SemaphoreHandle_t done_sem;

static char wifi_ssid[33] = "";
static char ip_str[20] = "";
static volatile int wifi_state = 0;      // 0 connecting, 1 connected, -1 failed
static volatile bool client_connected = false;
static bool emulated = false;           // running in esp-emu (fixed MAC)
static float time_scale = 0.01f;

#define LCD_OPCODE_WRITE_CMD   0x02
#define LCD_OPCODE_WRITE_COLOR 0x32
#define CMD(c)   ((LCD_OPCODE_WRITE_CMD << 24) | ((c) << 8))
#define COLOR(c) ((LCD_OPCODE_WRITE_COLOR << 24) | ((c) << 8))

static bool on_color_done(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(done_sem, &woken);
    return woken == pdTRUE;
}

static void lcd_cmd(uint8_t cmd, const uint8_t *params, size_t len)
{
    esp_lcd_panel_io_tx_param(io, CMD(cmd), params, len);
}

static void lcd_window(int x0, int y0, int x1, int y1)
{
    x0 += LCD_X_OFFSET;
    x1 += LCD_X_OFFSET;
    uint8_t col[4] = { x0 >> 8, x0 & 0xff, x1 >> 8, x1 & 0xff };
    uint8_t row[4] = { y0 >> 8, y0 & 0xff, y1 >> 8, y1 & 0xff };
    lcd_cmd(0x2A, col, 4);
    lcd_cmd(0x2B, row, 4);
}

// Send the stripe buffer to rows y .. y+FONT_H-1
static void push_stripe(int y)
{
    lcd_window(0, y, LCD_WIDTH - 1, y + FONT_H - 1);
    esp_lcd_panel_io_tx_color(io, COLOR(0x2C), stripe, LCD_WIDTH * FONT_H * 2);
    xSemaphoreTake(done_sem, portMAX_DELAY);
}

static inline void put_px(int x, int y, uint16_t c)
{
    if ((unsigned)x < LCD_WIDTH && (unsigned)y < FONT_H) {
        stripe[y * LCD_WIDTH + x] = (c >> 8) | (c << 8);   // panel wants big-endian
    }
}

static void fill_stripe(uint16_t c)
{
    uint16_t s = (c >> 8) | (c << 8);
    for (int i = 0; i < LCD_WIDTH * FONT_H; i++) stripe[i] = s;
}

static void render_line(int row)
{
    line_t *l = &lines[row];
    fill_stripe(l->bg);
    for (int cx = 0; l->text[cx] && cx < COLS; cx++) {
        unsigned char ch = l->text[cx];
        if (ch < FONT_FIRST || ch > FONT_LAST) ch = '?';
        const uint16_t *g = font10x20[ch - FONT_FIRST];
        for (int y = 0; y < FONT_H; y++) {
            uint16_t bits = g[y];
            for (int x = 0; x < FONT_W; x++) {
                if (bits & (1u << (FONT_W - 1 - x))) put_px(cx * FONT_W + x, y, l->fg);
            }
        }
    }
    push_stripe(row * FONT_H);
    l->dirty = false;
}

static void set_line(int row, uint16_t fg, uint16_t bg, const char *fmt, ...)
{
    if (row < 0 || row >= WAVE_ROW) return;
    char buf[COLS + 1];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    line_t *l = &lines[row];
    if (strcmp(buf, l->text) || l->fg != fg || l->bg != bg) {
        strcpy(l->text, buf);
        l->fg = fg;
        l->bg = bg;
        l->dirty = true;
    }
}

// ---------------------------------------------------------------------------
// Waveform view: CH1 trace and two logic lanes from the last capture
// ---------------------------------------------------------------------------
#define WAVE_Y0     (WAVE_ROW * FONT_H)          // 340
#define ANA_TOP     (WAVE_Y0 + 2)
#define ANA_BOT     (WAVE_Y0 + 58)
#define LANE_Y0     (WAVE_Y0 + 62)
#define LANE_PITCH  8
#define LANE_H      5
#define NLANES      10
static const uint8_t lane_bit[NLANES] = { 0, 1, 2, 3, 4, 5, 6, 7, 14, 15 };
static const uint16_t lane_col[2] = { RGB(60, 220, 90), RGB(0, 200, 255) };

static uint8_t col_ana[2][LCD_WIDTH];
static uint16_t col_lo[LCD_WIDTH], col_hi[LCD_WIDTH];   // AND / OR of logic words in the column

static void sample_columns(void)
{
    int n = get_last_sample_count();
    const uint16_t *d = get_digital_values();
    for (int x = 0; x < LCD_WIDTH; x++) {
        if (n <= 0) {
            col_ana[0][x] = col_ana[1][x] = 127;
            col_lo[x] = col_hi[x] = 0;
            continue;
        }
        int s0 = x * n / LCD_WIDTH, s1 = (x + 1) * n / LCD_WIDTH;
        if (s1 <= s0) s1 = s0 + 1;
        col_ana[0][x] = get_values_ch(0)[s0];
        col_ana[1][x] = get_values_ch(1)[s0];
        uint16_t lo = 0xffff, hi = 0;
        for (int s = s0; s < s1 && s < n; s++) { lo &= d[s]; hi |= d[s]; }
        col_lo[x] = lo;
        col_hi[x] = hi;
    }
}

static int ana_y(uint8_t b)
{
    // byte 27..227 is the 8 divisions of the screen
    int y = ANA_BOT - ((int)b - 27) * (ANA_BOT - ANA_TOP) / 200;
    if (y < ANA_TOP) y = ANA_TOP;
    if (y > ANA_BOT) y = ANA_BOT;
    return y;
}

// Draw text at an absolute screen position, clipped to the stripe at y0
static void draw_text_abs(int x0, int y_abs, int y0, const char *t, uint16_t c)
{
    for (int cx = 0; t[cx]; cx++) {
        const uint16_t *g = font10x20[t[cx] - FONT_FIRST];
        for (int y = 0; y < FONT_H; y++) {
            int ry = y_abs + y - y0;
            if (ry < 0 || ry >= FONT_H) continue;
            for (int x = 0; x < FONT_W; x++)
                if (g[y] & (1u << (FONT_W - 1 - x))) put_px(x0 + cx * FONT_W + x, ry, c);
        }
    }
}

static void render_wave(void)
{
    static const uint16_t ana_col[2] = { RGB(255, 220, 0), RGB(0, 200, 255) };
    sample_columns();
    for (int row = WAVE_ROW; row < ROWS; row++) {
        int y0 = row * FONT_H;
        fill_stripe(C_BLACK);
        for (int ry = 0; ry < FONT_H; ry++) {
            int y = y0 + ry;
            if (y >= ANA_TOP && y <= ANA_BOT) {
                bool hgrid = ((y - ANA_TOP) % ((ANA_BOT - ANA_TOP) / 4)) == 0;
                for (int x = 0; x < LCD_WIDTH; x++)
                    if (hgrid ? (x % 4 == 0) : (x % 40 == 0 && y % 4 == 0)) put_px(x, ry, C_DGREY);
                for (int c = 1; c >= 0; c--) {
                    for (int x = 0; x < LCD_WIDTH; x++) {
                        int yc = ana_y(col_ana[c][x]);
                        int yp = x > 0 ? ana_y(col_ana[c][x - 1]) : yc;
                        int lo = yc < yp ? yc : yp, hi = yc < yp ? yp : yc;
                        if (y >= lo && y <= hi) put_px(x, ry, ana_col[c]);
                    }
                }
            }
            int l = (y - LANE_Y0) / LANE_PITCH, ly = (y - LANE_Y0) % LANE_PITCH;
            if (y >= LANE_Y0 && l < NLANES && ly <= LANE_H) {
                uint16_t m = 1u << lane_bit[l];
                uint16_t c = lane_col[l & 1];
                for (int x = 22; x < LCD_WIDTH; x++) {
                    bool h = col_hi[x] & m, lw = !(col_lo[x] & m);
                    bool edge = (h && lw) || (x > 22 && ((col_hi[x] ^ col_hi[x - 1]) & m));
                    if ((ly == 0 && h) || (ly == LANE_H && lw) || edge) put_px(x, ry, c);
                }
            }
        }
        draw_text_abs(LCD_WIDTH - 34, ANA_TOP - 2, y0, "CH1", ana_col[0]);
        draw_text_abs(LCD_WIDTH - 34, ANA_TOP + 16, y0, "CH2", ana_col[1]);
        push_stripe(y0);
    }
}

// ---------------------------------------------------------------------------

void display_set_wifi(const char *ssid, int state, const char *ip)
{
    if (ssid) strlcpy(wifi_ssid, ssid, sizeof(wifi_ssid));
    if (ip) strlcpy(ip_str, ip, sizeof(ip_str));
    wifi_state = state;
}

void display_set_client(bool connected) { client_connected = connected; }
void display_set_timescale(float s) { time_scale = s; }

static const char *state_name(TrigState_t s)
{
    switch (s) {
    case Triggered: return "TRIG'D";
    case Auto:      return "AUTO";
    case Running:   return "RUN";
    case Waiting:   return "WAIT";
    default:        return "STOP";
    }
}

static void format_time(char *buf, size_t n, float s)
{
    if (s >= 1.0f)        snprintf(buf, n, "%g s", s);
    else if (s >= 1e-3f)  snprintf(buf, n, "%g ms", s * 1e3f);
    else                  snprintf(buf, n, "%g us", s * 1e6f);
}

static void update_text(void)
{
    const char *ip = ip_str[0] ? ip_str : "-";
    set_line(0, C_WHITE, C_BLUE, " ESP32-S31  Rigol scope + logic analyser");
    if (wifi_state > 0)
        set_line(2, C_GREEN, C_BLACK, "WiFi %-16.16s connected", wifi_ssid);
    else if (wifi_state < 0)
        set_line(2, C_RED, C_BLACK, "WiFi %-16.16s FAILED, set on serial", wifi_ssid);
    else
        set_line(2, C_ORANGE, C_BLACK, "WiFi %-16.16s connecting...", wifi_ssid);
    set_line(3, C_WHITE, C_BLACK, "IP   %-15s  SCPI port %d", ip, SCPI_PORT);

    set_line(5, C_CYAN, C_BLACK, "Connect with DSRemote:");
    set_line(6, C_WHITE, C_BLACK, " Settings: LAN, IP %s", ip);
    set_line(7, C_WHITE, C_BLACK, " then File > Connect, press Run");
    set_line(8, C_CYAN, C_BLACK, "or PulseView / sigrok-cli:");
    set_line(9, C_WHITE, C_BLACK, " -d rigol-ds:conn=tcp-raw/%s/%d", ip, SCPI_PORT);
    if (emulated)
        set_line(10, C_ORANGE, C_BLACK, " esp-emu: use 127.0.0.1 (hostfwd %d)", SCPI_PORT);

    set_line(11, C_CYAN, C_BLACK, "Header pins (L=left H0, R=right H1):");
    set_line(12, C_WHITE, C_BLACK, " %s", PIN_HELP_ANALOG);
    set_line(13, C_WHITE, C_BLACK, " %s", PIN_HELP_LOGIC1);
    siggen_state_t g1 = { 0 }, g2 = { 0 };
    siggen_get(1, &g1);
    siggen_get(2, &g2);
    if (g1.on || g2.on)
        set_line(14, C_ORANGE, C_BLACK, " GEN1 %s %s %gHz  GEN2 %s %s %gHz",
                 g1.on ? "ON" : "off", siggen_func_name(g1.func), g1.freq,
                 g2.on ? "ON" : "off", siggen_func_name(g2.func), g2.freq);
    else
        set_line(14, C_WHITE, C_BLACK, " %s", PIN_HELP_TEST);
    char tb[16];
    format_time(tb, sizeof(tb), time_scale);
    TrigState_t st = get_trig_state();
    set_line(16, client_connected ? C_GREEN : C_GREY, C_DGREY,
             " %-6s %-6s %s/div  #%lu",
             client_connected ? "CLIENT" : "idle", state_name(st), tb,
             (unsigned long)get_capture_count());
}

static void display_task(void *arg)
{
    uint32_t last_capture = UINT32_MAX;
    TickType_t last_wave = 0;
    for (;;) {
        update_text();
        for (int r = 0; r < WAVE_ROW; r++) {
            if (lines[r].dirty) render_line(r);
        }
        uint32_t cc = get_capture_count();
        if (cc != last_capture && xTaskGetTickCount() - last_wave > pdMS_TO_TICKS(400)) {
            last_capture = cc;
            last_wave = xTaskGetTickCount();
            render_wave();
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void display_init(void)
{
    uint8_t mac[6] = { 0 };
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    emulated = mac[0] == 0x24 && mac[1] == 0x0a && mac[2] == 0xc4 && mac[3] == 0 && mac[4] == 0 && mac[5] == 1;

    spi_bus_config_t buscfg = {
        .sclk_io_num = LCD_PIN_SCK,
        .data0_io_num = LCD_PIN_D0,
        .data1_io_num = LCD_PIN_D1,
        .data2_io_num = LCD_PIN_D2,
        .data3_io_num = LCD_PIN_D3,
        .max_transfer_sz = LCD_WIDTH * FONT_H * 2,
        .flags = SPICOMMON_BUSFLAG_QUAD,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    done_sem = xSemaphoreCreateBinary();
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = LCD_PIN_CS,
        .dc_gpio_num = -1,
        .spi_mode = 0,
        .pclk_hz = 40 * 1000 * 1000,
        .trans_queue_depth = 4,
        .on_color_trans_done = on_color_done,
        .lcd_cmd_bits = 32,
        .lcd_param_bits = 8,
        .flags = { .quad_mode = 1 },
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io));

    stripe = heap_caps_malloc(LCD_WIDTH * FONT_H * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    assert(stripe);

    // CO5300 bring-up
    lcd_cmd(0x01, NULL, 0);                         // software reset
    vTaskDelay(pdMS_TO_TICKS(20));
    lcd_cmd(0xFE, (uint8_t[]){ 0x00 }, 1);          // user command page
    lcd_cmd(0xC4, (uint8_t[]){ 0x80 }, 1);          // SPI mode control
    lcd_cmd(0x3A, (uint8_t[]){ 0x55 }, 1);          // RGB565
    lcd_cmd(0x35, (uint8_t[]){ 0x00 }, 1);          // tearing effect on
    lcd_cmd(0x53, (uint8_t[]){ 0x20 }, 1);          // brightness control on
    lcd_cmd(0x51, (uint8_t[]){ 0xFF }, 1);          // brightness
    lcd_cmd(0x11, NULL, 0);                         // sleep out
    vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cmd(0x29, NULL, 0);                         // display on

    for (int r = 0; r < ROWS; r++) {
        lines[r].text[0] = 0;
        lines[r].fg = C_WHITE;
        lines[r].bg = C_BLACK;
        lines[r].dirty = true;
    }
    update_text();
    for (int r = 0; r < WAVE_ROW; r++) render_line(r);
    render_wave();
    ESP_LOGI(TAG, "CO5300 %dx%d ready", LCD_WIDTH, LCD_HEIGHT);

    xTaskCreate(display_task, "display", 4096, NULL, 2, NULL);
}

#else
#include <stdbool.h>
void display_init(void) {}
void display_set_wifi(const char *ssid, int state, const char *ip) {}
void display_set_client(bool connected) {}
void display_set_timescale(float s) {}
#endif
