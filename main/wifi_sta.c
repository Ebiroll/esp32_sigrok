/*
 * Wi-Fi station with credentials entered on the serial console.
 *
 * At boot the credentials saved in NVS are used, or the menuconfig ones if
 * nothing is saved. When the access point cannot be reached the user is asked
 * to pick a network from a scan and type its password. New credentials are saved only after they have
 * connected, so a typing error never replaces a working set. Without an answer
 * the known credentials are tried again, so an access point that was only
 * restarting is found without help.
 *
 * NVS is not encrypted: the password can be read by anyone with the board.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs.h"
#include "driver/uart.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "hal/usb_serial_jtag_ll.h"
#endif
#include "display.h"
#include "wifi_sta.h"

static const char *TAG = "wifi_sta";

#define SAVED_ATTEMPTS   5
#define NEW_ATTEMPTS     3
#define CONNECT_MS       20000      // association and DHCP
#define PROMPT_MS        30000      // nobody typing: go back to the known network
#define MAX_NETWORKS     20
#define NVS_NAMESPACE    "wifi_sta"

#define GOT_IP_BIT       BIT0
#define LOST_BIT         BIT1

typedef struct {
    char ssid[33];                  // 1..32 characters
    char pass[65];                  // empty for an open network, else 8..64
} creds_t;

static EventGroupHandle_t events;
static volatile int last_reason;

// ---------------------------------------------------------------- flash
static bool creds_load(creds_t *c)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return false;
    creds_t t = { 0 };
    size_t ns = sizeof(t.ssid), np = sizeof(t.pass);
    bool ok = nvs_get_str(h, "ssid", t.ssid, &ns) == ESP_OK &&
              nvs_get_str(h, "pass", t.pass, &np) == ESP_OK && t.ssid[0];
    nvs_close(h);
    if (ok) *c = t;
    return ok;
}

static esp_err_t creds_save(const creds_t *c)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, "ssid", c->ssid);
    if (err == ESP_OK) err = nvs_set_str(h, "pass", c->pass);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

// ---------------------------------------------------------------- console
// Reads from the console UART and, on chips that have it, the USB serial port.
static int console_getc(void)
{
    uint8_t c;
    if (uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, &c, 1, pdMS_TO_TICKS(20)) == 1) return c;
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    if (usb_serial_jtag_ll_rxfifo_data_available() && usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1) return c;
#endif
    return -1;
}

// Read a line with echo and backspace. Returns its length, or -1 if nothing was
// typed for timeout_ms. Characters beyond 'max' are refused (bell).
static int read_line(char *buf, int max, bool secret, int timeout_ms)
{
    static bool skip_lf = false;    // CR LF counts as one line end
    int n = 0;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        int c = console_getc();
        if (c < 0) {
            if (xTaskGetTickCount() - last > pdMS_TO_TICKS(timeout_ms)) return -1;
            continue;
        }
        last = xTaskGetTickCount();
        bool lf_after_cr = c == '\n' && skip_lf;
        skip_lf = c == '\r';
        if (lf_after_cr) continue;
        if (c == '\r' || c == '\n') {
            buf[n] = 0;
            printf("\n");
            return n;
        }
        if (c == 8 || c == 127) {
            if (n > 0) { n--; printf("\b \b"); }
        } else if (c >= 32) {
            if (n < max) { buf[n++] = c; putchar(secret ? '*' : c); }
            else putchar('\a');
        }
        fflush(stdout);
    }
}

typedef struct {
    char ssid[33];
    int8_t rssi;
    wifi_auth_mode_t auth;
} net_t;

// Scan and print a numbered list, strongest first. Access points sharing a
// name are listed once; hidden networks have no name and are left out.
static int scan_networks(net_t *nets, int max)
{
    printf("Scanning...\n");
    esp_err_t err = esp_wifi_scan_start(NULL, true);
    uint16_t found = 0;
    if (err == ESP_OK) err = esp_wifi_scan_get_ap_num(&found);
    wifi_ap_record_t *rec = found ? calloc(found, sizeof(*rec)) : NULL;
    if (err != ESP_OK || !rec) {
        esp_wifi_clear_ap_list();
        if (err != ESP_OK) printf("Scan failed: %s\n", esp_err_to_name(err));
        else printf("No networks found.\n");
        return 0;
    }
    int n = 0;
    if (esp_wifi_scan_get_ap_records(&found, rec) != ESP_OK) found = 0;
    for (int i = 0; i < found && n < max; i++) {         // the driver sorts by signal strength
        const char *ssid = (const char *)rec[i].ssid;
        bool skip = !ssid[0];
        for (int k = 0; k < n && !skip; k++) skip = !strcmp(nets[k].ssid, ssid);
        if (skip) continue;
        strlcpy(nets[n].ssid, ssid, sizeof(nets[n].ssid));
        nets[n].rssi = rec[i].rssi;
        nets[n].auth = rec[i].authmode;
        n++;
    }
    free(rec);
    for (int k = 0; k < n; k++) {
        char name[33];
        strlcpy(name, nets[k].ssid, sizeof(name));
        for (char *c = name; *c; c++) if ((unsigned char)*c < 32 || *c == 127) *c = '?';
        printf("  %2d) %-32s %4d dBm%s\n", k + 1, name, nets[k].rssi,
               nets[k].auth == WIFI_AUTH_OPEN ? "  open" : "");
    }
    if (!n) printf("No networks found.\n");
    return n;
}

// Let the user pick a network and enter its password. Returns false if nobody answered.
static bool prompt(creds_t *c, const char *known_ssid)
{
    static net_t nets[MAX_NETWORKS];
    creds_t t = { 0 };
    bool open = false;
    printf("\n=== Wi-Fi setup ===\n"
           "With no answer for %d s \"%s\" is tried again.\n", PROMPT_MS / 1000, known_ssid);
    int n = scan_networks(nets, MAX_NETWORKS);
    while (!t.ssid[0]) {
        char line[8];
        if (n) printf("Network number (1-%d), r = scan again, m = type the name: ", n);
        else printf("r = scan again, m = type the name: ");
        fflush(stdout);
        int len = read_line(line, sizeof(line) - 1, false, PROMPT_MS);
        if (len < 0) { printf("\n"); return false; }
        char *end;
        long k = strtol(line, &end, 10);
        if (!strcasecmp(line, "r")) {
            n = scan_networks(nets, MAX_NETWORKS);
        } else if (!strcasecmp(line, "m")) {
            printf("SSID: ");
            fflush(stdout);
            if (read_line(t.ssid, sizeof(t.ssid) - 1, false, PROMPT_MS) < 0) { printf("\n"); return false; }
        } else if (len > 0 && !*end && k >= 1 && k <= n) {
            strlcpy(t.ssid, nets[k - 1].ssid, sizeof(t.ssid));
            open = nets[k - 1].auth == WIFI_AUTH_OPEN;
        } else if (len > 0) {
            printf("\"%s\" is not in the list.\n", line);
        }
    }
    while (!open) {
        printf("Password for \"%s\" (empty for an open network): ", t.ssid);
        fflush(stdout);
        int len = read_line(t.pass, sizeof(t.pass) - 1, true, PROMPT_MS);
        if (len < 0) { printf("\n"); return false; }
        if (len == 0 || len >= 8) break;
        printf("A Wi-Fi password has at least 8 characters.\n");
    }
    *c = t;
    return true;
}

// ---------------------------------------------------------------- connection
static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        last_reason = ((wifi_event_sta_disconnected_t *)data)->reason;
        xEventGroupClearBits(events, GOT_IP_BIT);
        xEventGroupSetBits(events, LOST_BIT);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        char ip[16];
        snprintf(ip, sizeof(ip), IPSTR, IP2STR(&ev->ip_info.ip));
        ESP_LOGI(TAG, "got ip: %s", ip);
        ESP_LOGI(TAG, "free heap %u bytes, lowest %u", (unsigned)esp_get_free_heap_size(),
                 (unsigned)esp_get_minimum_free_heap_size());
        display_set_wifi(NULL, 1, ip);
        xEventGroupSetBits(events, GOT_IP_BIT);
    }
}

static const char *reason_text(int reason)
{
    switch (reason) {
    case 0:
        return "no answer";
    case WIFI_REASON_NO_AP_FOUND:
        return "network not found (the ESP32 and ESP32-S3 only see 2.4 GHz networks)";
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_MIC_FAILURE:
        return "refused, probably a wrong password";
    default:
        return "connection failed";
    }
}

static bool try_connect(const creds_t *c, int attempts)
{
    wifi_config_t cfg = { 0 };
    // Both fields may be filled completely, without a terminator
    memcpy(cfg.sta.ssid, c->ssid, strlen(c->ssid));
    memcpy(cfg.sta.password, c->pass, strlen(c->pass));
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cannot use these settings: %s", esp_err_to_name(err));
        return false;
    }
    display_set_wifi(c->ssid, 0, "");
    for (int i = 1; i <= attempts; i++) {
        ESP_LOGI(TAG, "connecting to \"%s\" (%d/%d)", c->ssid, i, attempts);
        last_reason = 0;
        xEventGroupClearBits(events, GOT_IP_BIT | LOST_BIT);
        EventBits_t b = 0;
        if (esp_wifi_connect() == ESP_OK) {
            b = xEventGroupWaitBits(events, GOT_IP_BIT | LOST_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(CONNECT_MS));
        }
        if (b & GOT_IP_BIT) return true;
        if (!(b & LOST_BIT)) {      // stuck, or associated without getting an address
            esp_wifi_disconnect();
            xEventGroupWaitBits(events, LOST_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(2000));
            last_reason = 0;
        }
        ESP_LOGW(TAG, "\"%s\": %s (reason %d)", c->ssid, reason_text(last_reason), last_reason);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    return false;
}

static void wifi_task(void *arg)
{
    creds_t known = { CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD };
    if (creds_load(&known)) ESP_LOGI(TAG, "using the network saved in flash");
    creds_t use = known;
    bool is_new = false;
    for (;;) {
        if (try_connect(&use, is_new ? NEW_ATTEMPTS : SAVED_ATTEMPTS)) {
            if (is_new) {
                esp_err_t err = creds_save(&use);
                if (err == ESP_OK) ESP_LOGI(TAG, "\"%s\" saved, used from now on", use.ssid);
                else ESP_LOGE(TAG, "could not save the network: %s", esp_err_to_name(err));
                known = use;
                is_new = false;
            }
            xEventGroupWaitBits(events, LOST_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
            ESP_LOGW(TAG, "connection lost (reason %d)", last_reason);
            continue;
        }
        display_set_wifi(use.ssid, -1, "");
        is_new = prompt(&use, known.ssid);
        if (!is_new) use = known;
    }
}

void wifi_sta_start(void)
{
    events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL, NULL));
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);          // power save adds up to 100 ms to every reply
    ESP_ERROR_CHECK(uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0));
    // Above the sampler (5), so typing works while it is busy
    xTaskCreate(wifi_task, "wifi_sta", 4096, NULL, 6, NULL);
}
