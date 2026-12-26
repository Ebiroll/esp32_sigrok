/*
 * SCPI over the USB serial port, for use without Wi-Fi. tools/usb_scope.py on the PC makes it
 * look like the network connection.
 *
 * After power-up the port carries text: the log, and the menu that asks for the Wi-Fi network.
 * The PC program switches it to SCPI with two control characters and a letter:
 *   01 02 'S'  connect to SCPI_PORT        01 02 'R'  connect to SCPI_RIGOL_PORT
 *   01 02 'T'  back to text                01 02 'K'  still there (at least every 5 s)
 * 'S' and 'R' are answered with SWITCHED or FAILED. From then on the port is a transparent
 * connection to our own SCPI server, and no text goes to USB, only to the UART.
 * It is text again after 'T', without a sign of life, or when the cable is pulled out.
 */
#include "usb_scpi.h"
#if USB_SCPI
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_vfs.h"
#include "lwip/sockets.h"
#include "app-config.h"

static const char *TAG = "usb";
static const char SWITCHED[] = "\x01\x02SCPI-ON\n", FAILED[] = "\x01\x02SCPI-NO\n";

#define ALIVE_MS 5000

static QueueHandle_t typed;
static SemaphoreHandle_t text_lock;         // held while text is written, or the mode changes
static volatile bool scpi_mode, server_ready;
static int uart_fd = -1;

// ---------------------------------------------------------------- text
static void usb_text(const char *p, size_t n)
{
    static bool nobody;                     // reads the port: don't wait for space
    xSemaphoreTake(text_lock, portMAX_DELAY);
    while (n > 0 && !scpi_mode) {
        const char *nl = memchr(p, '\n', n);
        size_t len = nl ? (size_t)(nl - p) : n;
        if (len > 256) { len = 256; nl = NULL; }
        int ok = len == 0 || usb_serial_jtag_write_bytes(p, len, nobody ? 0 : pdMS_TO_TICKS(50)) > 0;
        if (ok && nl) ok = usb_serial_jtag_write_bytes("\r\n", 2, nobody ? 0 : pdMS_TO_TICKS(50)) > 0;
        nobody = !ok;
        len += nl != NULL;
        p += len;
        n -= len;
    }
    xSemaphoreGive(text_lock);
}

static int con_open(const char *path, int flags, int mode) { return 0; }
static int con_close(int fd) { return 0; }
static int con_fstat(int fd, struct stat *st) { memset(st, 0, sizeof *st); st->st_mode = S_IFCHR; return 0; }
static ssize_t con_write(int fd, const void *data, size_t size)
{
    if (uart_fd >= 0) write(uart_fd, data, size);
    usb_text(data, size);
    return size;
}

// ---------------------------------------------------------------- SCPI
static int scpi_connect(int port)
{
    if (!server_ready) return -1;
    const struct sockaddr_in to = {
        .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_LOOPBACK),
    };
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return -1;
    if (connect(s, (const struct sockaddr *)&to, sizeof to) != 0) { close(s); return -1; }
    int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    return s;
}

static void set_mode(bool scpi)
{
    xSemaphoreTake(text_lock, portMAX_DELAY);
    scpi_mode = scpi;
    xSemaphoreGive(text_lock);
}

// False when the PC does not take the data
static bool usb_send(const char *p, size_t n)
{
    TickType_t last = xTaskGetTickCount();
    while (n > 0) {
        const int k = usb_serial_jtag_write_bytes(p, n > 1024 ? 1024 : n, pdMS_TO_TICKS(100));
        if (k > 0) { p += k; n -= k; last = xTaskGetTickCount(); }
        else if (xTaskGetTickCount() - last > pdMS_TO_TICKS(ALIVE_MS)) return false;
    }
    return true;
}

static void usb_task(void *arg)
{
    static char in[256], buf[2048];
    int sock = -1, esc = 0;
    TickType_t alive = 0;
    for (;;) {
        const int n = usb_serial_jtag_read_bytes(in, sizeof in, scpi_mode ? 0 : pdMS_TO_TICKS(50));
        int m = 0, start = 0;               // m: bytes for the server
        bool leave = false;
        if (n > 0) alive = xTaskGetTickCount();
        for (int i = 0; i < n; i++) {
            const char c = in[i];
            if (esc == 0 && c == 1) { esc = 1; continue; }
            if (esc == 1) { esc = c == 2 ? 2 : 0; continue; }
            if (esc == 2) {
                esc = 0;
                if (c == 'S') start = SCPI_PORT;
                else if (c == 'R') start = SCPI_RIGOL_PORT;
                else if (c == 'T') leave = true;
                if (start || leave) m = 0;  // what came before was for the old connection
                continue;
            }
            if (scpi_mode || start) buf[m++] = c;
            else xQueueSend(typed, &c, 0);
        }
        if (start) {
            if (sock >= 0) close(sock);
            set_mode(true);
            sock = scpi_connect(start);
            const bool ok = sock >= 0;
            usb_send(ok ? SWITCHED : FAILED, sizeof SWITCHED - 1);
            leave = !ok;
        }
        if (!scpi_mode) continue;
        if (m > 0 && !leave && send(sock, buf, m, 0) != m) leave = true;
        if (!leave) {
            m = recv(sock, buf, sizeof buf, MSG_DONTWAIT);
            if (m > 0) leave = !usb_send(buf, m);
            else if (m == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) leave = true;
            if (n <= 0 && m <= 0) vTaskDelay(1);
        }
        if (leave || !usb_serial_jtag_is_connected()
            || xTaskGetTickCount() - alive > pdMS_TO_TICKS(ALIVE_MS)) {
            if (sock >= 0) close(sock);
            sock = -1;
            set_mode(false);
            ESP_LOGI(TAG, "text again");
        }
    }
}

// ---------------------------------------------------------------- setup
void usb_console_init(void)
{
    typed = xQueueCreate(128, 1);
    text_lock = xSemaphoreCreateMutex();
    usb_serial_jtag_driver_config_t cfg = { .tx_buffer_size = 4096, .rx_buffer_size = 1024 };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));

    // Everything that is printed has to pass con_write(): put it in the place of the file
    // descriptors of stdout and stderr. A new one gets the lowest free number.
    static const esp_vfs_t vfs = {
        .flags = ESP_VFS_FLAG_DEFAULT, .open = con_open, .close = con_close, .fstat = con_fstat, .write = con_write,
    };
    ESP_ERROR_CHECK(esp_vfs_register("/dev/usbtext", &vfs, NULL));
    uart_fd = open("/dev/uart/0", O_WRONLY);
    fflush(stdout);
    fflush(stderr);
    for (int fd = STDOUT_FILENO; fd <= STDERR_FILENO; fd++) {
        close(fd);
        const int got = open("/dev/usbtext", O_WRONLY);
        if (got != fd) esp_rom_printf("usb: got file %d instead of %d\n", got, fd);
    }
    xTaskCreate(usb_task, "usb", 4096, NULL, 6, NULL);
}

int usb_console_getc(void)
{
    uint8_t c;
    return xQueueReceive(typed, &c, 0) == pdTRUE ? c : -1;
}

void usb_scpi_ready(void) { server_ready = true; }
#endif
