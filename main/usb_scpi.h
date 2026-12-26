// The USB serial port (ESP32-S3, S31): log and Wi-Fi setup, or the SCPI connection
#pragma once
#include "soc/soc_caps.h"
#include "sdkconfig.h"

#if SOC_USB_SERIAL_JTAG_SUPPORTED && !CONFIG_IDF_TARGET_ESP32
#define USB_SCPI 1
void usb_console_init(void);        // first thing in app_main()
int  usb_console_getc(void);        // a typed character, -1 if none
void usb_scpi_ready(void);          // the SCPI server runs
#else
#define USB_SCPI 0
#endif
