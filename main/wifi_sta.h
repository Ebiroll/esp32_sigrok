#pragma once
// Wi-Fi station that asks for SSID and password on the serial console when it
// cannot connect, and keeps the working ones in flash (NVS).
void wifi_sta_start(void);
