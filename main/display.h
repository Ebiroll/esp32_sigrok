#pragma once
#include <stdbool.h>

// Start the screen (no-op on boards without one) and its refresh task.
void display_init(void);

// state: 0 connecting, 1 connected, -1 failed. NULL strings keep the old value.
void display_set_wifi(const char *ssid, int state, const char *ip);
void display_set_client(bool connected);
void display_set_timescale(float seconds_per_div);
