#pragma once
#include <stdbool.h>

typedef enum { SIGGEN_SINE, SIGGEN_SQUARE, SIGGEN_RAMP, SIGGEN_DC } siggen_func_t;

typedef struct {
    siggen_func_t func;
    float freq, vpp, offset;
    bool on;
} siggen_state_t;

void siggen_init(void);
// ch is 1-based, as in :SOURce1 / :SOURce2
void siggen_set_func(int ch, siggen_func_t f);
void siggen_set_freq(int ch, float hz);
void siggen_set_vpp(int ch, float vpp);
void siggen_set_offset(int ch, float volts);
void siggen_set_output(int ch, bool on);
bool siggen_get(int ch, siggen_state_t *s);

// Test signals (UART, PWM), see app_main.c
void test_outputs_set(bool on);
bool test_outputs_get(void);
void test_baud_set(int baud);          // 300 .. 1000000
int  test_baud_get(void);

const char *siggen_func_name(siggen_func_t f);
