// Logic analyzer in the FPGA of the LilyGO T-FPGA (fpga/la.v): 8 inputs on P5, up to 100 MS/s
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define FPGA_LA_SAMPLES 16384
#define FPGA_LA_CLOCK   (27e6 * 26 / 7)     // 100.286 MHz

typedef struct {
    bool     test;                  // record a counter instead of the inputs
    bool     link;                  // input 0 is FPGA_TEST_PIN instead of P5 pin 1
    uint16_t divider;               // sample rate = FPGA_LA_CLOCK / (divider + 1)
    uint8_t  mask, value;           // trigger: inputs in mask equal value ...
    uint8_t  rise, fall;            // ... and an edge on any of these
    uint16_t pretrigger;            // 1..FPGA_LA_SAMPLES - 2
} fpga_la_config_t;

typedef enum { FPGA_LA_IDLE, FPGA_LA_PRETRIGGER, FPGA_LA_WAITING, FPGA_LA_TRIGGERED, FPGA_LA_DONE } fpga_la_state_t;

esp_err_t fpga_la_init(void);       // ESP_ERR_NOT_FOUND when la_top.fs is not loaded
esp_err_t fpga_la_start(const fpga_la_config_t *cfg);
esp_err_t fpga_la_force(void);
esp_err_t fpga_la_state(fpga_la_state_t *state);
esp_err_t fpga_la_read(uint8_t *buf);       // FPGA_LA_SAMPLES bytes of DMA memory
bool fpga_la_self_test(void);       // result in the log

// What the scope uses for D0-D7 (:LA:FPGA)
typedef enum { FPGA_LA_OFF, FPGA_LA_ON, FPGA_LA_TEST } fpga_la_mode_t;
bool fpga_la_set_mode(fpga_la_mode_t mode);     // false without the logic analyzer
fpga_la_mode_t fpga_la_get_mode(void);
