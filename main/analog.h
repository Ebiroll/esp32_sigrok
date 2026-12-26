#ifndef __ESP32_ANALOG
#define __ESP32_ANALOG

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app-config.h"         // NUM_SAMPLES

typedef enum TrigState {
    Triggered,
    Auto,
    Running,
    Waiting,
    Stopped
} TrigState_t;

typedef enum TrigType {
    Pos,
    Neg,
    RiseFall,
    Invalid
} TrigType_t;

typedef enum { SWEEP_AUTO, SWEEP_NORMAL, SWEEP_SINGLE } sweep_t;

// Trigger sources: CH1, CH2, then D0..D15
#define TRIG_SRC_CH1 0
#define TRIG_SRC_CH2 1
#define TRIG_SRC_D0  2

TrigState_t get_trig_state(void);
void trig_set_source(int src);
int trig_get_source(void);
void trig_set_slope(TrigType_t slope);
TrigType_t trig_get_slope(void);
void trig_set_level(float volts);
float trig_get_level(void);
void trig_set_sweep(sweep_t s);
sweep_t trig_get_sweep(void);
void trig_set_holdoff(float seconds);   // :TRIGger:HOLDoff
float trig_get_holdoff(void);
void trig_force(void);                  // :TFORce
void trig_level_50(void);               // :TLHAlf
void set_time_offset(float seconds);    // screen centre relative to trigger
float get_time_offset(void);
float get_xorigin(void);                // time of first sample relative to trigger

void chan_set_display(int ch, bool on); // ch 0 = CH1, 1 = CH2
bool chan_get_display(int ch);
void chan_set_invert(int ch, bool inv);
bool chan_get_invert(int ch);

float measure_frequency(int src);       // src as for the trigger, Hz (0 if unknown)
float get_achieved_rate(void);          // real samples/s of the last capture

uint8_t *get_values(void);              // CH1 in Rigol byte format
uint8_t *get_values_ch(int ch);         // ch 0 = CH1, 1 = CH2
uint16_t *get_digital_values(void);     // D0..D15
void logic_pin_restore(int gpio);       // make a shared pin a logic input (or just floating) again
#if CONFIG_BOARD_LILYGO_T_FPGA
bool logic_use_fpga(int mode);           // fpga_la_mode_t, false if it can't
#endif
int logic_pin_gpio(int bit);            // GPIO of D0..D15, -1 if not connected to a pin

void setTimescale(float scale);
void set_mem_depth(int depth);
int get_mem_depth(void);
void start_sampling(bool single);
void stop_aquisition(void);
bool samples_finnished(void);

typedef struct {
    uint32_t seq;                       // counts the captures
    int samples;
    float interval;                     // s between two samples
    float xorigin;                      // time of the first sample relative to the trigger
    float rate;                         // samples/s that were really taken
} capture_info_t;
void get_capture_info(capture_info_t *info);    // of the published capture, lock it first

uint32_t get_capture_count(void);
void set_sigrok_client(bool on);        // see analog.c
void stop_and_wait(void);               // stop_aquisition(), returns when the last capture is published
int64_t get_sample_period_ns(void);
void capture_lock(void);                // the published capture does not change until unlocked
void capture_unlock(void);
int get_last_sample_count(void);

extern float ch1_scale_value;
extern float ch1_offset_value;
extern float ch2_scale_value;
extern float ch2_offset_value;

#endif
