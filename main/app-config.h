/// CHANGE CONFIGURATION HERE!!
#pragma once
#include "sdkconfig.h"

#undef SUMP_OVER_UART
#define  SCPI_ON_NETWORK 1
//#define  SUMP_ON_NETWORK 1
#undef  DEBUG_SUMP
//#define DEBUG_LOG_ENABLE 1
//#define OTA_RUN_SERVER 1

// Test signals, on pins of their own: jumper them to any logic input. They must
// not share a pin with a logic input, or the jumper would short two outputs.
#define UART_TEST_OUTPUT 1      // "sump UUU" on UART_OUTPUT_PIN
#define UART_TEST_BAUD  2400    // at power-up, see :TEST:BAUD. CH1/CH2 are too slow for more
#if CONFIG_BOARD_LILYGO_T_FPGA
#define PWM_TEST_OUTPUT 0       // on the board tested, GPIO48 is connected to GPIO1, the CS of the FPGA
#else
#define PWM_TEST_OUTPUT  1      // square wave from LEDC on PULSE_PIN
#endif
#define PWM_TEST_FREQ_HZ 100

#if CONFIG_IDF_TARGET_ESP32S31
// ---------------------------------------------------------------------------
// ESP32-S31 (ESP-Mosaico board), on the two 16-pin expansion headers.
// Left header (H0) pin -> GPIO:  1:55 2:53 3:19 4:48 5:18 6:13 7:17 8:12
//                                9:16 10:14 11:15 12:4(DAC) 13:33 14:1 15:34 16:0
// Right header (H1) pin -> GPIO: 1:49 2:46 3:52 4:47 5:54 6:11 7:37 8:10
//                                9:40 10:39 11:38 12:5(DAC) 13:59 14:1 15:58 16:0
// ---------------------------------------------------------------------------
#define LOGIC_PINS { 18, 13, 17, 12, 16, 14, 15, 19,   /* D0-D7:  left 5-11, 3 */ \
                     11, 10, 39, 38, 37, 40, 55, 53 }  /* D8-D15: right 6,8,10,11,7,9, left 1,2 */
#define PULSE_PIN       54      // PWM test output, right header pin 5
#define UART_OUTPUT_PIN 48      // UART test output, left header pin 4
#define UART_RX_PIN     -1
#define ANALOG_CH1_GPIO 46      // right header pin 2, ADC1 channel 4
#define ANALOG_CH1_UNIT ADC_UNIT_1
#define ANALOG_CH1_CHAN ADC_CHANNEL_4
#define ANALOG_CH2_GPIO 47      // right header pin 4, ADC1 channel 5
#define ANALOG_CH2_CHAN ADC_CHANNEL_5

#define NUM_SAMPLES     20000   // capture buffer, 10 bytes of RAM per sample
#define DIGITAL_DMA     1       // 20 MS/s, see digital_dma.c
#define SAMPLER_CORE    0       // see start_sampling()

// Signal generator on the DAC (:SOURce1 / :SOURce2)
#define SIGGEN_CHANNELS 2
#define DAC1_GPIO       4       // left header pin 12
#define DAC2_GPIO       5       // right header pin 12

#define PIN_HELP_LOGIC1 "D0-7 L5-L11,L3  D8-15 R6,8,10,11,7,9,L1,2"
#define PIN_HELP_ANALOG "CH1 R2(IO46) CH2 R4(IO47) 0-2V GEN L12,R12"
#define PIN_HELP_TEST   "Test out: L4 UART 2400Bd, R5 PWM 100Hz"

// CO5300 480x480 AMOLED on QSPI
#define USE_DISPLAY     1
#define LCD_HOST        SPI2_HOST
#define LCD_PIN_CS      50
#define LCD_PIN_SCK     42
#define LCD_PIN_D0      36
#define LCD_PIN_D1      51
#define LCD_PIN_D2      35
#define LCD_PIN_D3      9
#define LCD_PIN_RST     -1
#define LCD_WIDTH       480
#define LCD_HEIGHT      480
#define LCD_X_OFFSET    0

#elif CONFIG_IDF_TARGET_ESP32S3
// ---------------------------------------------------------------------------
// ESP32-S3 (ESP32-S3-DevKitC-1 and similar). Avoids flash and PSRAM (26-37),
// USB (19, 20), the console (43, 44), strapping pins (0, 3, 45, 46) and the
// RGB LED (38 or 48). No screen, and the S3 has no DAC, so no generator.
// ---------------------------------------------------------------------------
#if CONFIG_BOARD_LILYGO_T_FPGA
// LilyGO T-FPGA on its carrier board. D0-D7 are pins 1-8 of connector P6, the rest is on P8.
// Not usable: 1-6 go to the FPGA, 38-40 to the power chip, 46 to the blue LED.
#define LOGIC_PINS { 18, 21, 16, 17, 12, 10, 14, 13,   /* D0-D7:  P6 pins 1-8 */ \
                     11, 15, 8, -1, -1, -1, -1, -1 }   /* D8-D10: P8 pins 1, 2, 6 */
#define UART_OUTPUT_PIN 47      // UART test output, P8 pin 8
#define PULSE_PIN       48      // PWM test output, P8 pin 5
#define ANALOG_CH1_GPIO 7       // P8 pin 3
#define ANALOG_CH1_CHAN ADC_CHANNEL_6
#define ANALOG_CH2_GPIO 9       // P8 pin 4
#define ANALOG_CH2_CHAN ADC_CHANNEL_8
#define PMU_SDA_PIN     38
#define PMU_SCL_PIN     39
#define FPGA_CS_PIN     1       // link to the FPGA. 5 goes there too, but is tied to 3
#define FPGA_SCK_PIN    2
#define FPGA_MOSI_PIN   3
#define FPGA_MISO_PIN   6
#define FPGA_TEST_PIN   4       // the UART test signal, for :LA:FPGA TEST
#define UART_TEST_MAX_BAUD 8000000      // the RMT repeats pulses at 10 MBaud
#else
#define LOGIC_PINS { 4, 5, 6, 7, 15, 16, 17, 18,      /* D0-D7 */ \
                     8, 9, 10, 11, 12, 13, 14, 21 }    /* D8-D15 */
#define UART_OUTPUT_PIN 40      // UART test output
#define PULSE_PIN       41      // PWM test output
#define ANALOG_CH1_GPIO 1
#define ANALOG_CH1_CHAN ADC_CHANNEL_0
#define ANALOG_CH2_GPIO 2
#define ANALOG_CH2_CHAN ADC_CHANNEL_1
#endif
#define UART_RX_PIN     -1
#define ANALOG_CH1_UNIT ADC_UNIT_1
#define NUM_SAMPLES     14000
#define FAST_DIGITAL    1       // all logic pins are below GPIO32, see capture_fast()
#if CONFIG_FREERTOS_UNICORE
#define SAMPLER_CORE    0
#else
#define SAMPLER_CORE    1       // Wi-Fi runs on core 0
#endif
#define SIGGEN_CHANNELS 0
#define USE_DISPLAY     0

#elif CONFIG_IDF_TARGET_ESP32
// ---------------------------------------------------------------------------
// Classic ESP32 (original wiring): Dn = GPIO(13 + n), where that pin exists.
// No screen. The DAC pins (25, 26) are shared with logic inputs D12, D13.
// ---------------------------------------------------------------------------
#define LOGIC_PINS { 13, 14, 15, 16, 17, 18, 19, -1, \
                     21, 22, 23, -1, 25, 26, 27, -1 }   // D0..D15
#define UART_OUTPUT_PIN 4       // UART test output
#define UART_RX_PIN     -1
#define PULSE_PIN       32      // PWM test output
#define ANALOG_CH1_GPIO 36
#define ANALOG_CH1_UNIT ADC_UNIT_1
#define ANALOG_CH1_CHAN ADC_CHANNEL_0
#define ANALOG_CH2_GPIO 39
#define ANALOG_CH2_CHAN ADC_CHANNEL_3
#define NUM_SAMPLES     10240   // leaves about 100 kB for Wi-Fi
#define FAST_DIGITAL    1       // all logic pins are below GPIO32, see capture_fast()
#define DIGITAL_DMA     1       // 20 MS/s, see digital_dma.c. NUM_SAMPLES must be a multiple of 256
#if CONFIG_FREERTOS_UNICORE
#define SAMPLER_CORE    0
#else
#define SAMPLER_CORE    1       // Wi-Fi runs on core 0
#endif
#define SIGGEN_CHANNELS 2       // the pins are logic inputs until the output is switched on
#define DAC1_GPIO       25      // also D12
#define DAC2_GPIO       26      // also D13
#define USE_DISPLAY     0

#else
#error "No pins defined for this chip: add a section for it in app-config.h"
#endif

#define SCPI_PORT 5555
#define SCPI_RIGOL_PORT 5556   // the same for sigrok's tcp-rigol: replies start with their length

#ifndef UART_TEST_MAX_BAUD
#define UART_TEST_MAX_BAUD 1000000
#endif
