// Continuous sampling of the 16 logic inputs with DMA (classic ESP32: I2S0, ESP32-S31: PARLIO).
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "app-config.h"

#if CONFIG_IDF_TARGET_ESP32
#define DMA_BLOCK      512                      // samples per DMA descriptor
#define DMA_MAX_BLOCKS 64
#define DMA_SLOWEST_NS 20000                    // longest sample period of the hardware
#else
#define DMA_BLOCK      2048                     // at least what the driver puts in one descriptor
#define DMA_MAX_BLOCKS 15                       // the end-of-data counter goes to 65535 bytes
#define DMA_SLOWEST_NS 5000                     // clock divider, slower captures skip samples
#endif
#define DMA_BLOCKS(samples) ((samples) / DMA_BLOCK < DMA_MAX_BLOCKS ? (samples) / DMA_BLOCK : DMA_MAX_BLOCKS)
#define DMA_MIN_NS    50                        // 20 MS/s, the fastest that is tried
#define DMA_MAX_NS    20000                     // slower captures don't need it

// Tries out the hardware, once. 'ring' has room for 'samples' and is aligned to 64 bytes.
// The first DMA_BLOCKS(samples) * DMA_BLOCK of them are used.
// pins[n] is the GPIO of bit n, -1 for none. False: does not work here, use the CPU.
bool dma_init(uint32_t *ring, int samples, const int8_t pins[16]);

bool dma_start(int period_ns);                  // keeps sampling until dma_stop()
void dma_stop(void);
int  dma_period(void);                          // ns, 0 when stopped
int  dma_min_period(void);                      // ns, the fastest that dma_init() found to work

// Number of samples since dma_start(). *oldest: first one that is still in the ring.
int64_t dma_poll(int64_t *oldest);
int64_t dma_stop_poll(int64_t *oldest);         // the same, and stops the DMA first
bool dma_swapped(void);                         // for the functions in dma_ring.h
