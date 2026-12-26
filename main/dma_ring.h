// Searching and copying in the ring buffer of digital_dma.c. No hardware access,
// so this can be compiled and tested on a PC.
//
// Positions are absolute sample numbers since the start of the DMA; sample p is
// at p % size. Two 16-bit samples share a word; 'swap' tells that the first one
// is in the upper half.
#pragma once
#include <stdint.h>
#include <stdbool.h>

static inline uint32_t ring_word(const uint32_t *ring, uint32_t words, int64_t wpos, bool swap)
{
    uint32_t w = ring[wpos % words];
    return swap ? (w >> 16) | (w << 16) : w;        // first sample now in the lower half
}

// First edge at from <= p < to: bits in 'up' rising or bits in 'down' falling, between
// sample p - 1 and p. 'from' is rounded up and 'to' down to even numbers. -1 if none.
static inline int64_t ring_find_edge(const uint32_t *ring, uint32_t words, bool swap,
                                     int64_t from, int64_t to, uint16_t up, uint16_t down)
{
    const uint32_t mu = up | (uint32_t)up << 16, md = down | (uint32_t)down << 16;
    int64_t w = (from + 1) / 2;
    const int64_t end = to / 2;
    if (w >= end) return -1;
    uint32_t first = ring_word(ring, words, w, swap);
    uint32_t prev = w > 0 ? ring_word(ring, words, w - 1, swap) : first << 16;
    uint32_t idx = w % words;
    for (; w < end; w++) {
        uint32_t cur = ring[idx];
        if (swap) cur = (cur >> 16) | (cur << 16);
        if (++idx == words) idx = 0;
        const uint32_t before = (cur << 16) | (prev >> 16);
        const uint32_t hit = (cur & ~before & mu) | (~cur & before & md);
        if (hit) return 2 * w + ((hit & 0xffff) ? 0 : 1);
        prev = cur;
    }
    return -1;
}

// Copy samples from..from+n-1
static inline void ring_copy(const uint32_t *ring, uint32_t words, bool swap,
                             int64_t from, uint16_t *dst, int n)
{
    const uint16_t *r = (const uint16_t *)ring;
    const uint32_t size = words * 2, x = swap ? 1 : 0;
    uint32_t p = from % size;
    while (n-- > 0) {
        *dst++ = r[p ^ x];
        if (++p == size) p = 0;
    }
}
