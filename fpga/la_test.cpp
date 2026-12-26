// Simulates la.v and talks to it over SPI like the ESP32-S3 does. Run with ./test.sh
#include "build/la_sim.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <functional>
typedef std::vector<uint8_t> bytes;
static cxxrtl_design::p_la t;
static uint64_t cycle;
static std::function<uint8_t(uint64_t)> source = [](uint64_t) { return 0; };
static int fails, HALF = 5, LATE;           // SPI clock = clk / 10, MISO read LATE clocks after SCK rises

static void clk(int n = 1) {
    while (n--) {
        t.p_in.set<uint8_t>(source(cycle++));
        t.p_clk.set<bool>(false); t.step();
        t.p_clk.set<bool>(true);  t.step();
    }
}
static bytes spi(bytes out, size_t extra = 0) {
    bytes in;
    t.p_cs__n.set<bool>(false); clk(HALF);
    for (size_t i = 0; i < out.size() + extra; i++) {
        uint8_t o = i < out.size() ? out[i] : 0, v = 0;
        for (int b = 7; b >= 0; b--) {
            t.p_mosi.set<bool>(o >> b & 1); clk(HALF);
            if (!LATE) v = v << 1 | t.p_miso.get<bool>();
            t.p_sck.set<bool>(true);
            for (int k = 1; k <= HALF; k++) {
                clk();
                if (k == LATE) v = v << 1 | t.p_miso.get<bool>();
            }
            t.p_sck.set<bool>(false);
        }
        in.push_back(v);
    }
    clk(HALF); t.p_cs__n.set<bool>(true); clk(20);
    return bytes(in.begin() + out.size(), in.end());
}
static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok  " : "FAIL", what); fails += !ok; }
static int state() { return spi({0x05}, 1)[0]; }
static bool wait_for(int s) { for (int i = 0; i < 4000; i++) { if (state() == s) return true; clk(1000); } return false; }
static void config(int test, int div, int mask, int val, int rise, int fall, int pre) {
    auto B = [](int v) { return (uint8_t)v; };
    spi({2, B(test), B(div >> 8), B(div), B(mask), B(val), B(rise), B(fall), B(pre >> 8), B(pre)});
}
static bool counts(const bytes &d) {
    for (size_t i = 1; i < d.size(); i++) if (d[i] != (uint8_t)(d[i - 1] + 1)) return false;
    return true;
}
int main() {
    const size_t N = 16384;
    t.p_cs__n.set<bool>(true); t.p_rst.set<bool>(true); clk(5); t.p_rst.set<bool>(false); clk(5);
    check(spi({0x9F}, 4) == bytes({'L', 'A', 2, 14}), "ID");
    check(state() == 0, "idle after start");

    for (int late : {0, 1}) for (int half : {5, 6, 13}) {
        HALF = half; LATE = late * half;            // at the rising or at the falling edge
        config(true, 0, 0xff, 0x5a, 0, 0, 1000); spi({6});
        check(wait_for(4), "counter, every clock: done");
        bytes d = spi({3}, N);
        check(counts(d), "  no sample lost or doubled");
        check(d[1000] == 0x5a, "  trigger at sample 1000");
        check(spi({3}, N) == d, "  second read is the same");
    }
    LATE = 0;
    for (int pre : {1, 8192, 16382}) for (int div : {0, 1, 7}) {
        config(true, div, 0xff, 0xc3, 0, 0, pre); spi({6});
        bool done = wait_for(4); bytes d = spi({3}, N);
        char s[80]; snprintf(s, sizeof s, "divider %d, pretrigger %d", div, pre);
        check(done && counts(d) && d[pre] == 0xc3, s);
    }
    // One pulse of 10 ns on D3, much later than the start
    uint64_t t0 = cycle + 60000;
    source = [&](uint64_t c) { return (uint8_t)(0x81 | (c == t0 ? 8 : 0)); };
    config(false, 0, 0, 0, 8, 0, 4000); spi({6}); clk(20000);
    check(state() == 2, "waits for the edge");
    check(wait_for(4), "edge found");
    bytes d = spi({3}, N); int bad = 0;
    for (size_t i = 0; i < N; i++) bad += d[i] != (i == 4000 ? 0x89 : 0x81);
    check(!bad, "  a 10 ns pulse is one sample, at the trigger");
    // Falling edge of D0, but only while D7 is high
    source = [&](uint64_t c) { return (uint8_t)((c / 50 & 1) | (c / 5000 & 1) << 7); };
    config(false, 0, 0x80, 0x80, 0, 1, 500); spi({6});
    check(wait_for(4), "falling edge of D0 while D7 = 1");
    d = spi({3}, N);
    check(d[499] == 0x81 && d[500] == 0x80, "  at the right sample");
    // The test wire instead of D0
    source = [](uint64_t c) { t.p_link.set<bool>(c / 700 & 1); return 0x80; };
    config(2, 0, 0, 0, 1, 0, 100); spi({6});
    check(wait_for(4), "rising edge of the test wire");
    d = spi({3}, N);
    check(d[99] == 0x80 && d[100] == 0x81 && d[799] == 0x81 && d[800] == 0x80, "  at the right sample");
    // No trigger: stop, and force
    source = [](uint64_t) { return 0x42; };
    config(false, 0, 0, 0, 1, 0, 100); spi({6}); clk(5000); check(state() == 2, "no trigger: still waiting");
    spi({7}); check(wait_for(4), "forced trigger");
    spi({6}); clk(1000); spi({4}); check(state() == 0, "stop");
    printf(fails ? "%d FAILED\n" : "all tests passed\n", fails);
    return fails != 0;
}
