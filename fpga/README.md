# The logic analyzer in the FPGA

This explains the Verilog code of the 100 MS/s logic analyzer for the LilyGO T-FPGA. How to build
and use it is in the [main README](../README.md#100-mss-logic-analyzer-in-the-fpga).

| File | What it is |
|---|---|
| `la.v` | The logic analyzer itself. Knows nothing about the board |
| `la_top.v` | Connects it to the clock, the pins and the LED |
| `pll100.v` | Makes 100.286 MHz from the 27 MHz oscillator |
| `la_top.cst` | Which signal is on which pin, and its voltage |
| `la_test.cpp`, `test.sh` | Simulation: a program that talks to `la.v` like the ESP32-S3 does |
| `build.sh` | Builds the file for the FPGA (`.fs`) with open source tools |
| `blink.v`, `blink.cst` | A first test: blinks the red LED |

The other side of the link, on the ESP32-S3, is [`main/fpga_la.c`](../main/fpga_la.c).

## Overview

```
 P5 pins 1-8 --> synchronise --> sample --> 3 steps of delay --> ring buffer --> SPI --> ESP32-S3
 GPIO4 (test) -/                    \                              ^  16384 x 8 bits
                                     \--> trigger (3 steps) --> state machine
```

Everything runs on one clock, `clk`, at 100.286 MHz: one step is 9.97 ns. In Verilog, every
`always @(posedge clk)` block does its work once per step, and all blocks work at the same time.
That is why the FPGA never misses a sample: it has nothing else to do, unlike a CPU.

## The clock (`pll100.v`)

A PLL multiplies the 27 MHz of the oscillator by 26 and divides by 7. Exactly 100 MHz is not
possible with this PLL. The firmware knows the real frequency and picks, for each point on the
screen, the sample nearest in time, so the time axis has no error that adds up.

## Taking samples

The inputs can change at any time, also just when the FPGA looks at them. Two registers in a row,
`s0` and `s1`, give such a signal time to settle.

`divn` counts down from `div`, and at zero `tick` is on for one step: a sample is taken every
`div` + 1 steps. With `div` = 0 that is every step, 100 MS/s; with 65535 about 1530 per second.

Two settings replace the inputs, for tests:

* `test`: record a counter that goes up by one with each sample. A lost or doubled sample is then
  easy to see. The firmware uses this for its self test at start.
* `use_link`: input 0 comes from GPIO4 of the ESP32-S3 instead of P5 pin 1.

## The trigger

The trigger needs two things at once:

* **Level:** all inputs selected in `mask` have the value given in `value`.
* **Edge:** an input selected in `rise` went from 0 to 1, or one in `fall` from 1 to 0. This
  compares the sample `a` with the one before it, `a_prev`. Without any edge selected, the level
  is enough.

This is too much logic to be sure of finishing in one step of 10 ns, so it is split into small
parts with registers between them (a *pipeline*). The samples go through the same number of
registers: `a`, `b`, `c`. So when `hit` is on, `c` is exactly the sample that caused it.
`va`, `vb` and `vc` travel along and tell when there is a new sample.

## Recording

`mem` is a ring buffer in the block RAM of the FPGA. `wptr` is where the next sample goes; after
the last address it starts again at 0 and overwrites the oldest sample. This makes it possible to
see what happened *before* the trigger.

| State | What happens | Goes on when |
|---|---|---|
| 0 `IDLE` | Nothing | `start` command |
| 1 `PRE` | Records the samples needed before the trigger. Triggers are ignored | `pre` samples are there |
| 2 `WAITING` | Records and overwrites, waits | trigger, or the "trigger now" command |
| 3 `POST` | Records the rest, 16383 - `pre` samples | the buffer is full |
| 4 `DONE` | Stops, so nothing is overwritten | next `start` command |

At the end `wptr` points to the oldest sample, and the trigger is always sample number `pre`.
The red LED is on in the states `PRE` and `WAITING`.

## Reading it out: SPI

The ESP32-S3 is the SPI master (mode 0, highest bit first). The FPGA does not use the SPI clock as
a clock. It samples `sck`, `cs_n` and `mosi` with its own 100 MHz and looks for edges
(`sck_rise`, `sck_fall`). This keeps everything on one clock, but limits the SPI clock to about a
tenth of it.

* On a rising edge a bit is shifted into `rx`. After 8 bits `got` is on for one step.
* On a falling edge the next bit goes out on `miso`, or the first bit of the next byte (`next`).

The first byte after `cs_n` goes low is the command:

| Command | Then | Meaning |
|---|---|---|
| `9F` | read 4 bytes | `'L' 'A'`, version, log2 of the buffer size |
| `02` | write 9 bytes | flags, divider (2), mask, value, rise, fall, pretrigger (2) |
| `06` | | start |
| `07` | | trigger now |
| `04` | | stop |
| `05` | read 1 byte | state, see above |
| `03` | read 16384 bytes | the samples, oldest first. Only in state `DONE` |

While `cs_n` is high, `rptr` is set to the oldest sample. It moves on with every byte read, so the
same recording can be read more than once.

## How fast is it?

| | |
|---|---|
| Highest sample rate | 100.286 MS/s on 8 inputs, 9.97 ns per sample |
| Clock the timing report allows | about 154 MHz (100.3 needed) |
| Recording time at full speed | 163 us (16384 samples) |
| SPI clock | 8 MHz. On one board there were no errors up to 13.3 MHz, and it failed at 16 MHz |
| Reading all samples | 16.4 ms |
| Size | 8 of 10 blocks of RAM, less than 10 % of the logic |

So a recording takes 0.16 ms and reading it 16 ms: 100 MS/s is reached in bursts, not continuously.
A signal between two recordings is missed. For a good picture, use at least 10 samples per bit,
which means up to 10 Mbaud.

## Tests

`./test.sh` simulates `la.v`: the counter at several speeds and pretrigger lengths, a pulse of a
single sample, edges together with levels, the test wire, "trigger now" and stop.

On a real T-FPGA the self test and a UART signal of up to 8 Mbaud over GPIO4 worked. Signals
from outside on P5 have not been tested yet.
