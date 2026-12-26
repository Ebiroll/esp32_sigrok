![ESP Code Build](https://github.com/Ebiroll/esp32_sigrok/workflows/ESP%20Code%20Build/badge.svg)

# Sigrok esp 32 

A SUMP compatible logic analyser for the esp32, for use with i.e sigrok
https://en.wikipedia.org/wiki/Sigrok

For digital input, an Open bench logic sniffer is emulated. (ols)
A Rigol DS scope (rigol-ds) is emulated in order to allow sampling of analouge input.
Use pulseview to get the graphical input.

![UART decoded from CH1 in DSRemote](dsremote_uart.png)

*A classic ESP32 connected to [DSRemote](#dsremote) over Wi-Fi. The UART test output
(GPIO4, 2400 baud) is wired to analog input CH1 (GPIO36). sigrok's UART decoder, running
on the PC, reads "sum", the start of the test text "sump UUU". Below it are the logic
inputs with their ESP32 pin names.*

# Supported chips

One source tree builds for all three chips; `main/app-config.h` picks the pins
and features with `#if CONFIG_IDF_TARGET_...`. They need ESP-IDF 6.

| | Classic ESP32 | ESP32-S3 | ESP32-S31 (Mosaico) |
|---|---|---|---|
| Analog CH1 / CH2 | GPIO36 / GPIO39, 0-3.1 V | GPIO1 / GPIO2, 0-3.1 V | GPIO46 / GPIO47, 0-2 V |
| Logic inputs | 13 (Dn = GPIO 13+n; no D7, D11, D15) | 16 | 16 |
| UART test output | GPIO4 | GPIO40 | GPIO48 (left header pin 4) |
| PWM test output | GPIO32 | GPIO41 | GPIO54 (right header pin 5) |
| Capture buffer | 10240 samples | 14000 samples | 20000 samples |
| Signal generator | GPIO25 / GPIO26 (instead of D12 / D13) | no (no DAC) | GPIO4 / GPIO5 |
| Screen | no | no | yes |

The non-standard query `:LA:PINS?` returns the pin names of D0-D15, separated by
commas (`-` = no pin). DSRemote uses it for ESP32 -> "Show ESP32 pin names".
`:SYSTem:PINS?` returns the other pins, e.g. `CH1=GPIO36,CH2=GPIO39,MDEP=10240,GEN1=GPIO25,...`;
MDEP is the largest memory depth (`:ACQ:MDEP <samples>|AUTO`, AUTO = 1400).

Ways of sampling, chosen automatically:

| When | How | Speed |
|---|---|---|
| CH1 or CH2 is on, or is the trigger source | Every sample waits for the ADC | 10-20 kS/s |
| Logic only, classic ESP32, 2 ms/div and faster | DMA, without a break (`main/digital_dma.c`) | up to 20 MS/s (tested on an ESP32 rev 1.0) |
| Logic only, ESP32-S31, 2 ms/div and faster | DMA with the parallel input PARLIO (`main/digital_dma.c`) | up to 20 MS/s (**not yet tested on a real board**) |
| Logic only, LilyGO T-FPGA | The FPGA samples (`fpga/la.v`) | up to 100 MS/s (tested with a signal from the ESP32-S3) |
| Logic only, ESP32-S3 (on the classic ESP32 only if the DMA self test fails) | Tight loop on core 1 (`capture_fast()`) | up to about 4 MS/s |

"Logic only" means CH1 and CH2 off and D0-D15 as the trigger source. When a time
scale asks for more than this, samples are repeated and DSRemote shows the real rate
in yellow.

`:TRIGger:HOLDoff <s>` ignores edges for that long after a trigger. For a message that
repeats, use a bit more than its length (0.04 for the UART test signal), so that the
picture always starts at its first byte.

`:WAVeform:FRAMe? <mask>[,<seq>]` (non-standard) returns the status and all channels of one
capture in a single reply, see `wav_frame()` in `main/scpi-def.c`. DSRemote uses it, which
makes the screen update several times faster.

A generator pin is only driven while its output is on (`:SOURce1:OUTPut ON`).
`:TEST:OUTPut OFF` switches the UART and PWM test signals off and lets their pins float.

# Wi-Fi setup

If the network cannot be reached, the firmware lists the networks it finds on
the serial console (115200 baud, e.g. `idf.py monitor`). Type the number of
yours and then its password; `m` lets you type the name of a hidden network and
`r` scans again. The choice is saved in
flash once it has connected, and used at every start after that. If nobody
answers for 30 s, the known network is tried again. The menuconfig values are
only used until something has been saved. The password is stored unencrypted;
`idf.py erase-flash` removes it.

# Without Wi-Fi: over the USB cable

On the ESP32-S3, the scope also works over its own USB port (the one of the chip, not of a separate
USB-to-serial converter). On the PC (Linux or macOS, needs only Python 3):

```
tools/usb_scope.py              # or with the port: tools/usb_scope.py /dev/ttyACM0
```

It shows the log, and what you type goes to the board. So **the Wi-Fi menu above works here too**,
as in any other serial terminal. While it runs, connect DSRemote to the address `127.0.0.1`, or
PulseView to `tcp-rigol/127.0.0.1/5556`.

* While a client is connected, the port carries only its data: no log and no Wi-Fi menu. Both are
  back when it disconnects, and 5 s after the program or the cable is gone.
* Close other serial terminals first. The rule of one client at a time holds here too, together
  with Wi-Fi.
* On a T-FPGA, about 97 frames per second of 1400 logic samples were read, for 75 s without an error.
  The ESP32-S31 has the same code, but it has **not been tested** there. The classic ESP32 has no
  such USB port.

How the port is switched is described in `main/usb_scpi.c`.

# Testing the logic inputs and the protocol decoder

The UART test output sends "sump UUU" at 2400 baud, 8N1, about 14 times a
second. Connect it with a jumper to any logic input, one after the other, and in
DSRemote use 5 ms/div with the UART decoder on that channel (2400 baud): it shows
`73 75 6D 70 20 55 55 55` (or "sump UUU" with the data format ascii). It can also be
connected to CH1 or CH2, as in the picture at the top.

To test the fast DMA sampling, choose 115200 baud with ESP32 -> Test signal speed in
DSRemote (SCPI: `:TEST:BAUD 115200`; 300 to 1000000, until the next restart). Turn CH1 and
CH2 off, trigger on the logic input (falling edge), and use 50 or 100 us/div and 115200 baud
in the decoder. CH1 and CH2 sample at about 20 kS/s, which is too slow for this.

Never connect the two test outputs to each other. In the emulator they are already wired: ESP32 and S3 UART to D4 and PWM to D2, S31 UART
to D15 and PWM to D14.

# Classic ESP32

```
. ~/esp/esp-idf/export.sh
idf.py -B build-esp32 -DIDF_TARGET=esp32 -DSDKCONFIG=build-esp32/sdkconfig menuconfig   # optional: default Wi-Fi
idf.py -B build-esp32 -DSDKCONFIG=build-esp32/sdkconfig -p /dev/ttyUSB0 flash monitor
```

The IP address to give DSRemote is printed in the monitor (`got ip: ...`).

# ESP32-S3

Pins chosen for an ESP32-S3-DevKitC-1; change them in `main/app-config.h`.

| D0-D7 | D8-D15 |
|---|---|
| GPIO4, 5, 6, 7, 15, 16, 17, 18 | GPIO8, 9, 10, 11, 12, 13, 14, 21 |

```
. ~/esp/esp-idf/export.sh
idf.py -B build-s3 -DIDF_TARGET=esp32s3 -DSDKCONFIG=build-s3/sdkconfig build
idf.py -B build-s3 -DSDKCONFIG=build-s3/sdkconfig -p /dev/ttyUSB0 flash monitor
```

# LilyGO T-FPGA (ESP32-S3 with a Gowin FPGA)

This board needs its own build, because the ESP32-S3 pins 1-6 go to the FPGA:

```
idf.py -B build-tfpga -DIDF_TARGET=esp32s3 -DSDKCONFIG=build-tfpga/sdkconfig \
       -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.tfpga" build flash monitor
```

| Function | Pin on the carrier board (GPIO) |
|---|---|
| D0-D7 | P6 pins 1-8 (IO18,21,16,17,12,10,14,13) |
| D8-D10 | P8 pins 1, 2, 6 (IO11,15,8) |
| CH1 / CH2 analog, 0-3.1 V | P8 pin 3 (IO7) / P8 pin 4 (IO9) |
| Test output | P8 pin 8 (IO47) = UART. Leave P8 pin 5 (IO48) open |

At power-up the firmware switches on the supplies of the FPGA (`main/board_power.c`). The log
then says `power: FPGA power on`. On a real board the
FPGA power, `blink`, the first SCPI replies and the logic analyzer below work.

**FPGA signals: P5 takes 3.3 V, but P3 only 1.8 V.** The pins of P3 share their supply with
the RAM inside the FPGA. The firmware does not change the battery charger settings.

The FPGA can be programmed with open source tools. `fpga/build.sh blink` builds an example that
blinks the red LED. The [OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) has all
the tools, for Linux and Windows. openFPGALoader must be 0.13 or newer to know this board:

```
openFPGALoader -b lilygo-t-fpga blink.fs
```

### 100 MS/s logic analyzer in the FPGA

`fpga/la.v` records 8 inputs into 16384 samples, at 100.286 MS/s or slower, with a level and edge
trigger. `main/fpga_la.c` reads it out over SPI. **[How the Verilog code works](fpga/README.md)** is
explained in a separate file.

![8 Mbaud UART in DSRemote](dsremote_fpga.png)

*8 Mbaud UART, sampled by the FPGA at 100 MS/s on a real T-FPGA. DSRemote was
connected [over the USB cable](#without-wi-fi-over-the-usb-cable).*

How fast this is:

* The FPGA takes a sample of all 8 inputs every 10 ns. That is 25 times faster than the ESP32-S3
  can do alone (about 4 MS/s).
* One bit at 8 Mbaud lasts 125 ns, so there are 12 to 13 samples per bit. The whole text "sump UUU",
  8 bytes, takes 10 us; one division in the picture is 1 us.
* A recording has 16384 samples: 163 us at full speed, or longer at a lower rate.
* Reading a recording into the ESP32-S3 takes 16 ms, so there is a gap between recordings. With
  the test signal, which is sent about 14 times a second, all 14 per second were captured.

At start the firmware lets the FPGA record a counter 20 times and checks every sample
(`fpga: self test ok`). After that the FPGA samples D0-D7 whenever CH1 and CH2 are off and a
logic input is the trigger source:

| SCPI | D0-D7 |
|---|---|
| `:LA:FPGA ON` (default when the FPGA is loaded) | P5 pins 1-8. They read 0 while CH1 or CH2 is on |
| `:LA:FPGA TEST` | as ON, but D0 is the UART test signal, over a wire inside the board |
| `:LA:FPGA OFF` | the pins of the ESP32-S3, as without FPGA |

With `TEST`, 100 of 100 messages were right at each of 115200, 1M, 2M, 5M and 8M baud
(`:TEST:BAUD`). Signals from outside on P5 have not been tested yet,
see [the test with one wire](#test-with-one-wire-p8-to-p5).

```
cd fpga
./test.sh                                 # simulation
./build.sh la_top 100.3 "la.v pll100.v"   # -> build/la_top.fs
openFPGALoader -b lilygo-t-fpga build/la_top.fs     # then reset the ESP32-S3
```

Link between the chips, measured on one board: GPIO1-FPGA pin 39, 2-44, 3-41, 4-43, 6-42.
On this board GPIO5 (FPGA pin 40) is connected to GPIO3, and GPIO48 (P8 pin 5) to GPIO1. So GPIO5
is not used, and there is no PWM test output.

D0-D7 are P5 pins 1-8 (3.3 V only), pins 9 and 10 are GND.

#### Test with one wire: P8 to P5

This checks the inputs on P5 with a real signal. The ESP32-S3 sends the text "sump UUU" as a
2400 baud UART on P8, one wire brings it to P5, the FPGA samples it and DSRemote decodes it.

**Status: this test has not been done yet.** So far the FPGA has only sampled the signal from the
wire inside the board (`:LA:FPGA TEST`).

![One wire from P8 pin 8 to P5 pin 1](tfpga_p8_to_p5.png)

*Drawn from LilyGO's board file. Go by the names printed on the board.*

**Before connecting:** unplug USB. Do not mix up P5 and P3: they look the same, but P3 only takes
1.8 V and this signal is 3.3 V, which can damage the FPGA. Stay away from pins 11 and 12 (supply).

1. Connect P8 pin 8, printed "47", to P5 pin 1, printed "R2A". No ground wire is needed, both
   are on the same board.
2. Plug USB in and load the FPGA. It forgets its design without power:
   `openFPGALoader -b lilygo-t-fpga fpga/build/la_top.fs`
3. Press RESET. Close other serial terminals and start `tools/usb_scope.py`. The log should say
   `fpga: self test ok`.
4. Connect DSRemote to `127.0.0.1` and set:
   * CH1 and CH2 off, logic analyzer on
   * 5 ms/div, trigger on D0, falling edge, holdoff 40 ms
   * UART decoder on D0, 2400 baud

The test passes if the decoder shows `sump UUU`. One text takes 33 ms, about 7 divisions.

| If you see | Check |
|---|---|
| D0 flat, signal on D1 | The wire is in P5 pin 2 ("R2B"), next to the right hole |
| All inputs flat | CH1 and CH2 must be off, and the wire in P8 "47" |
| Signal on D0 without the wire | `:LA:FPGA TEST` is on, send `:LA:FPGA ON` |
| No `fpga: self test ok` in the log | Load the FPGA again, then press RESET |

# ESP32-S31 (Mosaico board)

The project builds for the ESP32-S31 with ESP-IDF master (6.x). The board
emulates a Rigol MSO2302A: 2 analog channels, 16 logic inputs and a
2-channel signal generator on the DAC pins. A 480x480 CO5300 display shows
connection instructions, the pin map and a live waveform view.

```
. ~/esp/esp-idf/export.sh
idf.py -B build-s31 -DIDF_TARGET=esp32s31 -DSDKCONFIG=build-s31/sdkconfig menuconfig   # optional: default Wi-Fi
idf.py -B build-s31 -DSDKCONFIG=build-s31/sdkconfig build flash monitor
```

Pins are set in `main/app-config.h` (L = left header H0, R = right header H1, 3.3 V logic):

| Function | Header pins (GPIO) |
|---|---|
| CH1 / CH2 analog | R2 (IO46) / R4 (IO47), 0-2 V (the ADC clips above 2 V) |
| D0-D7 | L5-L11, L3 (IO18,13,17,12,16,14,15,19) |
| D8-D15 | R6,R8,R10,R11,R7,R9,L1,L2 (IO11,10,39,38,37,40,55,53) |
| Generator out 1 / 2 (DAC) | L12 (IO4) / R12 (IO5) |
| Test outputs | L4 (IO48) = 2400 baud UART "sump UUU", R5 (IO54) = 100 Hz PWM |

Non-standard SCPI extensions (used by the DSRemote fork):

* `:WAV:SOUR DIG` + `:WAV:DATA?` returns all 16 logic channels as
  little-endian 16-bit words. `:WAV:SOUR LA` still returns 8 bits per sample
  for sigrok compatibility.
* `:SOURce<n>:FUNCtion SIN|SQU|RAMP|DC`, `:SOURce<n>:FREQuency`,
  `:SOURce<n>:VOLTage`, `:SOURce<n>:VOLTage:OFFSet` and
  `:SOURce<n>:OUTPut ON|OFF` follow the Rigol -S models
  (DS1000Z-S, MSO1000Z-S, DS2000A-S). Output range is 0-3.3 V.

Trigger and channel commands work like on the scope: `:TRIGger:EDGe:SOURce
CHAN1|CHAN2|D0..D15`, `:TRIGger:EDGe:SLOPe POS|NEG|RFAL`, `:TRIGger:EDGe:LEVel`,
`:TRIGger:SWEep AUTO|NORM|SING`, `:TFORce`, `:TLHAlf`, `:TIMebase:OFFSet`,
`:CHANnel<n>:DISPlay|OFFSet|SCALe|INVert`, and the frequency counter
`:MEASure:COUNter:SOURce` / `:MEASure:COUNter:VALue?`. Half the frame is
pre-trigger (shifted by the timebase offset). Turning a channel off saves its
ADC reads, which raises the real sample rate of the other one.

CH1 and CH2 are sampled in software: the log prints the requested and achieved
sample rate after each timebase change. The ADC limits it to tens of kS/s;
the S31 ADC DMA mode tops out at 83.3 kS/s for all channels together.

## Emulator

With esp-emu on PATH:

```
cd emulator
./run.sh          # boots build-s31/merged.bin, forwards SCPI to 127.0.0.1:5555
CHIP=esp32 ./run.sh   # the same for the classic ESP32 (build-esp32)
CHIP=esp32s3 ./run.sh # the same for the ESP32-S3 (build-s3)
./wiggle.py       # turns the knobs on CH1/CH2
./screen.py s.png # saves the display (stop wiggle.py first: one control client at a time)
```

The emulator does not model the DAC, so generator output cannot be checked there.

## DSRemote

Use the fork at https://github.com/Ebiroll/DSRemote. Decoding and FFT are done
on the PC, not on the ESP32. The fork adds an ESP32 menu:

![The ESP32 menu in DSRemote](dsremote_menu.png)

| Menu item | What it does |
|---|---|
| Show logic analyzer D0-D15 | Shows the logic inputs below the analog channels |
| Show ESP32 pin names | Labels them with the pins, e.g. GPIO13 instead of D0 |
| Logic channels & protocol decoder | Chooses the visible inputs and a sigrok decoder (UART, I2C, SPI, CAN, ...) |
| Trigger holdoff | Ignores edges for some time after a trigger, in ms |
| Export decoder annotations | Saves the decoded data as text, one annotation per line |
| Signal generator | Sine, square, ramp or DC on the DAC pins (ESP32 and S31), can turn the test signals off |

To decode a signal:

1. Open "Logic channels & protocol decoder", or Math -> Decode, and pick a decoder.
2. Choose its inputs: D0-D15, or CH1 and CH2. These two are turned into logic levels
   with a threshold, by default halfway between the lowest and highest sample.
3. Set the options, such as the baud rate. A yellow line on the screen tells when the
   baud rate does not fit the signal or when there are too few samples per bit.
4. If the picture jumps between parts of a message, set ESP32 -> Trigger holdoff.

Digital inputs can be the trigger source too (Trigger menu -> Source). Drag with the
middle mouse button to pan, and use the scroll wheel over the waveform to change the
time scale.

```
export PKG_CONFIG_PATH=<libsigrokdecode prefix>/lib/pkgconfig   # optional, enables decoders
qmake6 && make -j
SIGROKDECODE_DIR=<prefix>/share/libsigrokdecode/decoders ./dsremote
```

Settings -> LAN -> the IP shown on the display (127.0.0.1 with the emulator).

# Quickstart

From here on, the text describes the original version. Pins, sample counts and
settings above replace what it says about the Rigol emulation.

The different options as described below are defined in the file app-config.h
The default configuration is to use rigol-ds over ethernet port 5555
Go to the configuration options and set ssid and password
    make menuconfig 
    Wifi and TFT Configuration  --->

Also set
```
  Bootloader log verbosity (No output)  --->    
  Compiler options ->  Optimization Level (Release (-Os)) 

  → Component config → ESP32-specific -> CPU Frequency (160 Mhz)
  If you change frequency, you have to set timings differently in
  void setTimescale(float scale) 
  Currently timing is calculated by counting cycles.
  Analuge data is temporary disabled.


```
The for the Rigol, only 1400 of sample buffer is available.

Then start pulseview, with the address of your board. See "PulseView and sigrok-cli" below.
    pulseview -D -d rigol-ds:conn=tcp-rigol/192.168.1.100/5556

Do not use timebase less than 1 ms as timing will not be accurate.

# Input pins
```
Pin 13-20 should be setup as input 
Pin 17 is setup with uart test pulse
Pin 15 uses the remote device to send a test pulse
```
Only datasource live on the rigol emulation works.

# Analogue
```
PIN 36 is used for CH1, on esp32s2 PIN 1
Sampling is not properly calibrated, and code needs some care.
```
If you want to use only the analog input, you can use this program.
https://github.com/Ebiroll/DSRemote

![sump_uart](rigol.png)

For the testsignal in the image, I used this 20Hz, square wave.
http://www.keuwl.com/FunctionGenerator/


# esp32s2
In branch esp32s2 you have esp32s2 support.
Currenly it only runs with Extra SPIRam
Analog input is on PIN1


# PulseView and sigrok-cli

```
pulseview -D -d rigol-ds:conn=tcp-rigol/192.168.1.100/5556
```

Port 5556 is for sigrok's `tcp-rigol` connection. Start PulseView with this command: its Connect
window offers only "Raw TCP" (`tcp-raw`), and with that, libsigrok 0.5.2 stops after one frame
with "Read should have been completed".

* Disconnect DSRemote first: only one client at a time.
* Turn on CH1, even if you only want the logic inputs. Without an analog channel the sigrok driver
  reports no sample rate, and decoders fail with "Cannot decode without samplerate". With a
  logic input as trigger and 2 ms/div or faster, CH1 is then shown as a flat line, and the
  logic inputs are sampled at full speed.
* Use the data source "Live". "Memory" has no sample rate, so decoders fail. "Segmented" is not
  supported by the driver, and PulseView 0.4.2 crashes when it shows that error.
* The driver takes only 700 of the 1400 logic samples, 7 divisions. The trigger is therefore
  put near the start of the frame.
* PulseView 0.4.2 may crash when Run is pressed again right after a run ended. This is a bug in
  PulseView.

# DMA sampling

DMA sampling now works on the classic ESP32. On a real board (chip revision 1.0) UART
signals of 115200 baud and 1 Mbaud were decoded without errors at 10 MS/s. At 20 MS/s
the trigger was right in all of 418 captures, and 1 Mbaud was decoded too.

`main/digital_dma.c` samples the logic inputs. It replaces the first attempt in sampler.c,
which never worked and is not built. I2S0 runs in camera mode with a pixel clock
from LEDC and writes into a ring buffer all the time. The trigger is searched for in what has
been written, and one buffer is filled while the other one is sent.

The clock has to pass through a GPIO: GPIO20, which has no pin on most modules, or else
GPIO33. At the first use a self test checks the speed and the order of the samples. The
result is in the log (`dma: self test ...`); if it fails, the CPU samples instead.
A speed test then finds the fastest rate that loses no samples, 20 MS/s at best
(`dma: fastest sampling: ...`). Faster time scales repeat samples.

At 20 MS/s the ring buffer lasts only 1 ms, so there are short gaps between captures. An
edge in such a gap is missed.

## ESP32-S31

The S31 uses its parallel input PARLIO with the driver of ESP-IDF, set up like Espressif's
[logic analyzer example](https://github.com/espressif/esp-idf/tree/master/examples/peripherals/parlio/parlio_rx/logic_analyzer).
PARLIO makes its own clock, so it needs no pin for it. The trigger search and the
self tests are the same as on the classic ESP32. The ring holds 30720 samples, 1.5 ms at 20 MS/s.

This has **not been tested on a real board yet**, only with a simulated PARLIO in the emulator.
esp-emu itself has no PARLIO: there the log says `dma: PARLIO does not answer` and the CPU
samples instead. On a board, look for `dma: self test, PARLIO, ...: ok` and
`dma: fastest sampling: 20 MS/s`.

The slowest PARLIO rate used is 200 kS/s. At 1 and 2 ms/div it samples at 200 kS/s and keeps
every 2nd or 4th sample. With a very large memory depth there, the CPU samples.

# Sump
You have to change configuration in app-config.h to get this to work
#define SUMP_OVER_UART 1
You will also have to go through the code.

You might have to press scan a few times until the ESP32 appears.
Set samplingrate to 10 KHZ 


When using the WROVER board do,
sigrok-cli -d ols:conn=/dev/ttyUSB1 -l 5 --scan
Otherwise when scanning sump
sigrok-cli -d ols:conn=/dev/ttyUSB0 -l 5 --scan

![sump_uart](sump_uart.png)

# Added experimental tft drawing
Just set correct display in config.
The green line has a quarter of the sampling speed comapre to the white line
```
Make sure we got
#define CONFIG_EXAMPLE_USE_TFT 1
You can also define 
#define USE_SEMA 1
Then sampling will be done in a separate thread.
This gives much wose results!
It is also possible to change the constant in analog,c
Lower value -> Higher sampling rate.
// A complete sample loop takes about 8000 cycles, will not go faster
#define COUNT_FOR_SAMPLE 17000
```
However, It does not work with all 3 variants enabled at the same time.


# Analogue
```
(ADC1_CHANNEL_0)      //GPIO 36
```

![uart](analog.png)

Still lots of tuning to do here.

# Pins
Pins that can be used for logical input on the WROVER board.

```
            12,
            13,
            14,
            15,
```

Pins defined  for logical input with the code in this repository over SUMP.

```
            12,
            13,
            14,
            15,
```

Pins defined  for logical input with the code in this repository rigol-ds.

```
            13,
            14, // Remote device
            15,
            16,
            17,
            18,  
            19,  // UART RX
            20,   // Missing???
            21,
            22,
            23,
            24,
            25,
            26,
            27,
            28,
            29
```



Testdata in this example. To get testdata connect i.e pin 17 & 22 and pin 23 & 18
```
            17, remote device, square pulse
            18, 9600 Baud UART with repeated text, "sump UUU"
```



If using the WROVER-kit, you can use the JTAG chip to do data aquisition.
To get better debuginfo, start pulseview with logging,  -l 5 
On the WROVER dev kit, it seems that the FTDI-LA drivers are used.

https://sigrok.org/gitweb/?p=libsigrok.git;a=tree;f=src/hardware/ftdi-la
This allows sampling without a second ESP32 up to 10Mhz.

In the code the sump protocol is implemented over serial and tcp/ip. 

I found that the terminal program cutecom allowed sending single HEX bytes, this is useful for debugging the implementation of the SUMP protocol.

# Pin mapping

In sigrok the following WROVER-KIT pins are mapped like this.
```
PIN13 = ADBUS0
PIN12 = ADBUS1
PIN15 = ADBUS2
PIN14 = ADBUS3
```

THE Jtag interface uses the following pins.
```
1 	CHIP_PU 	TRST_N
2 	MTDO / GPIO15 	TDO
3 	MTDI / GPIO12 	TDI
4 	MTCK / GPIO13 	TCK
5 	MTMS / GPIO14 	TMS
```

# Wrover debug pins
The following red/green/blue led is available on the WROVER kit.
```
  RED    gpio_set_direction(GPIO_NUM_0, GPIO_MODE_OUTPUT);
  GREEN  gpio_set_direction(GPIO_NUM_2, GPIO_MODE_OUTPUT);
  BLUE   gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT);
	gpio_set_level(GPIO_NUM_0, 0);
```

After making sure you use the correct Component config → 
ESP32-specific -> Main XTAL frequency
Another good idea, might be to set these values.
```
  Bootloader log verbosity (No output)  --->    
  Compiler options ->  Optimization Level (Release (-Os)) 
```
Otherwise they will interfere with the SUMP protocol.

To get some test data, connect  a 500/250 microS pulse is generated with the remote device on pin 14 (D2)
```
app_main() {
    ...
    send_remote_pulses();
    rmt_write_items(config.channel, items, 1, 0);
}
```
When starting the sigrok gui, pulseview, the device was identified and this is how the timing analysis looks like.

![sigrok](sigrok.png)
[https://raw.githubusercontent.com/Ebiroll/esp32_sigrok/master/sigrok.png ]

# Analysis of UART 2400 Baud
To get some more testdata the uart sends the text "sump" on pin 18
```
static void uartWRITETask(void *inpar) {
  uart_port_t uart_num = UART_NUM_1;    
  echoLine[0]='s';
  echoLine[1]='u';
  echoLine[2]='m';
  echoLine[3]='p';

  while(true) {
    int size = uart_write_bytes(uart_num, (const char *)echoLine, 4);
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}
```
![uart](uart.png)

# Project status
Analog values are compressed so the actual values are not correct.
The remote device has stopped working, not sure if this is an esp-idf issue or some accidental change in my code.  
I removed it from the default setting.

However, now it is working with sigrok and the latest version of esp-idf.

Perhaps this bugfix was helpful, but initially the SUMP protocol was not working
https://github.com/espressif/esp-idf/commit/f482e9e54ce83e249e46f5ee082f6ffb61431339


If you test repeatedly with 
```
sigrok-cli -d ols:conn=/dev/ttyUSB1 -l 5 --scan
sigrok-cli -d rigol-ds:conn=tcp-raw/192.168.1.130/5555  -l 5 --scan
```
With my version of sigrok and esp-idf rigol-ds now works 10/10 times

The sump part of the code has not received much attention lately, but probably works.

You should use the app-config.h file to set the behaviour you want.
```
    //init_uart();

    scpi_server_init(&xHandlingTask);
    //sump_init();
    //sump_server_init();
    //sump_uart();
```

For digital data with ols (sump) driver
```
    init_uart();

    //scpi_server_init(&xHandlingTask);
    sump_init();
    //sump_server_init();
    sump_uart();
```
  sump_server_init(); is used for SUMP data on port 5566 and debugging
  Normal rigol-data is handled on port 5555 


Further development of ESP32 as a scope will be carried out in the dev branch,


# Sigrok
In pulseview
```
Chose driver, Open bench Logic sniffer (ols)
Choose the interface, i.e./dev/ttyUSB0
Press Scan for devices,
If successful select ESP32 with 8 channels.
Change samplerate 10kHz. Its currently hardcoded to sample at this rate.
```
   I did some experimental aquisition with parallell i2s aquisition in espScope.c
	 The idea was to to route out the audio PLL signal and use as PCLK input
   Also the HSYNC and VSYNC siglnals must be HIGH for DMA sampling to work
   That first attempt never worked, but DMA sampling now works: see "DMA sampling" above.
   The pixel clock comes from LEDC instead of the audio PLL.


Also you can add more input pins by adding them in,
uint16_t getSample() &  portc_init(void)

For analog data try the rigol-ds over wifi on port 5555.

# QEMU 
SCPI on network, works well in QEMU, but over wifi with esp-idf lwip netconn is broken. 
The old file scpi_server.c is kept but the new file is called scpi_socl_server.c
Add #define RUN_IN_QEMU 1 in app-config.h

    xtensa-softmmu/qemu-system-xtensa -d guest_errors,unimp  -cpu esp32 -M esp32 -m 4M -net nic,model=vlan0 -net user,id=simnet,ipver4=on,net=192.168.4.0/24,host=192.168.4.40,hostfwd=tcp::5555-192.168.4.3:5555  -net dump,file=/tmp/vm0.pcap  -s    > io.txt

And client can be run as,

    ./olas-cli -d rigol-ds:conn=tcp-raw/127.0.0.1/5555  -l 5    --show
    pulseview -d rigol-ds:conn=tcp-raw/127.0.0.1/5555 -l 5

# OTA updates,

If you enable Partition Table (Factory app, two OTA definitions)  
You can update the application with (change according to your IP)

    curl 192.168.1.111:8032 --data-binary @- < build/sigrok.bin



# Command line run
When developing, These commands are useful and repeatable

```
sigrok-cli -d ols:conn=/dev/ttyUSB0 -l 5  -c samplerate=10Khz --samples 100
sigrok-cli -d ols:conn=/dev/ttyUSB0 -l 5 --scan
sigrok-cli -d ols:conn=/dev/ttyUSB1 -l 5 --show
```

SCPI over the network also works now.

    sigrok-cli -d rigol-ds:conn=tcp-raw/127.0.0.1/5555  -l 5 --scan

It is possible tp run sump over network or USB, however ols driver only supports SUMP over serial.
To use SUMP over network you must find some other program.
I tried the PIPISTRELLO p-ols driver. This is however did not work.


To debug this use printf for debugging
```
void sump_debug(char *str,unsigned int value) {
    printf("%s 0x%X\n",str,value);   
}
```
Remove call to init_uart
//init_uart();
screen /dev/ttyUSB1 115200
sigrok-cli -d p-ols:conn=tcp-raw/192.168.1.130/5566  -l 5 --scan



To debug SUMP over serial, then use  TCP/IP for debugging.
```
To use debug output, remove #if 0 in:
sump_debug()

```

nc 192.168.1.130 5566
This port is also used for the SUMP protocol over TCP/IP
If you use the Pipistrello OLS (p-ols) then you can use this
sigrok-cli -d p-ols:conn=tcp-raw/192.168.1.130/5566  -l 5 --scan
I never got SUMP over TCP/IP to work.


For data aquisition the high resolution timer is used.
http://esp-idf.readthedocs.io/en/latest/api-reference/system/esp_timer.html


Trying to  add rigol emulation and emulate sending of analouge and digital waveforms

In directory linux, you can build a test client, it also listens to port 5555
./test

To try connect 
 sigrok-cli -d rigol-ds:conn=tcp-raw/127.0.0.1/5555  -l 5 --scan
This will send *IDN? to the instrument

You can also try this 
./sigrock-cli -d rigol-ds:conn=tcp-raw/192.168.1.130/5555  -l 5  --show


https://assets.tequipment.net/assets/1/26/Documents/Rigol/vs5000_programming.pdf

# Building sigrok

```
To build a debuggable version of sigrok-cli use the CMakeLists.txt file
 mkdir sigrok;cd sigrok;
 git clone git clone git://sigrok.org/libsigrok.git 
 // Not this?? git://sigrok.org/libsigrokcxx.git
 git clone git://sigrok.org/sigrok-cli
 cp ../sigrok_build/CMakeLists.txt 
 cd libsigrok
 ./autogen.sh
 ./configure  --without-libbluez
 Patch sigrok-cli/show.c to i.e. printf("sigrok-cli %s\n\n", "0.X");
 cd ..
 mkdir build;cd build; cmake ..
 ./olas-cli -d rigol-ds:conn=tcp-raw/192.168.1.127/5555  -l 5  --show
 ./olas-cli -d ols:conn=/dev/ttyUSB0 -l 5 --scan
```

To test reading data with sump.
./sigrok-cli -d ols:conn=/dev/ttyUSB0 -l 5  -c samplerate=10Khz --samples 100



# Some other SUMP implementations,

https://github.com/EUA/ESP32_LogicAnalyzer

https://github.com/hydrabus/hydrafw/wiki/HydraFW-SUMP-guide

https://github.com/jpbarraca/LogicAlNucleo/blob/master/src/main.cpp

https://github.com/tuxyme/metal-pi/blob/master/analyzer/main.c


https://github.com/gillham/logic_analyzer/blob/master/logic_analyzer.ino

# Rigol and SCPI

QT rigol scope
https://gitlab.com/Teuniz/DSRemote

https://github.com/hackrid/pyrigolla/


Other than the SUMP protocol we could try to emulate this RIGOL osciloscope,
https://www.batronix.com/shop/oscilloscopes/Rigol-VS5202D.html


https://assets.tequipment.net/assets/1/26/Documents/Rigol/vs5000_programming.pdf


Data format,

https://rigol.desk.com/customer/en/portal/articles/2269119-how-do-i-format-the-data-returned-from-a-ds1000e-d-series-scope-

https://en.wikipedia.org/wiki/Standard_Commands_for_Programmable_Instruments

https://github.com/cjameshuff/rigolutils

http://literature.cdn.keysight.com/litweb/pdf/81180-91020.pdf

https://grenville.wordpress.com/2015/01/04/a-clone-of-the-saleae-logic-8-channel-analyser/

