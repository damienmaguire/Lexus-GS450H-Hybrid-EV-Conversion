# GS450h sync-serial logger (Raspberry Pi Pico 2)

A small stand-alone box that **listens** to the four lines of the Lexus GS450h
HV-ECU to inverter sync-serial link and records them to a microSD card while
you drive. Afterwards you read the file on a PC and turn it into CSV or a
PulseView/GTKWave waveform.

* Inputs only. The Pico never drives CLK, REQ, HTM or MTH, so it cannot disturb the car.
* Works with no PC attached: power it from 5 V, press the button, drive, press the button.
* Never silently loses data: every overflow is counted, shown on the LED and the console, and written into the file.

Firmware version 1.0.2, Pico SDK 2.x, board `pico2` (RP2350).
**Status: first bench run of 1.0.0 found two hangs (SD init at boot, and a clocked capture with no clock). Both are fixed in 1.0.2 (1.0.1 had its own start-up bug: the USB port never appeared).** See "What has and has not been tested".

---

## 1. Pin map and wiring

Pin names: "GPn" is the GPIO number printed on the Pico silkscreen, not the physical pin. The physical pin number is given in brackets. GND is on pins 3, 8, 13, 18, 23, 28, 33 and 38.

### Inputs (one PIO reads all four, so they are four consecutive pins)

| Pico 2 GPIO (physical pin) | Signal | Direction on the car | Connect to |
|---|---|---|---|
| GP2 (pin 4) | **CLK** | HV-ECU to inverter | RXD output of the CLK transceiver |
| GP3 (pin 5) | **REQ** | HV-ECU to inverter | RXD output of the REQ transceiver |
| GP4 (pin 6) | **HTM** | HV-ECU to inverter (data) | RXD output of the HTM transceiver |
| GP5 (pin 7) | **MTH** | inverter to HV-ECU (data) | RXD output of the MTH transceiver |
| GND | ground | | GND of the transceiver board **and** the car/ECU signal ground |

* Use the 3.3 V CAN transceivers only as receivers (the differential pair of each signal on CANH/CANL, nothing driven). Their RXD pins are 0 to 3.3 V logic, which is what the Pico wants. **Never put 5 V on any Pico pin.**
* A CAN receiver's RXD is **low** when CANH is above CANL. If a line looks upside down in the capture, do not rewire: tell the logger with `set invert` (section 5) and the host tool flips it back for you.
* The input pins have no pull-ups or pull-downs. If a line is left unconnected it will float and make noise, which will fill the card with junk and trigger overflow warnings. Connect all four, or tie unused ones to GND.

### microSD card (Adafruit MicroSD breakout+, product 254, SPI0)

| Pico 2 GPIO (physical pin) | Breakout pin | Note |
|---|---|---|
| GP16 (pin 21) | DO (MISO) | |
| GP17 (pin 22) | CS | |
| GP18 (pin 24) | CLK (SCK) | |
| GP19 (pin 25) | DI (MOSI) | |
| 3V3 (OUT), pin 36 | 3V | **3.3 V, not VBUS.** The board's level shifter is slow, so SPI runs at 10 MHz |
| GND | GND | |

The card should be formatted **FAT32** (the usual format for cards of 32 GB or less). The file system library also has exFAT switched on, so a bigger factory-formatted card may work, but that has not been tried. The logger creates its files in the top folder.

### Button and LED

| Item | Pin | Wiring |
|---|---|---|
| Start/stop button | GP14 (pin 19) | Normally-open push button between GP14 and GND. The internal pull-up is used |
| Status LED | onboard LED (GP25 on a Pico 2) | Nothing to wire |

Power: USB, or 5 V into VSYS/VBUS (a car 12 V to 5 V supply). The logger does not need a USB host.

---

## 2. Build the firmware

You need the Pico SDK 2.x, CMake, Ninja and `arm-none-eabi-gcc`. The FatFs and SD-card library (Carl Kugler's no-OS-FatFS, Apache 2.0) is already included in `third_party/`, so there is nothing else to download.

Tell the build where the SDK is:

```
export PICO_SDK_PATH=/path/to/pico-sdk
```

Make a build folder:

```
mkdir -p build
```

Go into it:

```
cd build
```

Configure:

```
cmake -G Ninja ..
```

Build:

```
ninja
```

The result is `build/gs450h_sync_logger.uf2`. A ready-built copy is in `firmware/gs450h_sync_logger.uf2`.

To load it yourself: hold the BOOTSEL button, plug in USB, release the button, and copy the `.uf2` onto the `RP2350` drive that appears. (This project never flashes anything for you.)

A Pico 2 W build is possible with `cmake -G Ninja -DPICO_BOARD=pico2_w ..` (the LED is then driven through the wireless chip). It compiles but is untested.

---

## 3. LED and button

### LED

| What you see | Meaning |
|---|---|
| One short flash every 2 s | Ready, card found, last recording lost nothing |
| Two short flashes every 2 s | Ready, but the **last recording lost data** (check its summary) |
| Steady on, with a brief dip every 2 s | **Recording**, everything fine |
| Fast blinking (5 per second) | **Recording, and data is being lost** (SD card too slow or lines noisy) |
| 3 flashes, pause | SD card not found or cannot be read. Press the button to try again |
| 4 flashes, pause | Could not create the file, or an SD write error stopped the recording |
| 5 flashes, pause | SD card is full |
| Eight quick flashes, pause | Panic or hard fault. The console may also print `*** HARDFAULT ***` or a panic message |
| One long blink (about 3 s of showing) | After a long press: default mode is now **A (clocked)** |
| Two long blinks | After a long press: default mode is now **B (raw)** |

At power-up the LED lights for 0.3 s as a self-test. The USB console is ready immediately after that (type `help`), before the card is mounted. A successful mount prints `SD: mounted`; a failure prints `SD: no card or mount failed (... )` and the LED then does 3 flashes. If the firmware was stuck and the watchdog restarted it, the console says so and the card is **not** auto-mounted: type `remount` or `sd remount`.

### Button

| Press | When idle | While recording |
|---|---|---|
| Short press (under 1.5 s) | Start recording in the default mode | Stop and close the file |
| Long press (1.5 s or more) | Switch the default mode between A (clocked) and B (raw). The choice is saved on the card | Stop |

If an error is showing, a short press makes the logger look for the card again and then start.

**Always stop with the button before removing power if you can.** If the power is simply cut, you still get everything up to about 2 seconds before the cut (the file is made safe every 2 s), but the end-of-file summary will be missing and the host tool will tell you so.

---

## 4. Step by step

### Stand-alone in the car

1. Insert the FAT32 card, power the Pico. The LED lights once, then after about half a second the card is mounted and the LED flashes once every 2 s.
2. Press the button. The LED goes steady (with a small dip every 2 s). A new file `LOGnnnn.BIN` has started.
3. Drive. If the LED starts blinking fast, data is being lost. Keep the file, but see the troubleshooting section.
4. Press the button to stop. The LED returns to one flash every 2 s (or two if data was lost).
5. Take the card out, put it in a PC, and copy the `LOGnnnn.BIN` files off.

### With a PC over USB

Plug the Pico into the PC. It shows up as a serial port (for example `/dev/ttyACM0`). Open it with any terminal (115200 is ignored, it is USB) or use the host tool below. The console answers as soon as the port is open, even if the card is still settling or is missing. If `help` is silent, try:

```
picocom --omap crcrlf --echo /dev/ttyACM0
```

then press Enter and type `help`.

```
python3 host/gs450h_log.py status
```

Start a clocked capture:

```
python3 host/gs450h_log.py cmd "start clk"
```

Stop it:

```
python3 host/gs450h_log.py stop
```

(`stop` is shorthand for `cmd stop`.) List the files:

```
python3 host/gs450h_log.py list
```

Copy one file off over USB (the CRC is checked):

```
python3 host/gs450h_log.py dump LOG0001.BIN -o LOG0001.BIN
```

USB transfer runs at roughly 0.5 to 1 MB/s. For files over a few hundred MB it is quicker to take the card out.

### Looking at a capture

Show what is in a file, including any lost data:

```
python3 host/gs450h_log.py info LOG0001.BIN
```

Make CSV and a VCD waveform for PulseView or GTKWave:

```
python3 host/gs450h_log.py convert LOG0001.BIN --csv --vcd
```

For a raw (mode B) file you can also make a sigrok session that PulseView opens directly:

```
python3 host/gs450h_log.py convert LOG0002.BIN --sr
```

Cut a clocked capture into the 80-byte and 100-byte frames and see which bit order and framing give valid checksums:

```
python3 host/gs450h_log.py frames LOG0001.BIN --search
```

---

## 5. USB commands

Type `help` in a terminal to see this list. Every command ends with a line `OK` or `ERR ...`.

| Command | What it does |
|---|---|
| `status` | State, settings, card free space, and (while recording) bytes written, lost samples, buffer use, slowest SD write |
| `start [clk\|raw] [ms]` | Start recording. `ms` makes it stop by itself (`0` = run until stopped). Raw mode stops after the burst length (default 200 ms) if you give no `ms` |
| `stop` | Stop and close the file, print a summary |
| `mode clk\|raw` | Default mode for `start` and for the button |
| `rate <hz>` | Raw sampling rate, 100 kHz to 10 MHz, for example `rate 4M` |
| `set edge rise\|fall` | Clocked mode: sample on rising or falling CLK edges (default rise) |
| `set lag <0-7>` | Clocked mode: read the data this many sampling ticks before the clock edge (default 1 = 250 ns) |
| `set gap <us>` | Clocked mode: the clock counts as stopped after this long with no edge (default 8 us) |
| `set burst <ms>` | Raw mode: default burst length (default 200 ms, `0` = until stopped) |
| `set invert <hex>` | Mark lines as inverted in the file header: 1 = CLK, 2 = REQ, 4 = HTM, 8 = MTH. The data itself is stored as seen on the pin; the host tool flips it for you |
| `save` | Keep the settings on the card in `LOGGER.CFG` so they survive power-off |
| `list` | List the log files and their sizes |
| `dump <file>` | Send a file over USB: a line `DUMP <name> <size>`, then exactly `<size>` raw bytes, then `DUMP-END crc32=xxxxxxxx` |
| `delete <file>` / `delete all` | Delete one `LOGnnnn.BIN`, or all of them. Nothing else on the card can be deleted |
| `remount` | Look for the card again |

`list`, `dump`, `delete`, `save` and `remount` are refused while recording, because the card belongs to the recorder then. While recording, `status` and `stop` work.

---

## 6. The two capture modes

### Mode A: clocked capture (default)

The PIO looks at all four lines 4 million times a second (250 ns, 8 looks per 500 kHz clock period). The firmware watches CLK in that stream. On every chosen CLK edge it keeps **one 3-bit sample of HTM, MTH and REQ taken 250 ns before the edge**, when a receiver would see settled data. Everything else is thrown away, which is why this mode can run for hours.

* REQ edges are stored as separate time-stamped events with 250 ns resolution, so REQ is captured exactly even if the clock is not running at that moment.
* A timing marker is stored every 252 samples and whenever the clock stops and restarts, so the host can work out when each bit happened. The error between markers is a few microseconds at worst, and zero for a steady clock.
* If the clock only runs in bursts, the gaps cost almost nothing.

### Mode B: raw oversampling (short bursts)

All four lines are stored as 4 bits per sample at the rate you choose (100 kHz to 10 MHz), every sample, nothing discarded. Use it to see the real waveform: clock shape, which edge the data changes on, start/stop bits, glitches. It produces a lot of data, so it is meant for **short bursts**: by default a start in this mode records for 200 ms and stops by itself.

To see a 500 kHz clock you need at least 4 MHz. Lower rates (1 or 2 MHz) only show the slow things such as REQ and bus activity.

### Data rates and how long you can record

| Mode | Data rate to the card | Time per 1 GB | Time per 32 GB |
|---|---|---|---|
| A, clock running all the time at 500 kHz | about 237 KB/s (14 MB per minute) | about 70 minutes | about 37 hours |
| A, clock running about half the time | about 120 KB/s | about 2.3 hours | about 74 hours |
| B at 1 MHz | 0.5 MB/s | about 33 minutes | about 18 hours |
| B at 2 MHz | 1 MB/s | (burst only, see below) | |
| B at 4 MHz | 2 MB/s | (burst only, see below) | |
| B at 10 MHz | 5 MB/s | (burst only, see below) | |

Mode A is exact for a steady 500 kHz clock (3.77 bits per clock edge, measured on the encoder with synthetic data).

**The card is the limit for mode B.** The Adafruit board's level shifter limits SPI to about 10 MHz, which should give roughly 0.8 MB/s of sustained writes (an estimate; no card has been timed yet). The 96 RAM buffers of 4 KB soak up the difference at the start. As a guide, with nothing else wrong:

| B rate | Roughly how long before the RAM fills and samples are dropped |
|---|---|
| 1 MHz | no drops expected (0.5 MB/s is below the card speed) |
| 2 MHz | a few seconds |
| 4 MHz | about 0.3 s |
| 10 MHz | about 0.1 s |

Drops are counted, never hidden (next section). The default burst of 200 ms at 4 MHz (390 KB) just fits in the RAM buffers on its own, so it does not depend on the card speed.

Files are split automatically at 2 GiB (a FAT32 file can never reach 4 GiB). The next file continues the capture and says so in its header.

---

## 7. How losses are reported

| Where | What you see |
|---|---|
| LED | Fast blinking while recording. Two flashes while idle afterwards |
| USB console | A line `! DATA LOST: n more samples dropped` within a second, and a summary on stop that starts with `*** DATA WAS LOST` or says `No data lost.` |
| In the file | Every block that follows a loss has the "lost before" flag and the number of samples lost. The end-of-file summary block has the totals, PIO FIFO overflows, how often the encoder ran out of memory, and the slowest SD write |
| Host tool | `info` prints `DROPPED SAMPLES`. The VCD file gets a `lost` signal that goes high over the gap. The raw CSV gets a `LOST` row |

Possible causes: a slow or worn SD card (try another card, class 10 or better, A1), too high a raw rate, or floating or noisy inputs generating huge numbers of edges.

---

## 8. File format (for anyone writing their own reader)

All values little-endian. `src/format.h` is the master definition; `host/gs450h_log.py` implements it.

* A file is 4096-byte blocks. **Block 0** is the file header: magic `GS450SYL`, mode, sample rate, pin numbers, invert mask, clock edge, lag, gap, firmware version, file and session numbers.
* **Data blocks** have a 32-byte header (magic `0xB10C`, type, flags, sequence number, tick0 = number of the first sample, samples lost just before it, number of words used, CRC-32 of the payload) and up to 1016 32-bit words.
* The **last block** (type 3) is the summary. Its absence means the recording ended by power loss or a crash.
* **Raw blocks**: each word holds 8 samples of 4 bits, oldest in the lowest bits; bit 0 = CLK, 1 = REQ, 2 = HTM, 3 = MTH.
* **Clocked blocks**: words are either data words (bit 31 = 0: a count 1 to 9 and up to nine 3-bit samples, bit 0 = HTM, bit 1 = MTH, bit 2 = REQ) or event words (bit 31 = 1: a 3-bit type and a 28-bit tick offset from the block's tick0). Event types: 0 REQ rose, 1 REQ fell, 2 resync (the next data sample was taken on the clock edge at this tick), 3 burst end (the last data sample came from the clock edge at this tick). Samples between two markers are spread evenly between them.

One tick is 1 / sample rate (250 ns in mode A at 4 MHz).

---

## 9. Assumptions about the link, and where they come from

The logger records the electrical lines as they are, so most of these only matter for the **default settings** and for the host tool's frame check. They are listed so they can be corrected once real captures exist.

| Assumption | Source on this machine | Confidence |
|---|---|---|
| Clock is about 500 kHz | `analysis/SYNC_SERIAL_FIRMWARE_SPEC.md` (inferred from OEM clock dividers), ZombieVerter `GS450H.cpp` / `hwinit.cpp` (TIM2 at 500 kHz), and the 2 MHz Saleae captures (`analysis/sync_serial_decode.md`) | Medium. The OEM firmware peripheral was later corrected to FA20/FA22 plus DMAC (`GS450H_HTM_MTH_PERIPHERAL_RECHECK.md`) and its clock has not been measured directly |
| Frames: HTM 80 bytes, MTH 100 bytes, uint16 little-endian checksum of all but the last two bytes | OEM firmware (`0x02FEDA`, `0x02FD0E`) and ZombieVerter | High |
| REQ is a frame strobe, one exchange about every 4 ms (240 to 320 Hz). In ZombieVerter: REQ goes low while the receive DMA is armed, then high, then the clock-aligned transfer follows | `GS450H.cpp` (`req_out` Clear then Set), `sync_serial_decode.md` | Medium. The host tool's default frame window is "while REQ is high"; use `--window` to try the others |
| Data bits are LSB first | ZombieVerter USART2, spec section 2 (inferred from the OEM SPI control bits) | Medium |
| Data is valid on one edge of CLK, with the other edge being where it changes | Not known from firmware | Unknown. Hence `set edge rise\|fall` and `set lag`. Run once each way and see which one gives valid checksums with `frames --search` |
| Whether each byte is plain 8 bits (clocked sync serial) or has start and stop bits (UART-like, which is what ZombieVerter's USART actually produces) | Open item in `RX400H_sync_serial_vs_zv.md` | Unknown. `frames --search` tries both |
| Whether CLK runs continuously or only in bursts | Open item. The old captures hint at bursts | Unknown. Both are handled |
| Lines may appear inverted (a CAN receiver's RXD is low for CANH above CANL; the earlier capture notes say MTH was on the "minus" line) | `sync_serial_decode.md` | Medium. `set invert` records it, the host tool applies it |
| The earlier 2 MHz captures were under-sampled (4 samples per clock) and never gave a valid decode | `sync_serial_decode.md` | The logger samples at 8 per clock in mode A and up to 20 per clock in mode B to fix exactly that |

Suggested first session at the car: do a short **raw burst at 4 MHz or more** (`start raw`) to see the real waveform and decide the edge, then run clocked captures with the right edge.

---

## 10. What has and has not been tested

**Tested on a PC (all in `tests/`, run `python3 tests/test_all.py`):**
the real encoder source (`src/codec.c`, the same file that goes into the firmware) is built for the PC and run on synthetic waveforms: continuous clock, bursty clock, jittery clock, falling-edge sampling, lag, UART-style 8N1 framing, REQ events during clock gaps, a lost DMA chunk, an encoder starved of memory, idle flush with no clock, a long run with many blocks, corrupt and truncated files. The Python host tool decodes each file and the result is compared bit by bit and tick by tick with what was put in. Also tested: CSV, VCD, sigrok `.sr` export (with and without numpy), the frame search (it finds the right bit order and framing and validates every checksum), and the USB dump protocol against a fake logger on a pseudo-terminal (`python3 tests/test_serial.py`, needs pyserial).

**On a real Pico 2 (1.0.0, first bench run):** USB enumerated but the 1.0.0 firmware could hang with a steady LED in two cases, both fixed in 1.0.2:

* SD mount ran at boot, before the console loop. With a card inserted that could stall start-up, so `help` never answered. The console now comes up first; the card is mounted about 0.5 s later, with retries, and a hang is caught by the watchdog.
* `start clk` (or the button) with nothing on the inputs hung core 0, so `status`/`list`/`stop` died and the LED stayed on. A floating CLK was encoded as a flood of edges and the capture loop never returned to service the console. The capture poll is now time-bounded, the four inputs have a weak pull-down so a disconnected lead looks like a stopped clock, and the watchdog will restart the firmware if it ever sticks again.

**1.0.1 did not enumerate over USB at all.** It tried to register its own hard-fault hook with the SDK call `exception_set_exclusive_handler()`. The SD library already owns the hard-fault vector, so the SDK's safety check failed and panicked with interrupts off. The panic screen (8 quick flashes, pause, repeat) was shown, but USB can't run with interrupts off, so no serial port appeared. 1.0.2 writes the hooks straight into the vector table after USB is running, and a panic turns interrupts back on so USB can still start.

PIO/DMA timing at the car, sustained SD write speed, and the 96-block RAM buffer on your card are still untested on the road. Please do the bench check below before trusting it in the car.

### Bench check (no car needed)

1. Flash the UF2, connect USB, open the terminal and type `help` straight away. You should get a reply even before the card is ready. Then `status` (or `sd`). With a card in you should see `SD: mounted` and the free space; without one, `SD: no card or mount failed (...)`.
2. With **no signal** on GP2-GP5, type `start clk`, then `status`, then `stop`. The console must keep answering. The capture should be quiet (the input pull-downs hold CLK low) and should stop cleanly.
3. Feed GP2 from a 500 kHz square wave (a signal generator, or another Pico) and GP3 to GP5 with anything, then `start clk`, wait 10 s, `stop`. The summary should say `No data lost.`
4. `dump` the file, run `info` and `convert --csv --vcd`, and look at it in PulseView.
5. Repeat with `start raw 200` at `rate 4M`.
6. Pull the USB cable during a recording (with the Pico on separate 5 V power), then check that the file still opens and `info` reports "no summary block".

---

## 11. Troubleshooting

| Symptom | Likely cause |
|---|---|
| 3 flashes | Card missing, not FAT32, or wiring. Check 3V3 (not 5 V) and the four SPI wires, then type `remount` or press the button |
| LED stays on, console silent (1.0.0 only) | Two start-up hangs, fixed in 1.0.2. Flash the new UF2. `help` should then answer at once; `start clk` with nothing on the inputs should still let you type `status` and `stop` |
| Console says `Watchdog reset` | The previous run got stuck and the firmware restarted. The card was left alone on purpose. Type `remount` |
| Eight quick flashes | A panic or hard fault. For a panic the console may print the reason (USB cannot run inside a true hard fault, so there it will not). With 1.0.1 this pattern at start-up meant the USB bug above |
| Fast blinking right after start | The inputs are noisy (huge numbers of edges). Connect all four, check the ground. Disconnected leads should stay quiet thanks to the pull-downs |
| Fast blinking only in raw mode | Rate too high for the card. Lower `rate`, or shorten `set burst` |
| `frames --search` finds no valid checksum | Try the other `set edge`, try `--window cycle` or `low`, and make a raw burst to look at the real waveform |
| File dates on the card are odd | There is no clock in the Pico, so files have no real date. The time inside the capture is exact |
| Button seems stuck | The internal pull-up is used. If the wiring is long or noisy, add a 10 kohm resistor from GP14 to 3V3 |
| `help` types but nothing comes back | Use `picocom --omap crcrlf --echo /dev/ttyACM0`, press Enter, then `help`. Baud rate does not matter over USB |

---

## 12. Project layout

| Path | What |
|---|---|
| `src/main.c` | Start-up, USB console, button, LED, start and stop |
| `src/capture.c`, `capture.pio` | The PIO sampler and DMA ping-pong into RAM blocks |
| `src/codec.c` | The mode A encoder and block/CRC helpers (also built on the PC for tests) |
| `src/sdlog.c` | SD card, the core 1 writer, file commands, settings file |
| `src/format.h` | The file format |
| `src/config.h` | Pins and fixed settings |
| `src/hw_config.c` | SD card wiring for the FatFs library |
| `host/gs450h_log.py` | The PC tool |
| `tests/` | PC tests and the waveform generator |
| `firmware/` | Ready-built UF2 files |
| `third_party/` | FatFs + SD library (Apache 2.0, Carl Kugler) |
