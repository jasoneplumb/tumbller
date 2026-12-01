# tumbller

[![CI](https://github.com/jasoneplumb/tumbller/actions/workflows/ci.yml/badge.svg?branch=mainline)](https://github.com/jasoneplumb/tumbller/actions/workflows/ci.yml)
[![license](https://img.shields.io/badge/license-MIT-blue)](LICENSE)
![target](https://img.shields.io/badge/target-ATmega328P-lightgrey)

Control software for an Elegoo Tumbller self-balancing robot (PCB v06), plus
scripts to back up and restore the firmware the board shipped with.

## Hardware as detected

| Item | Value |
| --- | --- |
| MCU | ATmega328P (signature `1E 95 0F`), 32 KB flash |
| USB serial | CH340 (`1a86:7523`), `/dev/cu.usbserial-1420` on the bench Mac |
| Bootloader | Optiboot 4.4, 115200 baud, STK500v1, at `0x7E00`-`0x7FFF` |
| Fuses | Low `0xFF`, high `0xDE`, extended `0xFC`, lock `0xFF`, written over ISP on 2026-11-29. High `0xDE` gives a 512-byte boot section, so a reset starts Optiboot at `0x7E00`. Extended `0xFC` sets brown-out at 4.3 V: below it the chip is held in reset, not run at 16 MHz under its rated voltage. The board shipped with `0xFF`/`0xDA`/`0xFD` (2 KB boot section, brown-out at 2.7 V). See [Boot section and fuses](#boot-section-and-fuses). |
| Bluetooth LE | DX-SMART DX-BT16 (BLE 4.2), advertises as "ELEGOO BT16"; serial service FFE0: on the robot FFE1 only notifies and FFE2 only takes writes, without response and up to 20 bytes (the datasheet says FFE1 also takes writes; it does not). Shares D0/D1 with the CH340, with no switch: its TXD pulls D0 low through an S8050, D1 drives its RXD directly. 9600 baud from the factory. Its STATUS pin lights the blue LED only, so the firmware cannot see a connection. Per the schematic `BalanceCarRobot-SCH-V06.pdf` and the module's datasheet. |

## Layout

| Path | Contents |
| --- | --- |
| `core/` | Control core: estimator and controller plugin interfaces, the control loop, a cascaded PID, a complementary filter, the wander and follow behaviours, the flight record's encoding, the link watchdog, the status LEDs' colours, the mode button's debounce and press map, the phone app's commands and the lie-down, and the robot's measured dimensions shared with `sim/`. Plain C11 with no hardware dependencies. |
| `sim/` | Host-only plant model, and tests of the core: closed-loop against the model, and against logs from `data/`. |
| `fw/` | Bare-metal firmware for the ATmega328P. No Arduino core. |
| `tools/` | Host tool for telemetry, timed command runs and measurements; fitting the plant to the logs and choosing gains on it. |
| `data/` | Logs recorded from the robot. |
| `firmware/stock/` | Checksums of the firmware the board shipped with. `scripts/stock.sh backup` reads your board's copy into it; the image itself is not committed. |
| `firmware/elegoo-v1.1/` | The board's full pin map and which pins our firmware uses, with the provenance and checksums of ELEGOO's published reference material (stock source, pin table, schematic, chip datasheets, lessons, 3D models). `scripts/fetch-elegoo.sh` downloads that material; it is not committed. See its README. |

## Build and test

Needs `make`, a host C compiler, and `avr-gcc` with avr-libc. On the bench Mac
the AVR tools and `avrdude` are found in the Arduino AVR core's install
directory when they are not on `PATH`.

The bench Mac's avr-gcc is 7.3; CI installs Ubuntu's `gcc-avr`, 14.2, which
builds a larger image. The AVR build uses `-mcall-prologues`, which moves each
function's register saves and restores into shared libgcc routines. Measured
on an earlier tree (`make fw BOOT_512=1`):

| Compiler | Without the flag | With `-mcall-prologues` |
| --- | --- | --- |
| avr-gcc 7.3 (bench Mac) | 31,954 bytes | 31,338 bytes |
| avr-gcc 14.2 (CI) | 32,250 bytes | 31,432 bytes |
| avr-gcc 14.3 (`ubuntu:26.04` image) | 32,250 bytes | 31,432 bytes |

Without the flag, gcc 14 left 6 of the 32,256 bytes free. The flag costs
about 12 cycles (under 1 us at 16 MHz) for each call to one of the 16
functions that use the shared routines. Its effect on the loop time has not
yet been measured on the robot. Before the flag, the slowest loop in any log in `data/`
(`loop_us`) was 2,600 us of the 5,000 us period, while wandering with the motors
driven (`data/wander-checksum-ble-2026-11-28.csv`).
To measure CI's compiler locally, run `make fw BOOT_512=1` in `ubuntu:26.04`
after `apt-get install gcc-avr avr-libc binutils-avr make`.

| Command | Result |
| --- | --- |
| `make test` | Runs the simulation tests and the host tool's tests. |
| `make trace` | Same, and writes `build/trace.csv` for plotting. |
| `make simulate` | Builds `build/simulate`, the scenario runner. |
| `make avr-check` | Compiles the control core for the AVR and prints its size. |
| `make fw` | Builds `build/fw/tumbller.hex` and checks it fits below the boot section: 30,720 bytes, or 32,256 with `BOOT_512=1`. See [Boot section and fuses](#boot-section-and-fuses). |
| `make flash` | Checks the image the same way and writes it through the bootloader. `PORT=` selects the serial port. Today's firmware needs `make flash BOOT_512=1` and a board with high fuse `0xDE`. |
| `make seeds` | Runs the simulation tests under each noise seed in `SEEDS` (default `3 7 11 99`), each in `build/seed-N`, printing `seed N: OK` or `FAIL`. |
| `make gate` | Runs `test`, `avr-check`, `fw` and `seeds`, logging each to `build/gate/`, and prints one summary line with the firmware size. Its steps run with `BOOT_512=1`, the board this README requires. |
| `make size-diff` | Builds the firmware from `BASE` (default `origin/mainline`) in a temporary directory and prints the flash delta, the symbols whose size changed, and the bytes left below the limit `make fw` uses (give `BOOT_512=1` for the 32,256-byte one). |
| `make avr-tools` | Prints the `avr-gcc`, `avr-size`, `avr-objcopy`, `avr-nm` and `avrdude` paths the build uses. |

`make gate` is the check a change must pass: it exits 0 only if every step
passed. `PLANT_SEED=N` runs any target with another noise seed, for example
`make test PLANT_SEED=7 BUILD=build/seed-7`. Give each seed its own `BUILD`,
so that switching seeds does not rebuild everything.

Each kind of output in `build/` has a stamp of the compiler and flags it was
built with: `build/.host-flags` for the simulation programs and
`build/.avr-flags` for the AVR objects and image. When the compiler or
its flags change (`CC`, `CFLAGS`, `PLANT_SEED`, `AVR_GCC`, `AVR_CFLAGS`,
`FW_CFLAGS`), `make` deletes the outputs built with the old ones and builds
them again, so `make fw` and `make flash` never use an image from other flags.
`BOOT_512` changes only the size limit, which is checked on every run, so it
rebuilds nothing.

`make flash` replaces the application on the board. Lift the robot first.

### Boot section and fuses

**The firmware needs a board whose high fuse is `0xDE`.** It is over 30,720
bytes, so flash it with:

```bash
make flash BOOT_512=1
```

Optiboot sits at `0x7E00`-`0x7FFF` (512 bytes), but a reset starts at the
boot section the high fuse's BOOTSZ bits select. Some Nano clones ship with
high fuse `0xDA`, a 2 KB boot section, so a reset starts at `0x7800`. Optiboot
still works there only while `0x7800`-`0x7DFF` is blank. Firmware longer than
30,720 bytes fills that range, and a reset then starts in the middle of the
application: the robot goes dark and the bootloader stops answering.

Optiboot cannot read the fuses (it returns `0x00`), so `make fw` and
`make flash` cannot check them. They allow 30,720 bytes, the limit for a 2 KB
boot section, unless `BOOT_512=1` says the high fuse is `0xDE`; then they
allow 32,256. Give `BOOT_512=1` only for a board whose fuses you have read
over ISP. `make gate` and CI check the image with `BOOT_512=1`.

| Fuse | Value | Meaning |
| --- | --- | --- |
| Low | `0xFF` | External 16 MHz crystal, slowest start-up. Unchanged. |
| High | `0xDE` | 512-byte boot section, reset to `0x7E00`; SPI programming enabled. |
| Extended | `0xFC` | Brown-out reset at 4.3 V, the level for 16 MHz. |
| Lock | `0xFF` | No lock bits set. Unchanged. |

#### Reading and setting the fuses over ISP

Any spare board running the ArduinoISP sketch (from the Arduino IDE's
examples) is an ISP programmer. On 2026-11-29 it was a Raspberry Pi Pico
with the sketch built for the arduino-pico core, and the Nano on a breadboard
powered at 3.3 V from the Pico, since the Pico's pins are 3.3 V only:

| Programmer pin | Nano pin |
| --- | --- |
| SPI MOSI | D11 (MOSI) |
| SPI MISO | D12 (MISO) |
| SPI SCK | D13 (SCK) |
| The sketch's `RESET` pin | RST |
| 3V3 | 5V |
| GND | GND |

On the Pico these are the core's default `SPI` pins and the pin the sketch
defines as `RESET`; check both in the sketch and the core before wiring.
Do not power the Nano from USB or the robot's pack while it is wired to a
3.3 V programmer.

Read all four fuses first (`PORT` is the programmer's serial port):

```bash
avrdude -c stk500v1 -P PORT -b 19200 -p atmega328p \
  -U lfuse:r:-:h -U hfuse:r:-:h -U efuse:r:-:h -U lock:r:-:h
```

If the high fuse is not `0xDE`, write the high and extended fuses only, then
read them back:

```bash
avrdude -c stk500v1 -P PORT -b 19200 -p atmega328p \
  -U hfuse:w:0xDE:m -U efuse:w:0xFC:m
```

Writing fuses does not erase the flash, so Optiboot stays. Do not pass `-e`,
which would erase it. Then reconnect the Nano to the robot and USB, and
flash through the bootloader as usual with `make flash BOOT_512=1`.

The same programmer can read the whole flash
(`-U flash:r:flash-isp.bin:r`) to check it against
`firmware/stock/optiboot.bin`, or write Optiboot back if it is damaged. On
2026-11-29 the ISP read also showed one page, `0x6000`-`0x607F`, erased: an
Optiboot erase-then-write cut off partway, most likely when the pack sagged
while the brown-out level was still 2.7 V. Flashing again through Optiboot
repaired it.

## Host tool

`tools/tumbller.py` talks to the firmware over the serial port, or over
Bluetooth LE with `--ble`. It needs only the Python standard library, except
for `--ble`, which needs [bleak](https://bleak.readthedocs.io/) 3.1 or later
(Python 3.10+), installed in a venv, say: `pip install 'bleak>=3.1'`.

| Command | Result |
| --- | --- |
| `tools/tumbller.py monitor` | Prints what the firmware sends. |
| `tools/tumbller.py run --seconds 20 --log run.csv "2.5:v 6000" "3:b 15"` | Sends each command at its time, prints replies, logs reports to CSV. |
| `tools/tumbller.py sweep --log sweep.csv` | Steps both motors through a voltage range and fits each wheel's speed. Wheels off the ground. |
| `tools/tumbller.py recorder --log record.csv` | Reads back the flight record of the latest balance run. |
| `tools/logcut.py summary data/FILE.csv` | Rows, duration, modes and columns of a log. `slice` cuts it by time, mode and column, `transitions --col wander` lists each change of a column. |
| `tools/fit.py fit` | Fits the simulation's unknown parameters to the logs in `data/`. Needs `make simulate`. |
| `tools/fit.py motor` | Measures the motor constants from the voltage sweep in `data/`. |
| `tools/gains.py design` | Searches for balance gains on the identified plant. Needs `make simulate`. |

Opening the port resets the board. The tool sends a stop command when it
exits and refuses a balance command with no time limit. `--port` or
`TUMBLLER_PORT` selects the serial port, and `--baud` or `TUMBLLER_BAUD` its rate.
If no boot line (`tumbller imu=... link=...`) arrives at that rate, the
firmware's link rate is probably the other one (`n`): the tool opens the port
again at the other rate, which resets the board again, and says which one
answered. If neither does, it goes on at `--baud`.

### Over Bluetooth

`tools/tumbller.py --ble run ...` connects to the module named by
`--ble-name` (default "ELEGOO BT16") and runs the same commands with no cable.
Commands go to FFE2, the only characteristic that takes writes; `--ble-char` selects another. Flashing stays on
USB: the bootloader needs the reset that only the cable gives.

- The tool scans for the module for 10 s and gives a connect 10 s, and tries
  both up to 3 times. After each failed try but the last it prints why and
  tries again; after the last it exits with the reason. On the robot
  about one connect in 12 hangs and the next one works, and just after the
  cable is unplugged the module can take more than 10 s to advertise.
- Connecting does not reset the board, so the tool does not wait for a boot
  and the firmware may not be idle.
- The tool turns on the firmware's link watchdog (`h 500`) and sends a
  heartbeat (`h`) whenever it has sent nothing for 0.1 s. If no line reaches
  the robot for 0.5 s, any drive, wander, follow or motor test ends and it
  keeps balancing. The watchdog stays on until `h 0` or a power cycle.
- Every line the tool sends ends in a checksum, `*HH`: the XOR of the line's
  bytes before the `*`, as two upper-case hex digits (`h*68`, `b 30*41`;
  `core/line.h`). While the watchdog is on the firmware requires it: a line
  whose checksum does not match, or that has none, is answered `err sum` and
  changes nothing, so a heartbeat garbled on the way in cannot stop the
  robot mid-stand-up. The report's `le` counts the lines rejected
  since power-up, and the tool prints it on exit. With the watchdog off, a
  terminal at the USB port can type plain lines. The firmware and the tool
  must be updated together: older firmware takes `h*68` for a bad `h`
  command, which ends a wander or a follow.
- `monitor` over Bluetooth sends nothing at all, not even the stop on exit,
  so it can watch a run with no host, such as one the mode button started,
  without ending it.
- Lines that arrive damaged are counted and the count printed on exit.
- If the link drops, the tool sends nothing more, not even the stop, and
  exits non-zero with one line saying when ("the Bluetooth link was lost at
  7.6 s; the robot's watchdog stops a drive after 0.5 s"). The lines that
  arrived before the loss are printed, and `run`'s CSV keeps them.
- The ElegooKit phone app drives the robot over the same module, with no
  host tool (see "Phone app").
- Only one host at a time: both hosts' transmit lines meet on D0. Unplug the
  cable, or leave its port closed, while using Bluetooth.

The module runs at 9600 baud, and its rate cannot be changed from the board.
Its AT commands answer only now and then, and no set command took effect on
the robot. So the firmware's link rate is a setting: `n 1` makes
it 9600 from the next power-up, and `n 0` puts it back to 115200, the
default. The boot line says which is in use (`link=9600`). The rate covers
the USB port too, so at 9600:

- Over USB, pass `--baud 9600` (or set `TUMBLLER_BAUD=9600`).
- Reports are limited to 5 a second (`r` 40 or more). 9600 baud carries about
  960 bytes a second, and a report line is about 100. `sweep` asks for 50 a
  second, gets `err r`, and has few samples per step, so run it at 115200.
- Flashing is unaffected: the bootloader runs at 115200 before the firmware.

The firmware's `k` command, sent over USB with no Bluetooth host connected,
sends the module `AT+VERSION` and `AT+BAUD` at each of 9600 to 115200 baud and
prints the replies. On the robot only `AT+BAUD` ever answered (`+BAUD=0`, at
9600), and only now and then. The datasheet's 1-based table of rate codes is
wrong for this unit: 0 is 9600, so `k 5` is not 115200. See `k`, `n` and `h`
at the top of `fw/main.c`.

## Status

The firmware runs the control core at 200 Hz and takes line commands over the
serial port, from USB or the Bluetooth module, at its link rate: 115200 by
default, or 9600 for Bluetooth (`n`, see "Over Bluetooth"). It starts idle
with the motor driver in standby.
The commands and the report line are documented at the top of `fw/main.c`.

Safety behaviour: motors are refused while the battery reads below 6 V or if
the IMU failed to start; the control loop cuts the motors past 35 degrees of
tilt; the voltage limit starts at 3 V; a balance run can be given a time
limit; standing up by itself from a stand needs a 6 V limit and has 0.4 s
(see "Standing up"); a run stops if a motor stays at the voltage limit for 0.5 s (out of
control, or picked up with the wheels spinning); a watchdog resets the
processor if the loop stalls; and, once a host turns it on (`h`), driving
ends if no line arrives for a set time.

Checked on the board on 2026-11-16:

- The 200 Hz control tick runs with no overruns. Against the Mac's clock it
  measured 199.7 Hz. A full control period takes about 1.5 ms of the 5 ms.
- The IMU identifies as an MPU-6050 (`WHO_AM_I` = 0x68) and reads with no bus
  errors. Its start-up failed once after a reset; start-up now retries.
- IMU axes, found by moving the robot by hand: a forward lean raises
  accelerometer Y and reads positive on gyro X, and a left turn reads positive
  on gyro Z. A lean of about 30 degrees read 35 degrees, and a quarter turn
  integrated to about 90 degrees.
- Gyro offsets at rest were roughly -3.7, 2.2 and 1.1 deg/s. Those values are
  the start-up defaults; the `g` command measures them again.
- Both encoders count: left on D2, right on D4. The right wheel gave 891 edges
  when turned by hand very close to one full turn, and one revolution was
  taken as 890 edges. That was wrong: see the encoder count below.
- The battery reading rose from 4.15 V to 7.69 V when the pack was switched
  on. It reads 4.15 V from USB power when the pack is off.
- Motor polarity: with the wheels in the air, each wheel turned forward on a
  positive command and both turned backward on a negative one. At 1.5 V a
  free wheel ran at about 2.7 rad/s.
- Balance mode with the wheels in the air: the wheels drove forward on a
  forward lean and backward on a backward lean, saturating at the 3 V limit.
- Motor and balance commands were refused with the battery off.
- The voltage limit holds for the motor test command, a balance run stops at
  its time limit, and a malformed time limit is rejected.
- A watchdog reset while the motors were driven restarted the firmware 190 ms
  later with the wheels stopped.
- Tilt cutoff: with the wheels in the air, tipping past 35 degrees stopped the
  wheels, and they restarted within 8 degrees of upright.
- Balancing on the ground, free of any support, at a 6 V limit:
  - With the tilt rate gain at 3.0 V/(rad/s) the robot held within about a
    degree for 8 s, then shook at roughly 10 Hz up to the voltage limit. This
    happened in two runs out of two.
  - With that gain at 1.5 it balanced for the whole of three runs (15 s, 60 s
    and 30 s), rocking steadily by about 1 degree with a period between 1.3
    and 2.5 s and about 1 V of motor drive.
  - Two taps by hand in the 30 s run tipped it 9 and 8 degrees. It recovered
    within about 2 s each time, using at most 4.2 V.

- Motor voltage sweep with the wheels in the air (`tools/tumbller.py sweep`,
  raw log in `data/sweep-2026-11-16.csv`): from 0.75 V to 5 V each wheel's
  speed is linear in voltage at 0.26 to 0.28 V per rad/s, and 5 V gives about
  17.8 rad/s (0.40 to 0.43 and 11.5 as read with the old encoder count; see
  below). The left wheel first moved between 0.50 and 0.75 V and the right
  between 0.25 and 0.50 V. The fitted lines cross zero speed at 0.14 to
  0.29 V.

Driving and turning on the ground, checked on 2026-11-17 and 2026-11-23 at a
6 V limit (logs in `data/`). Speeds and distances are in true units, 1.545
times what the firmware reported then (see the encoder count below), and the
commands were 1.545 times what was asked for. Model figures are from
`build/simulate` with the same commands, on the identified plant (see
"Simulation against the robot"):

- 0.155 m/s forward for 3 s, then back: the robot stayed up, went about 57 cm
  out and settled 5 cm from the start. Tilt -2.6 to 5.1 degrees against -5.6
  to 6.9 in the model, peak speed 0.37 against 0.41 m/s, peak drive 3.9 V
  against 3.8 V. Speed overshoots the command by more than double in both.
- 0.46 m/s forward for 2 s, then back: it stayed up, went about 87 cm out and
  settled 2 cm from the start. Tilt -7.8 to 5.2 degrees against -9.0 to 9.2,
  peak speed 0.56 against 0.57 m/s, peak drive 5.9 V against 5.0 V. The 6 V
  limit leaves little margin at this speed.
- 1 rad/s left for 2 s, then right: it turned left first, as seen from above,
  so a positive yaw rate is a left turn. The yaw rate peaked at +1.39 and
  -1.27 rad/s, the heading integrated to about 110 degrees and back to within
  5, and tilt stayed within 4.4 degrees.
- A fall cancels a drive: tipped past the cutoff 1.5 s into a 5 s turn and
  set upright 1.4 s later, the robot balanced without resuming the turn.

### Wander

The `x` command (`core/wander.c`) drives forward at 0.23 m/s until it bumps
into something, backs up about 9 in (0.235 m), turns a random 95 to 175
degrees and repeats. Those are what it did in every run below; they were set
as 0.15 m/s and 6 in when wheel travel was read 1.545 times low.

- The ultrasonic sensor sees most obstacles first. From a reading of 50 cm
  the speed falls in proportion, to half at 20 cm, and two readings in a row
  at 20 cm or less (75 ms) count as a head-on bump before contact. A reading
  of 0, no echo, is clear. The thresholds are raw readings, uncorrected. The
  robot closes at about 0.21 m/s by the sensor, and 20 cm read is about 15 cm
  from its front. Run over `data/range-approach-2026-11-23.csv` the stop
  fires at 9.26 s, 0.7 s before contact; in simulation, at the true
  0.23 m/s, it stops 13 cm short and comes no closer than 10 cm.
- Touch stays as the fallback, for what the sensor misses: an obstacle below
  its beam or one that returns no echo. While slowed, the stall is judged
  against the slowed speed, and only once the speed target has stopped
  falling for 0.5 s: slowing down, the robot leans back and its wheels
  undershoot the falling target. So a stall while slowing is seen
  about 0.65 s after the robot stops closing on what the sensor sees.
- The side IR sensors see obstacles at the front corners, which the
  ultrasonic misses (see "Side IR obstacle sensors"). One that either sees
  is a bump on that side, before contact, and the robot turns away from it;
  one both see is head-on. Not yet checked on the robot.
- On the robot, 2026-11-26 (logs in `data/`): head-on at a wall it slowed
  from 48 cm read and stopped by range at 19.4 cm, coming no closer than
  15.9 cm read, 11 cm from its front by tape. A chair leg
  returned a patchy echo until 44 cm, then stopped it the same way, about
  12 cm short. A low box under the beam and a cork sheet leaning back at
  45 degrees, which deflects the pulse, were not seen and were caught by
  touch; so were a large pillow and a wall grazed at 15 to 20 degrees. Driving
  8 m alongside a wall 10 cm off, side echoes came as single short readings
  and it never stopped; no run stopped on floor echoes in open space. Slowing
  for the chair leg, the wheels fell to 26% of the slowed target at one
  report, under the stall fraction but not for long enough to count.
  The loop's longest period was 2.08 ms, with no overruns, at up to 20
  reports a second.

- A bump is inferred from motion: once the speed has ramped up, and not
  fallen for 0.5 s, the wheels stalling below 30% of it for 0.15 s, or a
  forward lean past 10 degrees.
  Driven into a wall (`data/bump-run1-2026-11-23.csv`) the robot stalled
  within about 0.15 s of contact, and the detector fires about 0.27 s after.
- The side comes first from the yaw rate. A corner that catches first snaps
  the robot round toward it, +3.00 rad/s for the left and -3.38 for the right
  in the angled-wall runs; head-on it stayed under 0.2. With the peak held and
  fading over 1 s, a bump past 1 rad/s turns away from that side.
- A hit with no snap still turns the robot a little toward the side held
  back, and the yaw loop drives that wheel harder to undo it. So the drive's
  left minus right, against its level while cruising (the yaw integrator's
  share for the motors' mismatch, a few tenths of a volt), is the second signal: a peak
  of 0.3 V or more, held and fading over 1 s like the yaw's, turns away from
  that side. Otherwise the direction is random. Either signal marks
  contact, so it sides a stop by range too: a corner can hit as the sensor
  sees what it hit.
- Replayed over the 2026-11-26 logs: grazing a wall on the left at 15 to 20
  degrees peaked at only 0.16 rad/s but 0.35 V, and a pillow at 0.66 rad/s
  and 0.94 V, both now left; the wall on the right, which the sensor saw as
  it hit, -1.42 rad/s, now right where a stop by range was taken as
  head-on. The three tyre strikes
  keep their sides, the closest now 33% over the yaw threshold rather than 7%
  (the 1 s fade) and 8 times over on the drive. The head-on bumps and stops
  stayed under 0.27 V, the cork sheet's being the highest, so the margin to a
  graze is small. The left-strike log's last bump, read head-on at the time,
  now goes right on -0.90 V and a -0.77 rad/s twitch. Not yet checked on the
  robot.
- The back-up is measured from the furthest point reached, slows into its end,
  and the robot then steers to that point through the settle and the turn.
  Without that hold the speed loop crept it back toward the obstacle: a
  back-up of about 7.7 in ended about 4 in from the obstacle by eye, and the
  creep grew run to run. With the hold some creep remains.
- A back-up can be stuck: to back up, the robot first rolls forward to lean
  back, and pressed against an obstacle it cannot. On 2026-11-27 the wheels
  barely turned for 3 s of a back-up while the speed loop wound the drive up
  to 5.6 V, then broke free and the robot fell
  (`data/wander-untethered-ble-2026-11-27.csv`). Once the speed target
  has ramped to the back-up's, the wheels running more than 70% of the
  back-up speed (3.3 rad/s) behind it count as stuck. The time counts up
  while they do and down while they do not, so brief creeps either way
  neither start nor reset it, and at 1 s the back-up ends where the robot
  is: the loop's integrators and speed target are cleared, as on arming,
  `wander: back-up stuck` is printed, and it settles and turns as usual. Fed
  the 53 recorded back-ups in `data/`, the 52 that were not pinned lagged like
  that for at most 0.57 s, and the pinned one is caught at 178.15 s, 0.85 s
  after its target ramped and 2.2 s before it broke free. In simulation,
  against a wall that also stops the body leaning back, the back-up without
  the check winds the integrator up to its 4 V limit and carries it into the
  settle and the turn; with it, the integrator stays under 1 V.
- A back-up can also crawl to its end. In the untethered run of 2026-11-27
  (`data/wander-untethered-ble-2026-11-27.csv`) 8 of the 12 back-ups ran
  to the 6 s time-out, against 1.6 to 3.4 s in the other logs: the wheels
  lurched back past the speed target, then all but stopped 1 to 5 cm short
  with the drive under 1 V and crept the rest, ending 1 to 4.5 cm short
  anyway. So within 1.5 rad (4.9 cm) of the end, the wheel speed smoothed
  over 0.5 s falling below 1.5 rad/s ends the back-up there; the settle and
  the turn still steer to the end point. Replayed, it ends 10 of that run's
  back-ups 0 to 2.4 s sooner, 11.2 s in all, and of the other 41 back-ups in
  `data/` only two that also crawled (4.7 and 5.1 s). Two of the time-outs
  crept at about 1 rad/s and are not caught: the speed loop barely moves the
  wheels at that speed on that floor. Not yet checked on the robot.

  The crawl is most likely the floor, not the motors. Cruising on that
  floor the robot leaned 4.4 degrees forward, against 1.0 to 2.6 in every
  other wander log in true units (1.3 and 1.4 on the hardwood of
  2026-11-28), with the drive within 0.1 V of theirs, and while crawling back
  it leaned 2 to 4 degrees back. Counting a crawl as the speed target 1.5 rad/s or more back
  with the wheels, smoothed over 0.5 s, slower than 1.5 rad/s, 8 of its 12
  back-ups crawled for over 1.1 s, the pinned one (4.2 s) included, and none
  in the other logs did (at most 1.0 s, the first on 2026-11-28). More dry
  friction in the motors needs more drive but no more lean; a drag at the
  floor against the motion either way, rolling resistance as on a soft floor,
  needs a lean into the motion and little more drive. In the model
  (`roll_resist` in `sim/plant.h`), three times the motors' friction leaves
  the cruise lean and the back-ups as they were (2.6 s at most), while a drag
  of 5% of the robot's weight leans it 3.5 degrees further into the cruise,
  stops a back-up dead for up to 0.9 s and makes the longest 4.9 s, against
  2.7 s on a hard floor (`sim/test_wander.c`). The robot crept longer, so its
  floor dragged at least that much. The speed loop must then lean the robot
  back by about 3 degrees before it moves at all, and its integrator, with
  `ki_vel` at 0.26 V/rad, is slow to make up the difference. A drive offset in
  the direction of motion, which would cancel motor friction, makes the model's
  back-ups slower on both floors; a lean into the motion fixed at the drag's
  shortens them on the soft floor but doubles the hard floor's peak lean to
  20 degrees, and a faster integrator while the wheels are stopped tips it
  over. So nothing is compensated yet: a fix needs to learn the floor's drag
  as it goes.
- Four wander runs, the longest 120 s with 8 full cycles: the robot stayed up
  until the balance time limit stopped the motors, every turn was within the
  range, both side bumps turned away, and the 6 head-on bumps split 3 and 3.
  It set off again 14 to 28 cm back from the furthest point reached, by its
  own estimate, 21 cm on average. A time limit cuts the motors at once, so the
  robot then topples: at the end of the 120 s run it was mid-turn and passed
  the 35 degree cutoff 0.6 s later.

With no host, the mode button starts a run (see "Mode button"): power-up is
always stopped, and a long press starts the selected mode. The untethered
start, `u 1`, is gone. At first it balanced by itself once held upright for
3 s and wandered 2 s later; that start was checked on the cable on
2026-11-23, and its runs ended once in a fall with the cable still attached,
once when it was picked up, and once in a fall while pinned. Later it only
waited for a long press from a start position, with the rear LEDs
cyan, which left too little to keep. `u` is now an unknown command, answered
`stopped` like any other. Its EEPROM byte (address 0) is left unused, not
reused, so a robot that still holds `u 1` from before boots stopped as any
other does.

The flight record (`l`, or `tools/tumbller.py recorder`) keeps the last 8 s of
the latest balance run at 10 Hz in EEPROM: tilt, wheel speed, yaw rate,
drive, and the wander phase, with why the run ended. A fall or a saturated
drive freezes it 0.5 s later. Against the live log of the same run it agreed
to within its steps (0.5 deg, 0.1 rad/s). Wheel speed saturates at
12.7 rad/s in the record, which a robot spinning its wheels in the air
exceeds.

### Follow

The `f` command (`core/follow.c`) keeps the ultrasonic reading at 20 cm
(`f MM` for another, 150 to 400 mm, clear of the 10 cm it brakes to) from an object ahead: it drives toward
one farther away and backs away from one closer, which covers both of the
stock firmware's follow modes. The speed limit and ramp are those of `d`.

- Speed: the object's own speed, from how fast the range changes plus how
  fast the robot goes, smoothed over 1 s, plus 0.5/s times the range's error
  beyond 2 cm. Without the object's speed the robot lagged a box moving at
  0.1 m/s by 20 cm; at a gain of 1/s it oscillated. Standing still, the
  model's robot rocks about 5 cm on its gear play, and the 2 cm deadband
  keeps the range loop from pumping that.
- Closing, it goes no faster than it could stop from by 10 cm read, at half
  the ramp limit, so a box that stops dead is not hit, and the faster the
  object, the farther back the robot follows it. At 50 cm read, the edge of
  the window, that is about 0.24 m/s; a box going faster gets away.
- Readings from 30 to 500 mm are an object; others, and no echo, are not.
  The stock firmware follows from 3 to 35 cm, but in the model a box pulling
  away soon leaves a 35 cm window.
- It turns at 0.8 rad/s toward the side IR sensor that sees something, when
  only one does.
- With no range, whether the IR sensors see something or not, it holds
  where it can stop from the point the range was lost, at the ramp limit,
  steering back to it as wander does after a back-up, so the speed loop does
  not creep it. Once nothing has been seen by either sensor for 1 s, the
  report line's `x` goes from 6, following, to 7, holding. It follows again
  as soon as something is back in range, and never wanders off by itself.
- It ends as a wander does: a fall, the time limit, the link watchdog, any
  command line but `h`, or a press of the mode button. The LEDs show violet.

In simulation (`sim/test_follow.c`), against a box moving away at 0.05, 0.1
and 0.2 m/s for 6 s and then stopping dead, the robot keeps pace, never loses
it, stops at least 4 cm short of it, and settles back at the target range
within 3 cm on average; it backs away from a hand pushed toward it; with
the box taken away it holds for 12 s, on average within 7 cm of where it
followed and creeping under 1 cm, rocking on its gear play as it does
following a box that stands still; a box at 0.4 m/s gets away, and the robot
holds the point it chose when it lost the range, more than 5 cm past where
it lost it, rather than driving back; and it turns about 30 degrees toward a
box seen only by a side IR sensor, then keeps its distance. The checks pass
with other noise seeds (`make seeds`) as well as the default.

A short press of the mode button switches a wander to follow, and a follow
to balance (see "Mode button").

Still to check on the robot: following a hand and a box, forward and back;
the turn toward a side IR sensor; holding still with nothing in sight; and a
box that stops dead.

### Ultrasonic range sensor

`fw/ultrasonic.c` reads the sensor on the front: trigger D11, echo A3, the
pins in Elegoo's published source. A 10 us trigger every 50 ms; the echo is
timed in its pin-change interrupt against the tick timer (`tick_now`, 4 us
steps now, 0.5 us before), so the control loop never waits. The report
line's `d=` is the distance in mm, 0 when there was no echo within 4 m.
Checked on 2026-11-23:

- Against a wall at distances measured with a tape, from the sensor's face:
  20 cm read 22.0 cm, 60 cm read 63.2 cm, each steady to about +-0.5 cm. That
  is 1.03 times the distance plus 1.4 cm; it is not corrected.
- Balancing and driving at a wall (`data/range-approach-2026-11-23.csv`), it
  read smoothly from 82 cm down to the wall with no missing readings, and
  33 to 61 mm with the robot in contact and leaning on the wall: its face is
  a few cm behind what touches first.
- The loop's longest period stayed at about 1.2 ms of the 5 ms on the bench
  and at most 1.9 ms while balancing and driving, with no overruns.

The same approach showed the distance falling 1.37 mm per mm of wheel travel,
which led to the encoder count below.

### Side IR obstacle sensors

`fw/ir.c` reads the infrared obstacle sensors at the front corners: two
IR LEDs on D9, active-low, and a 38 kHz receiver on each side, left on A0 and
right on A1 (Elegoo's schematic and Lesson 3). Not yet checked on the robot.

- D9 is Timer1's output OC1A, so Timer1 makes the carrier, 38.10 kHz, in
  hardware: exact, with no CPU cost and no jitter from other interrupts. The
  200 Hz control tick moved to Timer2, as a 1 ms interrupt counted in fives,
  and `tick_now` went from 0.5 us to 4 us steps, 0.7 mm of ultrasonic range.
- Every 15 ms a 1 ms burst goes out, about 38 cycles, as in Elegoo's source,
  which bit-banged it. A receiver output that falls within 2 ms of the
  burst's start is a hit on that side. Elegoo's code counted any low pulse
  in 50 ms windows; tying hits to our own burst should reject most light
  that does not come from it.
- An obstacle on a side is 5 or more hits in the last 8 bursts (120 ms). The
  report line's `ir=` gives each side's count, 0 to 8.
- The receivers share the port C pin-change interrupt with the ultrasonic
  echo, so each handler looks only for changes on its own pins.
- In wander, an obstacle either sensor sees stops the robot, which backs up
  and turns away from that side. A touch with no yaw snap, or a stop
  by range, takes its side from the IR sensors when just one of them sees
  something in the same period.
- A prediction: with no distance to slow by, the ramp limit takes about
  17 cm to stop the robot from 0.23 m/s (`closed_loop_ir_stop` in
  `sim/test_wander.c`), so it still reaches what the sensors see closer than
  that, though slower and knowing the side.

Still to check on the robot: the range against a white and a dark surface
at several distances and angles; false hits in open space and in sunlight
(the manual's "issues" item 5); the loop time; and the ultrasonic readings
with the new time base.

### Status LEDs

`fw/leds.c` drives the four WS2812B RGB LEDs chained from D3 (Elegoo's
schematic and Lesson 5), two at the back and two at the front. What they show
is chosen in `core/status.c` and tested in `sim/test_status.c`. Not yet
checked on the robot.

| Colour | State |
| --- | --- |
| front the selected mode's colour, rear white | idle (stopped), with the mode the button would start |
| magenta | open-loop motor test (`m`) |
| cyan | balancing but not yet upright, standing up included |
| green | balancing |
| blue | wandering; the rear pair white while it backs up |
| violet | following |
| yellow | link lost (`h`), until a line arrives |
| red | fell while balancing, until set upright or a command |
| orange | stopped by a low battery or a saturated drive, until a command |
| white, blinking 3 times | a long press is starting a run (1 s, then the run starts) |
| red, blinking 2 times | a long press's start was refused: `err battery` or `err imu` (0.6 s, nothing starts) |

- A battery reading below 6.5 V for 2 s turns the rear pair red over any of
  these but red and orange, and stays until the pack is switched off.
- Green, blue and violet are the mode button's balance, wander and follow
  (see "Mode button"): on the front pair alone, the mode selected while
  stopped; on all four, the mode running, a button run's included before
  its wander or follow drives. Violet is 120, 0, 255, half magenta's red, to
  read apart from magenta and blue; still to check on the pixels. Runs
  so far read 6.7 to 7.7 V; a run stops below 6.0 V. The stock firmware
  warns below 7.8 V and stops at 7.0 V.
- `c LEVEL` sets the brightness, 0 (off) to 4, kept across power-off; the
  default, 3, is the stock firmware's. The top step is 100 of 255, to keep
  four white LEDs well under the 240 mA they would draw at full scale.
  `c R G B` shows one colour on all four, and `c` goes back to the status.
  Unlike the stock firmware, there are no animated light shows.
- The LEDs need 0.35 us and 0.9 us pulses, so a frame is sent from
  cycle-counted assembly with interrupts off: about 123 us for the four.
  Interrupts are delayed, not lost: encoder edges are about 0.6 ms apart at
  top speed and the UART holds the two bytes that can arrive meanwhile. The
  ultrasonic echo is timed in an interrupt, so frames go out only just before
  a trigger, 45 ms after the last one, when no echo is under way.
- A frame goes out only when the colours change, at most 5 a second, and
  once at power-up, which clears what a reset left lit.

Still to check on the robot: every colour seen; the loop time (`us=`) and
overruns while frames go out; encoder counts unchanged against a run with the
LEDs off (`c 0`); and ultrasonic readings unchanged.

### Mode button

The expansion board's MODE button S2, on D10 (Elegoo's schematic and
Lesson 5), starts, steps and stops a run with no host. The pin is polled at
200 Hz; `core/button.c` debounces it and times the press, tested in
`sim/test_button.c`.

A run the button starts uses a **6 V limit**, and
the limit set before (3 V at power-up, or `v`) comes back when the run stops.
A `v` during the run is kept. On the robot on 2026-11-27, a button-started
balance at the 3 V default saturated the moment a finger pressed the button
again, and the saturation stop cut it
(`data/balance-timer2-ble-2026-11-27.csv`). Checked on the robot then, under
an earlier press map: short presses start a balance, and long presses
turned the untethered start on and off.

The press map is in `core/button.c`, also tested in
`sim/test_button.c`. The button's modes are **balance, wander and follow**, in
that order round. One is always selected, kept in EEPROM next to the
brightness and link-rate bytes and written only when it changes; at power-up
the last one used is selected, and erased EEPROM selects balance. Power-up is
always stopped, so a long press starts the selected mode. Picking the
robot up stops a run by itself (the saturation stop), so a short press never
needs to.

The saturation stop cuts the motors once one has been held at the voltage
limit for 0.5 s. Held in the hand, the wheels spin free and the body does not
answer the drive. On carpet on 2026-11-29 a wander set off hard, the drive
reached the 6 V limit while it caught a lean of 14.5 degrees, and the tilt was
already coming back at 0.35 to 0.87 rad/s when the stop cut it at 1 degree. It
fell forward (`data/wander-carpet-noprop-fall-2026-11-29-record.csv`).
So a period at the limit counts only if the tilt rate is not running against
the drive (the two motors' sum, which is what pitches the body) by more than
0.2 rad/s (`TB_SAT_CATCH_RATE` in `core/control.h`). Such a period pauses the
count rather than clearing it. In the model, a
wander set off on a drag of 5% of the robot's weight takes a shove either
way. It catches itself after up to 0.8 s at the limit, and the stop spares
every catch that held the limit for under 1 s. A shove it still stops would
have toppled it anyway, or held the wheels at their top speed for over a
second with the tilt barely moving. From the drive and the tilt alone that
looks the same as a robot held in the hand. Lifted while wandering and held
still, it stops within 2 s, as before. Swung evenly in the hand, up to 10
degrees either way at 0.5 to 4 Hz, it stops within 4 s
(`saturation_count_rules`, `saturation_stop_spares_a_catch` and
`saturation_stop_on_pickup` in `sim/test_balance.c`). A hand that tips it
slowly against the drive and back quickly delays the stop further, since only
the quick swings count, but every swing back counts, so it still stops.

| Press | Stopped | Running |
| --- | --- | --- |
| short | select the next mode | switch to the mode after the one running, without stopping; it is then the selected one |
| long (2 s) | start the selected mode | stop at once |

- Starting: a balance with no time limit at a 6 V limit, as `b`: hold it
  still at its balance angle to start (see "Balance trim"), or leave it on
  its stand: with θ0 saved it stands up from there (see "Standing up"; with
  none saved it arms leaning on the stand). For wander or
  follow, once it has been upright for 2 s, it wanders as `x` or follows as
  `f`, so the push of the press has settled first. The robot balances in
  all three modes.
- Switching: a wander or a follow ends at once; the next one starts after
  2 s upright, as when starting. A switch from a `b`, `x` or `f` the host
  started carries the run on as a button run. The voltage limit stays as it
  was: the operator's for a host run, so a press never raises a limit set
  with `v`.
- A fall ends a wander or a follow, as it does for `x` and `f`; set upright
  again, a button run starts it again 2 s later. Any command line but `h`
  ends a button run's mode, leaving the robot balancing.
- Running is a balance run or a motor test. A motor test is not one of the
  modes: any press ends it.
- A press counts once the pin has read pressed for 50 ms, and a short press
  acts when it is let go. A long press acts at 2 s with the button still
  down, so the robot stops then; letting go afterwards does nothing more.
- A long press that starts a run first blinks all four LEDs white at
  full brightness, whatever `c`, three times over 1 s (200 ms on, 200 ms
  off: one frame change per 200 ms, the fastest the LED pacing allows), and
  only then starts the balance run, so its stillness capture and any
  stand-up begin after the hand steadying the robot has let go. Any press
  during the blinks stops it, printing `button: stop`; a command line, or an
  app button other than its release (`s`) and its LED buttons, also stops
  it, with only its own reply. A long press
  that stops a run acts at once.
- A long press whose start is refused, `button: err battery` (the
  pack switched off, say) or `button: err imu`, blinks all four LEDs red at
  full brightness twice over 0.6 s, at the same pace, then shows the status
  again, and starts nothing. Presses act as usual during these blinks. A
  short press, or a long press that stops a run, never blinks red.
- Each press prints what it did: `button: mode wander` (selected),
  `button: start wander`, `button: switch follow`, `button: stop`, then
  `button: wandering` or `button: following` as the drive starts, or
  `button: err imu` or `err battery` when balancing is refused. Like a
  command line, a press clears a red or orange LED state.
- The LEDs tell stopped from running at a glance: stopped, the selected
  mode's colour (green, blue, violet) on the front pair and white on the
  rear; running, the mode's colour on all four (see "Status LEDs").
- Presses are ignored while `k` talks to the Bluetooth module.
- The stock firmware steps through idle, follow, obstacle avoidance, follow
  backward and light show on each press, with a 500 ms lockout instead of a
  debounce. D10 is also OC1B and SPI SS; neither is used.

Still to check on the robot: each short-press step while stopped, with
its front-pair colour; a long press starting each mode; live switching
balance to wander to follow to balance; a long press stopping each mode; the
selected mode kept across power-off; and the violet against magenta and
blue.

Still to check on the robot: with EEPROM byte 0 still holding `u 1`
from before, power-up comes up stopped (the selected mode's colour in front,
white at the rear), and `u 1` gets the unknown-command reply, `stopped`.

### Standing up

From a stand it rests on, the robot stands up by itself instead of needing to
be held upright, as the stock firmware does from a forward lean. The
logic is in `tb_loop_step` (`core/control.c`) and tested against the plant in
`sim/test_standup.c`, where the stand is a lean the body cannot pass
(`rest_front`, `rest_back` in `sim/plant.h`).

Every angle here is measured from the balance trim (below), which is 0 on a
robot that balances upright.

**A run started from idle tells a hold from a stand by the saved θ0**
("Balance trim" below). With θ0 saved (not 0), lying still within 6 degrees
of it is a hold: it captures there. Further, from 6 to 25 degrees either way,
it is a stand, and it stands up from there, measured from θ0; the two bands
meet, so there is no lean between them where it does nothing. Beyond 25
degrees, or below 6 V, it waits to be held. The robot's lengthened back
stand rests the body at 6.9 degrees read, steady (the owner's measurement
over USB, with the robot running firmware built from `48ccf2a`; that
log is not in `data/`), 10 to 13 degrees
behind a θ0 of 17 to 20, so a run started on it stands up. The model takes
it as 7 degrees. With no θ0 saved (0: never
set by `t`, erased EEPROM, or `t 0`), lying still anywhere within 30 degrees
read captures that lean and arms leaning on the stand; until
it has armed it does not stand up from within 30 degrees.

- In a balance run, not yet armed, lying still (tilt rate under 0.1 rad/s)
  for 1 s at a lean of 6 to 25 degrees read, forward or back, the loop arms
  there. The balance controller drives the wheels under the body, at the
  voltage limit from about 12 degrees up (from 10 it asks for 4.6 to 4.8 V,
  below), and its tilt rate term brakes the swing past upright.
  Within 8 degrees it carries on balancing, nothing restarted.
- Only with at least 6 V to drive it: the `v` limit and the battery reading
  both. At the default 3 V limit it waits to be held upright, as before. The
  mode button's runs are at 6 V, so with θ0 saved they stand up from a stand
  by themselves; with none they capture first within 30 degrees read (above).
- It has 0.4 s to come up. If it does not, or tips past the 35 degree cutoff,
  the motors stop, the run records a fall, and it does not try again until it
  is held upright or the next run.
- After any fall past the cutoff, or a fault, it does not try either until
  held upright or the next run: a robot that fell may come to rest in the
  window, and is not on a stand.
- While it stands up it is armed but not upright: `d`, `x`, `f` and the
  button's wander and follow wait, the LEDs stay cyan and the saturation stop
  does not count. It prints `standing up`, then `stood up` or `stand-up failed`.
- Once up, it moves about 8 cm (2.5 rad of wheel travel) away from the
  stand, back after rising from a forward lean and forward after a backward
  one, and holds there. The speed target rises to 0.1 m/s and falls back
  within the `a` ramp, as a drive's does. Holding where it armed, right by
  the stand, each swing of balancing bumped a prop left in place. Before this
  change, on the robot, that kept a ±4 degree rock going, where with the prop
  pulled away by hand it settled within about 1.3 degrees of its mean lean
  (`standup-forward-ble-2026-11-27.csv`, `standup-backward-ble-2026-11-27.csv`
  in `data/`). The move itself is still to check on the robot (below).
  The move takes about 1.5 s, so it is done before a button run's drive
  begins, 2 s after it is upright. A `d`, `x` or `f`
  started meanwhile takes over and drops the rest of the move.
- Not capturing (a run already under way), a stand that holds it at less
  than 8 degrees is no stand to it: it arms there as if held upright, so it
  neither stands up nor moves off, and the rock goes on. Capturing with θ0
  saved, a stand 6 to 8 degrees off it is a stand: the stand-up is over the
  period it starts, inside the 8 degree window, and it moves off. The window
  started at 12 degrees before a saved θ0 told a hold from a stand.

An exploratory pass over the model, at a 6 V limit, found that it stands from
up to 28 degrees, in 0.09 s from 12 degrees and 0.34 s from 28, and swings 9
to 19 degrees past upright, with the battery at 6.2 V the same; at 4.5 V it
reached only 20 degrees and at 3 V 14. The tests hold less: from 10 to 24
degrees either way at 6 V, it is up within 0.4 s and swings under 25 degrees
past upright. From 10 degrees the controller asks for 4.6 to 4.8 V, under
the limit, and is up in 0.03 s, 9 to 10 degrees past upright. The model's stand has no friction, so a body pinned to it is carried
along by the wheels; on the robot it may need more or less. To test the move
off, the stand is then left where the body pushed it furthest, touching the
body 15 cm above the axle (`rest_height`, a guess), and stays put from once the
body draws back from it: from each of those rests, the robot ends 12 to 18 cm
clear of it and does not touch it again. Holding where it armed instead, it
ends 2 to 10 cm clear, the closest from backward rests. The IMU reads a
lean about 1.17 times too large, so the 25 degree limit is about 21 degrees
true. Most falls logged in `data/` came to rest at 58 to 72 degrees read,
forward or back, on the ground, and in that pass nothing from 36 degrees up
reached upright at any limit up to 7.2 V. But after the fall in
`drive-run3-ramp10-2026-11-23.csv` it read 17 to 25 degrees for about 1.6 s, inside
the window, which is why a fall rules a stand-up out.

Still to check on the robot: the lean it rests at on its stand, forward and
back; a stand-up from each, at full and low battery; how far it swings past
upright; and that a robot left lying after a fall does not try. With the prop
left in place, from both rests: that it moves off and does not rock against
the prop, settling within about 1.5 degrees of its mean lean.

### Balance trim

With the clip-on back stand on, the robot's centre of mass sits behind its
axis: as the owner measured it (those logs are not in `data/`), it read
0.2 degrees with the body vertical, -14.8 resting on the stand, and balanced
at +17 to +25. The firmware balanced about 0 degrees, so a
stand-up from the back stand brought the body to 0, where it was still
falling back, and the saturation stop cut it. The trim, θ0, is the tilt read
at which the robot balances, and every angle is measured from it: the
balance set-point, the 35 degree cutoff, the 8 degree re-arm window, the 6
to 25 degree stand-up window and its `stood up`, wander's 10 degree propped
lean and the lie-down's settle and tip. The logic is in `tb_loop_step`
(`core/control.c`), tested in `sim/test_trim.c` against a plant whose centre
of mass is off the axis (`com_offset` in `sim/plant.h`), at 0 and 20 degrees.

- **Captured at the start.** A balance run started from idle (`b`, the mode
  button's long press, the app's buttons) arms where the robot is held still:
  tilt rate under 0.1 rad/s for 0.5 s. θ0 becomes that tilt. Until it first
  arms, this replaces arming within 8 degrees: held but swaying, it waits. A
  `b` while already balancing goes on as before, with no capture.
- **Within 6 degrees of a saved θ0** (the owner's decision). With θ0
  saved (not 0), a still hold within 6 degrees of it, and within 30 degrees
  read, captures: held at +17 with θ0 17 or 20, it captures there and
  balances. Further from θ0 it is resting on a stand, and stands up from it
  (above) within 25 degrees, or waits beyond that. So the lengthened back
  stand, 10 to 13 degrees behind θ0, stands up. A hold by hand more than 6
  degrees off θ0 is taken for a stand too, and at 6 V it stands up in the
  hand after 1 s.
- **Anywhere within 30 degrees with none saved**. With θ0 at 0, as on
  a robot never given one by `t`, any still hold within 30 degrees read
  captures, wherever the run started: held at the balance angle of about +17
  or +20, it captures there and balances. A robot lying still on a stand
  within 30 degrees read captures that lean as θ0 and arms leaning on it,
  and the stand-up from it never runs. In the model it then stays armed
  leaning on the stand, the motors under 0.5 V, with no saturation stop, and
  θ0 stays at the lean (`captures_on_a_stand` in `sim/test_trim.c`). A
  clean stop does not save it (below), so the next run, with none
  saved still, captures wherever it is held.
- **Saved by `t` only, with none saved**. A capture with none saved
  may be a stand's lean, which the robot cannot tell from the balance
  angle. Kept, the lengthened back stand's 7 degrees read would put the
  balance angle 10 degrees off θ0, outside the 6 degree band: every later
  hold there would be taken for a stand, and at 6 V the robot would stand
  up in the hand. So the end of a run started with none saved never writes
  θ0, whatever it captured or refined to; `t DEG` saves the first one, read
  from the `t0=` a held run shows (`stand_capture_not_saved` in
  `sim/test_trim.c`).
- Beyond 30 degrees read it never captures. Before this capture with none
  saved, a hold more than 12 degrees from upright or from θ0 was taken for
  a stand: with θ0 0, a long press while held still at +20 stood up and
  drove the robot back onto its stand, and with θ0 20 a hold at +17.4 never
  armed (checked on the robot; those logs are not in `data/`).
- **Refined while balancing.** While balancing upright within 8 degrees of θ0
  with nothing driving it (no drive, wander, follow, lie-down or move off a
  stand, and the speed target at zero), θ0 follows the mean tilt read, with a
  10 s time constant, within 30 degrees. At the end of a run it is written to
  EEPROM (byte 4, in quarter degrees) only if a θ0 was saved when the run
  started, it moved more than 1 degree, and the robot is still balancing when
  the run stops, not fallen and not stopped by the saturation stop, so writes
  stay rare and a capture that went wrong is not kept (`tb_trim_save` in
  `core/control.h`).
- **The ground.** Past 55 degrees read it also disarms, as past the cutoff,
  whatever θ0: falls in `data/` came to rest at 58 to 72 degrees, which with
  θ0 above 23 degrees is inside 35 degrees of it.
- **By hand.** `t DEG` sets it while idle (whole degrees, -30 to 30; `t 0`
  clears it), and the report's `t0=` (0.01 degree) gives it, idle too: a
  separate print command did not fit in flash. Erased EEPROM reads as 0, and
  so does a θ0 within 1/8 degree of 0, which is kept as none saved.
- **Not kept after a fall.** A run started from idle, or after a fall
  without a stop, starts from the saved θ0, not the one a run that fell or
  saturated left, so it tells a hold from a stand by that. Until then
  `t0=` shows the one that run left.
- The report's `t=`, and the flight record's, is the tilt measured from θ0,
  and `t0=` is θ0: the tilt read is their sum. With θ0 at 0, as on a robot
  never given one by `t`, both are as before.

With the stand on, hold the robot still at its balance angle and start the
run (or start it, then pick it up and hold it there): it captures there, if
that is within 6 degrees of the θ0 it has, or with none saved. With none
saved, read `t0=` once it has balanced a while and save it, to the whole
degree, with `t` (for example `t 17`): only then does a run started on the
lengthened back stand, 10 degrees behind it, stand up. Started lying
on the lengthened back stand, at 6.9 degrees read, with θ0 saved at 17 to
20, it stands up (above). Taking the stand off again, θ0 at about +17 is
more than 6 degrees from upright, so a hold near upright would stand up:
`t 0` first, then a run held near upright captures about 0. `t 17` sets it
back by hand.

**Standing up from the back stand.** The model stands up the same about any θ0
(`back_stand_reach` in `sim/test_trim.c`, with the window widened to 36
degrees, each row asserted there): at 6 V from 28 degrees off θ0 but not
from 32 or 35; at 7.2 V from 32; at 8.1 V from 35. At 7.2 V from 35 it lies
right at the 35 degree cutoff and comes up or not with the battery reading,
so that is not asserted. So the
old back stand, 35 degrees behind θ0, was beyond a stand-up at 6 V, and
also beyond the 25 degree window; the firmware did not try. The lengthened
one holds the body at 6.9 degrees read, 10 to 13 degrees behind θ0, and
in the model, with the centre of mass 17 degrees back and the stand at 7
degrees read, it stands up at 6 V and balances at θ0 from θ0 saved at 17 or
20 (`stands_up_from_the_lengthened_stand` in `sim/test_trim.c`).

Leaning about 20 degrees forward, the ultrasonic sensor aims down, at the
floor about h / tan 20° ahead (25 to 30 cm at this sensor height), so wander
and follow may take the floor for an obstacle. That can only be judged on the
robot.

Still to check on the robot, with the stand on: start held at the balance
angle and read θ0 (`t`, or `t0=`); balance, wander, follow and stand up from
the lengthened back stand (expected to stand up and balance with
θ0 saved); the ultrasonic's readings over
open floor. Then the same with the stand off, where θ0 should come out near
0.

### Phone app

The stock robot is driven from the **ElegooKit** app ("ELEGOO BLE Tool",
iOS and Android) over the same Bluetooth module, and the firmware takes its
buttons too (`core/app.c`, tested in `sim/test_app.c`). Set the link
to 9600 (`n 1`) first. The app sends each button as a single byte with no
line ending, and `b`, `l` and `s` already mean balance, flight record and
stop as lines, so:

- A byte from the app's set that starts a line, with nothing after it for
  50 ms, is the app's, but **only while the link watchdog is off**. The host
  tool always turns the watchdog on (`h 500`) and checksums its lines, so its
  commands are never taken for the app's; with the watchdog on, a lone byte
  waits for its line ending as before. A line with its ending is parsed as
  today. Typing one letter at a time in a raw terminal at the USB port can
  look like the app: `s`, then a pause before Enter, is the app's release,
  not a stop.
- The same byte again within the 50 ms, a held button repeating, acts on the
  first at once and waits on the second. Two different app bytes together,
  such as `b5`, are a line.

| App byte | Button | What it does |
| --- | --- | --- |
| `f` `b` | joystick forward, back | drive at 0.2 m/s as `d` for 1 s, again on each repeat; balancing upright only |
| `l` `i` | joystick left, right | turn at 1 rad/s, the same way |
| `s` | joystick release | stop the joystick's drive and keep balancing. Not the host's `s` line, which drops the robot. A wander or a follow goes on |
| `1` | follow | follow, as `f` |
| `2` | obstacle avoidance | wander, as `x` |
| `5` | stand up | a balance run, which arms once held still within 6 degrees of a saved θ0 or stands up from a stand 6 to 25 degrees off it; with none saved, arms once held still within 30 degrees, on a stand too |
| `4` | tilt forward | lie down backward, onto the back stand (below) |
| `9` `7` `8` `6` | brightness | LEDs off, a step dimmer, a step brighter, the default (`c` levels, kept across power-off) |
| `0` `3` | follow backward, light show | nothing: not supported, and the app's layout cannot change |

- The app may start runs, as a host does: from idle (or a motor test), `1`,
  `2` and `5` start a balance at the **6 V** limit the mode button's runs
  use, with the robot held still or resting on its stand. That is an
  exception to the long-press rule, by the owner's choice. Then
  `1` and `2` follow or wander at once if the robot is upright, else once it
  has been upright for 2 s, and again 2 s after being set upright from a
  fall, as a button run does. Already balancing, the run keeps its limit.
  They print `app: start wander` and `app: wandering`, or `app: err imu` or
  `app: err battery` when balancing is refused. Already balancing but fallen,
  `5` only prints `app: start balance`, as the run goes on unchanged: press
  `4`, which then just stops, and `5` again to stand up from the stand.
- The joystick ends a wander or a follow, as a `d` line would; its release
  does not, because the stock firmware's release leaves its modes running and
  the app may send one after any button. So to stop a wander from the app,
  touch the joystick, or press `4`.
- The joystick, and `1`, `2`, `4` and `5` when they act, count as a command
  line: they clear a red or orange LED state and end a wander, a follow or a
  button run's mode, as a `d` line does even when refused. The brightness
  buttons change nothing else.

**A lost phone.** The app sends no heartbeat, so the link watchdog cannot
tell that the phone has gone. What happens if it disconnects:

- Mid-drive: the drive ends by itself within 1 s of the last joystick byte,
  as a `d` does, and the robot keeps balancing.
- Mid-wander or mid-follow: a wander or a follow the app started ends after
  **5 minutes**, printing `app: time limit, driving stopped`, and the robot
  keeps balancing. Nothing else ends it with no phone but a fall, a low
  battery or a long press of the mode button.
- Mid-lie-down: it carries on and ends on its stand, as below.

**Lie-down** (`4`, or the host's `z`): the stock firmware's "tilt forward"
drives back briefly so the body tips onto a front stand. This robot has a
back stand instead, since one in front would block the ultrasonic and the
side IR, so it does the mirror image: it drives forward briefly so the
body tips back onto the back stand, without the stock firmware's blocking
`delay()`. Backward only, with no setting, as flash is tight. Every angle is
measured from the balance trim θ0 (above). The logic is `tb_lie_step` in
`core/app.c`.

1. Settle: balancing under the controller as before, with any drive, wander
   or follow ended, until the wheels turn under 1.5 rad/s (about 5 cm/s) and
   the tilt is within 3 degrees of θ0 for 0.5 s, and then until the body is
   not swinging forward (tilt rate zero or less). A robot moving or leaning
   never tips, it goes on balancing.
2. Tip: both motors at +3 V, forward, until the tilt reaches 6 degrees
   behind θ0, at most 0.5 s. 3 V is the default limit, so the limit never
   cuts it; the stock firmware uses 110/255 of the battery, about 3.3 V.
3. Brake: 0 V with the driver on, its short brake, for 1 s while the body
   falls onto the stand, or until it is 30 degrees behind θ0, whichever is
   first. Then the motors go to standby, the run ends ("stopped by a
   command" in the flight record) and it prints `lay down`. The back stand
   held the body about 35 degrees behind θ0 (-14.8 degrees read against a
   θ0 of about +20), right at the 35 degree cutoff, so the run ends
   short of it and the body falls the last few degrees with the motors off;
   otherwise crossing the cutoff on the way down would be a fall. The
   lengthened one holds it 10 to 13 degrees behind θ0.

Settling first is what keeps it from falling forward. Driving forward from
under the body only ever leans it back, but braking a robot that is already
moving forward leans it forward (the mirror image shows it: tipped
straight from a drive back, the model fell the wrong way in 11 of 12 tries).
Waiting for the backward swing does the same within the balance's own sway:
tipped while the body still swung forward at about 5 degrees/s, the model
carried on 0.1 degree forward first.
In `sim/test_app.c`, from standing still and from 0.1, 0.2 and 0.46 m/s
either way, onto back stands 10 to 24 degrees behind θ0 (the lengthened
one at 10 behind a θ0 of 17, and 13 behind 20) and the old one at 32 to 40
(θ0 of 17 to 25), with the centre of mass 0, 17 and 20 degrees back, at
7.8 and 6.2 V, at a 3 V limit, and on the wander back-ups' dragging floor, every
lie-down tips from within 2.5 degrees of θ0, never leans further forward than
that, is done within 1.0 to 5.1 s still armed, and ends resting on the back
stand. The same under `PLANT_SEED` 3, 7, 11 and 99, with clang on macOS and
gcc on Linux.

**Starting again.** A `5` (or `b`) from there starts a run that tells a
stand from a hold by θ0 ("Balance trim" above). With θ0 saved, as in
that test with the centre of mass 17 or 20 degrees back, a stand 10 to 24
degrees behind it stands up at 6 V and balances; on the robot that is the
lengthened back stand. From 32 degrees behind or more it is beyond the
window, and waits to be picked up and held at its balance angle; the model
does not stand up from 32 or 35 degrees at 6 V anyway (`back_stand_reach` in
`sim/test_trim.c`; "Standing up from the back stand" above). With θ0 at 0,
none saved, a stand within 30 degrees read is captured, and it arms leaning
on it; from 35 degrees behind it waits.

- Balancing but not upright (not yet armed, fallen, or standing up), `4` or
  `z` just stops the motors, which leaves the robot on or by its stand. Not
  balancing, `z` is refused (`err z`) and `4` does nothing.
- While it settles, any command line but `h`, a joystick byte, or a short
  press of the mode button ends the lie-down and it goes on balancing. Once
  it tips it goes on to the stand: the tip and brake last 1.5 s at most.
  Meanwhile `d`, `x` and `f` are refused (`err d`, `err x`, `err f`) and the
  app's joystick, `1`, `2` and `5` are ignored, since the stop at its end
  would cancel them.
  A long press, a fall, a low battery or a time limit stops it at once, as
  any run.
- The LEDs stay green until it stops; the saturation stop does not count
  while it tips, when the balance controller is at its limit.

Still to check on the robot, with the ElegooKit app on a phone and the robot
at `n 1`: every button, including `0` and `3` doing nothing; the joystick's
release; whether the app repeats a held button, and how fast (if it does not,
a held joystick stops after 1 s); lie-down onto the back stand then `5`, from
standing still and from a slow drive (expected to lie back onto
the lengthened stand and then stand up); the lean it lies at on its stand;
and the phone
disconnecting mid-drive, mid-wander and mid-lie-down. Also that the host tool
over Bluetooth is unaffected.

### Encoder count

One wheel revolution is 576 encoder edges, not the 890 used until
2026-11-23. Five hand turns of the right wheel gave 2881 edges, and the
robot pushed 50 cm along a tape with its motors off counted 32.0 cm with the
old figure, a factor of 1.56 against the expected 890 / 576 = 1.545.

So every wheel angle, speed and distance read before then is 1.545 times
low, including the logs in `data/` from 2026-11-16 to 2026-11-23 (their wheel
columns are as recorded) and the gains tuned on them. The firmware now uses
576, with the speed-loop gains (0.9 and 0.4 before, 0.583 and 0.259 now) and
the default speed ramp (3 rad/s^2 before, 4.64 now) restated in true units,
so the robot behaves as it did. The drive command now means what it says.

Not yet checked: the battery reading against a meter. The battery pin, divider
ratio and ADC reference come from Elegoo's published source.

### Simulation against the robot

Each parameter in `sim/plant.h` is marked measured, fitted, chosen or guessed.
All are in true wheel units. They were identified again on 2026-11-26.

- Measured: total mass (833 g), wheel radius (32.5 mm), encoder count, and
  from the voltage sweep the motor constant (0.257 V per rad/s), a free
  wheel's time constant (62 ms), its viscous drag, and the voltage that starts
  a wheel (0.5 V; see the next section).
- Fitted to the robot's logs: centre of mass 28.5 mm above the axle, body
  pitch inertia 0.0071 kg m^2, dry friction 0.125 V per wheel while turning,
  gear play 1.8 degrees at the wheel, and, loosely, a winding resistance of
  7.8 ohm.
- Chosen: the wheel speed over which dry friction builds up (0.05 rad/s, so
  that a wheel sticks), no delay between a command and the motors beyond
  the control period (`sim/rig.h`), and no rolling resistance at the floor
  (`roll_resist`; about 5% of the robot's weight on the floor of 2026-11-27,
  see "Wander").
- Guessed: wheel mass and the wheels' own share of the inertia, track, yaw
  inertia, the gear stiffness once the play is taken up, the speed over which
  friction falls from its starting value, and the sensor noise and gyro bias.

The sweep measures the wheels' inertia times the winding resistance, not the
inertia alone, so the plant keeps the measured time constant and takes the
inertia from it and the resistance. It comes to 0.53 g m^2 per wheel at
7.8 ohm, about ten times the earlier guess, and nearly all of it is the
motor's rotor seen through the gears. With rigid gears the rotor turns
relative to the body; with play it is a coordinate of its own, connected to
the wheel through the gap, and the encoders, on the motor shafts, count the
play too.

`make simulate` builds `build/simulate`, which runs one scenario with chosen
plant parameters, gains, taps and speed commands, and prints what the firmware
would report in the same columns as the logs in `data/`. Its options are
listed at the top of `sim/simulate.c`, and `build/simulate defaults` prints
each one's default:

    build/simulate seconds=40 v_max=6 > sim.csv
    build/simulate seconds=14 speed=4:0.46 accel_max=15.45

What each part of the model does, from `tools/fit.py` searches with and
without it (the cost is over the 18 features of the next section):

| Model | Rocking period | Shake at a tilt rate gain of 3.0 | Cost |
| --- | --- | --- | --- |
| Smooth friction, play, 5 ms delay | 2.9 s | 11.5 sign changes/s, 1.7 V | 2.6 |
| Static friction, no play, 5 ms delay | 1.4 s | none | 2.3 |
| Static friction, play, 5 ms delay | 1.4 s | 15.5 sign changes/s, 1.5 V | 1.3 |
| Static friction, play, no delay | 1.3 s | 14.5 sign changes/s, 1.3 V | 1.1 |
| Robot | 1.3 s | 14.8 sign changes/s, 5.5 V | |

- The rocking comes from the wheels sticking. A wheel needs 0.5 V to start
  and the tilt gain gives 27 V/rad, so the body has to lean about a degree
  before the wheels move. With static friction the model rocks at about
  1.4 s, as the robot does; without it, at about 4 s. The model's rocking
  mixes the two, though, and the period measure picks 4.1 s for about a
  third of nearby parameter sets, the plant's defaults included.
- The shake comes from the gear play. With play the model shakes at a tilt
  rate gain of 3.0 at about the robot's rate and not at 1.5, with no delay
  needed. Without play it does not shake at all. The model's shake stays near
  1.5 V, though, where the robot's ran to the 6 V limit within a second of
  starting. A test, `shakes_at_the_higher_rate_gain_only`, holds the model to
  the rate.
- Loop delay is not needed for either. Before the measured wheel inertia, the
  model shook only with 25 ms of delay. The robot's own delay is about 4 ms
  (the IMU's 98 Hz filter and the loop's work), and the fit is best with
  none beyond the control period.

A prediction the robot confirmed: with the speed command ramping at
15.45 rad/s^2 of wheel, the model chases a 0.46 m/s command, runs out of
motor speed and falls; at 4.64 rad/s^2 it follows. On 2026-11-23 the robot,
at that faster ramp, leaned a steady 12 to 12.6 degrees, reached the 6 V limit
0.74 s after the command and passed the 35 degree cutoff 1.04 s after it. At
4.64 rad/s^2 it stayed up. The ramp therefore defaults to 4.64 rad/s^2 in
both the simulation and the firmware. The firmware's `a` command can still
raise it, for experiments like this one. The identified plant still makes
this prediction.

Slowing for an obstacle seen by the range sensor, with the robot's gains, the
model's wheels undershoot the falling speed target, to 27% of it and below
the 30% stall fraction for 0.17 s, longer than the stall time. Judged then,
that read as a bump at 0.27 m read, before the range stop. On the robot the
wheels fell to 26% of the slowed target for a moment (chair leg,
2026-11-26). The stall is therefore judged only once the target has held for
0.5 s; in the model it had held for at most 0.24 s while the wheels were
under the stall fraction.

### Fitting the unknown parameters

`tools/fit.py motor` reads the voltage sweep. With the wheels in the air a
wheel turning at speed w on a steady voltage V takes V = k w + R (tau_c + b w)
/ k, with tau_c and b its dry and viscous drag. When the driver dropped into
standby after the last forward step, each wheel coasted down freely for a
second, following J w' = -(tau_c + b w). The two together give the motor
constant k, the viscous rate b / J and the time constant J R / k^2, but not
the resistance R:

| | Left | Right |
| --- | --- | --- |
| Sweep slope, V per rad/s | 0.268 | 0.273 |
| Sweep intercept (dry drag), V | 0.221 | 0.180 |
| Started between, V | 0.50 and 0.75 | 0.25 and 0.50 |
| Coast-down: dry decel, rad/s^2 | 11.6 | 13.8 |
| Coast-down: viscous rate, 1/s | 0.61 | 1.20 |
| Motor constant k, V s/rad | 0.257 | 0.258 |
| Time constant J R / k^2, s | 0.074 | 0.050 |

The plant uses the means: 0.257 V s/rad, 62 ms and 0.9 /s.

`tools/fit.py` then reduces the robot's logs and the simulation to the same
features with the same code, and searches the remaining unknowns for the best
match. The features:

- the size and period of the steady rocking (60 s run);
- the shape of the two tap recoveries. A tap's strength is not known, so the
  simulated kick is adjusted until the peak tilt matches, and the rest of the
  recovery is compared;
- the response to the 0.46 m/s step (`data/drive-run2-0.3mps-2026-11-23.csv`):
  how far it leans each way, its peak wheel speed and drive;
- the shake at a tilt rate gain of 3.0 (both runs at that gain): the drive's
  swing and its sign changes per second over the strongest 2 s.

The cost is the sum of squared relative errors. The logs' wheel speeds are
scaled to true units as they are read.

    make simulate
    tools/fit.py features                      # the robot's features
    tools/fit.py compare l_com=0.03            # simulation beside the robot
    tools/fit.py fit --starts 2 --set delay_steps=1

`--set NAME=VALUE` holds any simulation option, taking it out of the search.
The search on 2026-11-26 had static friction at the measured 0.5 V and no
extra delay. It found the centre of mass at 28.5 mm, the inertia at
0.0071 kg m^2, dry friction 0.125 V, resistance 7.8 ohm and play 0.031 rad,
at a cost of 1.1. Its features against the robot:

| Feature | Robot | Model |
| --- | --- | --- |
| Rocking tilt swing | 0.78 deg | 1.21 |
| Rocking wheel speed swing | 1.70 rad/s | 2.02 |
| Rocking drive swing | 0.86 V | 0.78 |
| Rocking period | 1.32 s | 1.34 |
| Tap 1: peak to upright | 0.54 s | 0.52 |
| Tap 1: overshoot | 2.16 deg | 2.66 |
| Tap 1: peak wheel speed | 10.74 rad/s | 11.19 |
| Tap 1: peak drive | 4.21 V | 3.80 |
| Tap 2: peak to upright | 0.68 s | 0.56 |
| Tap 2: overshoot | 1.70 deg | 1.61 |
| Tap 2: peak wheel speed | 8.95 rad/s | 8.34 |
| Tap 2: peak drive | 3.71 V | 3.00 |
| Step: lean forward | 4.46 deg | 4.18 |
| Step: lean back | 7.79 deg | 7.04 |
| Step: peak wheel speed | 17.15 rad/s | 16.76 |
| Step: peak drive | 5.86 V | 4.94 |
| Shake: drive swing | 5.54 V | 1.28 |
| Shake: sign changes | 14.75 /s | 14.50 |

What this does and does not establish:

- The centre of mass and the inertia are pinned: moving either by 30 % alone
  raises the cost three to six times. The old fit's 62 mm came with a
  rotor inertia ten times too small.
- The resistance is pinned only loosely: searches that fit nearly as well
  put it between 5.3 and 9.2 ohm. A meter across a motor's terminals would
  settle it, and with it the inertia.
- The cost is rough at small scales: the shake and the period depend on
  stick-slip and the play, so rounding the fitted values to the plant's
  defaults moves `tools/fit.py compare` to a cost of 6, mostly through the
  period reading 4.2 s.
- The model rocks about 50 % more than the robot, and its shake is a quarter
  of the robot's size.
- The fit rests on one 60 s run, two taps, one speed step and two shake runs.

### Choosing the gains

`tools/gains.py` runs a gain set (tilt, tilt rate, speed and speed integral;
the yaw loop is left alone) through four scenarios: standing hands-off, a
tap, the 0.46 m/s step, and 0.3 m/s held for 8 s. It does so on six plants:
the identified one and ones with the least certain parameters moved
(resistance x0.7 and x1.4, play x2, 5 ms more delay, centre of mass x1.3).
Each plant's score weighs the rocking, the tap's peak tilt, settling time
and drive, the step's drive and speed overshoot against what the robot's
gains do on the same plant. A gain set's score is its worst plant's. It
fails if on any plant it falls, does not hold 0.3 m/s within 0.02 m/s, or
changes the drive's sign more than one more time a second than the robot's
gains do. That last is how the model shows the shake.

    tools/gains.py score                         # the robot's gains
    tools/gains.py score kp_tilt=42 kd_tilt=1.0  # with some changed
    tools/gains.py design --starts 3

On the identified plant the trade-off is between rocking and shaking. The
rocking falls as the tilt gain rises, since the lean that starts the wheels
is the starting voltage over that gain, but every set that rocks less also
shakes more. The search, held to the robot's shake, found nothing better than
the robot's gains (a score of 6.48 against 6.50). Without that limit it
moved the tilt gain to the top of its range. Raising only the speed gains
makes the model fall. So the defaults stay as they are.

One set is worth trying on the robot, because it tests the model's
trade-off: tilt 42 V/rad, tilt rate 1.0 V/(rad/s), speed 0.74 V/(rad/s),
speed integral 0.40 V/rad (`p 0 42000`, `p 1 1000`, `p 2 740`, `p 3 400`).
On the identified plant it rocks 0.92 degrees against 1.23, a tap of the same
strength tips it 9.2 degrees against 10.9 and settles in 0.62 s against
0.86, the step takes 4.7 V against 5.0 and overshoots by half as much. It
changes the drive's sign 3.3 times a second against 2.5, and more than the
limit allows on four of the six plants, so the model expects it closer to
shaking than the robot's gains. If the robot rocks less and does not shake,
the model's shake is pessimistic. Less rocking without that cost would need
friction compensation, not different gains.

## Stock firmware backup

ELEGOO's firmware is not in this repository. Back up your own board before the
first `make flash`:

```bash
scripts/stock.sh backup [port]    # reads the flash twice into firmware/stock/
scripts/stock.sh restore [port]   # writes app.bin back; lift the robot first
```

`firmware/stock/SHA256SUMS` holds the hashes of the image read from the bench
robot on 2026-11-16 with avrdude 8.0 through the bootloader. The flash was read
twice and the two reads were byte-identical; `app.bin` was then verified
against the board with an avrdude verify-only pass. A backup that does not
match them comes from a board running other firmware: `backup` then saves it
to `firmware/stock/unverified-<time>/`, leaves any existing backup alone, and
exits with status 2.

| File | Contents |
| --- | --- |
| `firmware/stock/app.bin` | Application, `0x0000`-`0x51FF` (20,992 bytes). This is what restore writes. |
| `firmware/stock/optiboot.bin` | Bootloader, `0x7E00`-`0x7FFF` (512 bytes). Reference only. |
| `firmware/stock/flash-full.bin`, `.hex` | Complete 32 KB flash image as read. |
| `firmware/stock/SHA256SUMS` | Checksums for the above. The only file here that is committed. |

### Not captured

Optiboot cannot read these, so they are not in the backup:

- **EEPROM.** Optiboot answers EEPROM reads with flash contents, so the dump
  was discarded. If the stock firmware keeps calibration there, it is not
  saved. Writing new firmware through the bootloader leaves EEPROM intact.
- **Fuses and lock bits.** The bootloader returns `0x00` for all of them.
  Read over ISP on 2026-11-29, before they were changed, the bench robot's
  original fuses were low `0xFF`, high `0xDA`, extended `0xFD`, lock `0xFF`.
  See [Boot section and fuses](#boot-section-and-fuses).

Capturing either needs an ISP programmer on the 6-pin header. An ISP
programmer is also the only way to restore `optiboot.bin`.

## License

MIT. See [LICENSE](LICENSE). This covers the code and data in this repository. ELEGOO's material that `scripts/fetch-elegoo.sh` downloads, and the stock firmware that `scripts/stock.sh` reads, stay under their owners' terms.

