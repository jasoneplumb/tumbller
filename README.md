# tumbller

[![CI](https://github.com/jasoneplumb/tumbller/actions/workflows/ci.yml/badge.svg?branch=mainline)](https://github.com/jasoneplumb/tumbller/actions/workflows/ci.yml)
[![license](https://img.shields.io/badge/license-MIT-blue)](LICENSE)
![target](https://img.shields.io/badge/target-ATmega328P-lightgrey)

Control software for an Elegoo Tumbller self-balancing robot (PCB v06), plus
scripts to back up and restore the firmware the board shipped with. The
firmware is bare-metal C for the ATmega328P, with no Arduino core. Its control
core is plain C11 with no hardware dependencies, so the same code also runs on
the host against a model of the robot fitted to logs recorded from it.

## Features

- **Balance** at 200 Hz: a cascaded PID on a complementary filter. The motors
  are cut past 35 degrees of tilt, refused below 6 V, and stopped when a motor
  stays at the voltage limit for 0.5 s; a watchdog resets the processor if the
  loop stalls.
- **Balance trim**: θ0, the tilt read at which the robot balances, is captured
  when a run starts, refined while it balances, and set by hand with `t`.
- **Standing up and lying down**: from a stand it rests on, the robot stands
  up by itself at a 6 V limit; the lie-down (`z`) tips it back onto its back
  stand.
- **Wander** (`x`): drives forward at 0.23 m/s until the ultrasonic sensor,
  a side IR sensor or a bump stops it, backs up about 9 in, turns a random 95
  to 175 degrees and repeats.
- **Follow** (`f`): keeps the ultrasonic reading at 20 cm from an object
  ahead, driving toward it or backing away.
- **Mode button**: starts, steps and stops balance, wander and follow with no
  host.
- **Status LEDs**: the four WS2812B LEDs show the selected mode, the running
  one, and why a run stopped.
- **Host tool and Bluetooth**: `tools/tumbller.py` for telemetry, timed
  command runs and the flight record, over USB or Bluetooth LE, with
  checksummed lines and a link watchdog.
- **Phone app**: the ElegooKit app's buttons drive the robot over the same
  Bluetooth module.
- **Simulation**: a plant model, closed-loop tests of the core against it and
  against logs from the robot, and tools that fit the model and choose gains.

## Hardware

An Elegoo Tumbller with the PCB v06: an ATmega328P Nano (Optiboot, CH340 USB
serial), an MPU-6050 IMU, a TB6612 motor driver with encoder motors, an
ultrasonic range sensor at the front, side IR obstacle sensors at the front
corners, four WS2812B LEDs, the mode button and a DX-BT16 Bluetooth LE module.
What was detected on the board, its fuses, the encoder count and the stock
firmware backup are in [docs/hardware.md](docs/hardware.md); the full pin map
is in [firmware/elegoo-v1.1/README.md](firmware/elegoo-v1.1/README.md).

## Quick start

Requirements:

- `make`, a host C compiler, and `avr-gcc` with avr-libc, for example the
  copies the Arduino IDE installs with its AVR core. On a Mac the build finds
  those, and `avrdude`, in the core's install directory when they are not on
  `PATH`.
- Python 3 for the host tool, which needs only the standard library.
- For Bluetooth only, [bleak](https://bleak.readthedocs.io/) 3.1 or later
  (Python 3.10+), installed in a venv, say: `pip install 'bleak>=3.1'`.

> [!WARNING]
> **The firmware needs a board whose high fuse is `0xDE`.** It is over 30,720
> bytes, and some Nano clones ship with high fuse `0xDA`, a 2 KB boot section,
> as this robot did. Firmware longer than 30,720 bytes on such a board makes a
> reset start in the middle of the application: the robot goes dark and the
> bootloader stops answering. Optiboot cannot read the fuses, so read and set
> them over ISP first:
> [Boot section and fuses](docs/hardware.md#boot-section-and-fuses).

```bash
make test                          # simulation tests and the host tool's tests
make fw BOOT_512=1                 # build/fw/tumbller.hex, up to 32,256 bytes
scripts/stock.sh backup [port]     # back up the stock firmware before the first flash
make flash BOOT_512=1 PORT=/dev/cu.usbserial-XXXX   # lift the robot first
```

`make flash` replaces the application on the board, and the balancing
controller can start as soon as the write finishes: lift the robot first.
`scripts/stock.sh restore [port]` writes the stock firmware back. `make gate`
is the check a change must pass; every `make` target is in
[docs/development.md](docs/development.md).

## Using the robot

Power-up is always stopped. The mode button's modes are **balance, wander
and follow**, in that order round; the selected one is kept across power-off.

| Press | Stopped | Running |
| --- | --- | --- |
| short | select the next mode | switch to the mode after the one running, without stopping |
| long (2 s) | start the selected mode | stop at once |

- A long press that starts a run blinks all four LEDs white three times over
  1 s, then starts. A start refused for the battery or the IMU blinks them red
  twice and starts nothing.
- To start, hold the robot still at its balance angle, or leave it resting on
  its stand: with θ0 saved it stands up from there by itself. For wander or
  follow it drives once it has been upright for 2 s.
- A run the button starts uses a 6 V limit. Picking the robot up stops a run
  by itself (the saturation stop).

| LEDs | State |
| --- | --- |
| front the selected mode's colour, rear white | stopped |
| green, blue, violet | balancing, wandering, following |
| cyan | balancing but not yet upright, standing up included |
| magenta | open-loop motor test |
| yellow | link lost, until a line arrives |
| red | fell while balancing, until set upright or a command |
| orange | stopped by a low battery or a saturated drive, until a command |
| rear pair red | the battery read below 6.5 V for 2 s |

From a host, over the USB cable (opening the port resets the board):

```bash
tools/tumbller.py monitor                       # print what the firmware sends
tools/tumbller.py run --seconds 20 --log run.csv "2.5:v 6000" "3:b 15"
tools/tumbller.py recorder --log record.csv     # the latest run's flight record
```

Add `--ble` to run the same commands over Bluetooth; set the firmware's link
rate to 9600 first (`n 1`, from the next power-up). The commands and the report line are documented at the top
of `fw/main.c`. Everything the robot does, and what has been checked on it, is
in [docs/behaviour.md](docs/behaviour.md); the host tool is in
[docs/host-tool.md](docs/host-tool.md).

## Documentation

| File | Contents |
| --- | --- |
| [docs/hardware.md](docs/hardware.md) | The board as detected, the boot section and fuses (with the ISP how-to), the encoder count, and the stock firmware backup. |
| [docs/behaviour.md](docs/behaviour.md) | Balance and its safety stops, wander, follow, the range and IR sensors, the status LEDs, the mode button, standing up, the balance trim and the lie-down. |
| [docs/host-tool.md](docs/host-tool.md) | `tools/tumbller.py` over USB and Bluetooth, checksums, the link watchdog and the link rate. |
| [docs/phone-app.md](docs/phone-app.md) | The ElegooKit app's buttons, and what happens when the phone is lost. |
| [docs/simulation.md](docs/simulation.md) | The plant model against the robot, fitting its unknown parameters, and choosing the gains. |
| [docs/development.md](docs/development.md) | Every `make` target, the gate and seeds, the flash budget, CI and review, and the full layout. |
| [docs/perimeter/](docs/perimeter/README.md) | A design draft, of which only the map importer is built: one supervised lap of a room's walls, with an iPhone on the robot for pose and depth and the Mac steering over Bluetooth. |
| [data/README.md](data/README.md) | The logs recorded from the robot: columns, units and what each run was. |
| [firmware/elegoo-v1.1/README.md](firmware/elegoo-v1.1/README.md) | The board's pin map and ELEGOO's published reference material. |
| [CLAUDE.md](CLAUDE.md) | The quality gate and the telemetry analysis tools, for agents working here. |
| [SECURITY.md](SECURITY.md) | Reporting a vulnerability, and the physical-safety notes. |

## Project layout

| Path | Contents |
| --- | --- |
| `core/` | Control core: the control loop, controller and estimator, behaviours, flight record, LEDs, button and app. Plain C11 with no hardware dependencies. |
| `sim/` | Host-only plant model, and tests of the core. |
| `fw/` | Bare-metal firmware for the ATmega328P. No Arduino core. |
| `tools/` | Host tool, log slicing, model fitting, gain search and the perimeter map importer. |
| `scripts/` | Stock firmware backup and restore, fetching ELEGOO's reference material, and `make size-diff`. |
| `data/` | Logs recorded from the robot. |
| `firmware/` | Checksums of the stock firmware, and the board's pin map. |
| `docs/` | The documentation above. |

## License

MIT. See [LICENSE](LICENSE). This covers the code and data in this repository. ELEGOO's material that `scripts/fetch-elegoo.sh` downloads, and the stock firmware that `scripts/stock.sh` reads, stay under their owners' terms.

This project is not affiliated with, endorsed by or sponsored by ELEGOO. ELEGOO, Tumbller and ElegooKit are trademarks of their respective owners and are used here only to identify the hardware and app this software works with.
