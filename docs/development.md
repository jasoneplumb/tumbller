# Development

How to build, test and check a change. The [README](../README.md) has the
quick start; [CLAUDE.md](../CLAUDE.md) has the rules for agents working here.

## Build and test

Needs `make`, a host C compiler, and `avr-gcc` with avr-libc. On the bench Mac
the AVR tools and `avrdude` are found in the Arduino AVR core's install
directory when they are not on `PATH`.

### Make targets

| Command | Result |
| --- | --- |
| `make test` | Runs the simulation tests and the host tool's tests. |
| `make trace` | Same, and writes `build/trace.csv` for plotting. |
| `make simulate` | Builds `build/simulate`, the scenario runner. |
| `make avr-check` | Compiles the control core for the AVR and prints its size. |
| `make fw` | Builds `build/fw/tumbller.hex` and checks it fits below the boot section: 30,720 bytes, or 32,256 with `BOOT_512=1`. See [Boot section and fuses](hardware.md#boot-section-and-fuses). |
| `make flash` | Checks the image the same way and writes it through the bootloader. `PORT=` selects the serial port. Today's firmware needs `make flash BOOT_512=1` and a board with high fuse `0xDE`. |
| `make seeds` | Runs the simulation tests under each noise seed in `SEEDS` (default `3 7 11 99`), each in `build/seed-N`, printing `seed N: OK` or `FAIL`. |
| `make gate` | Runs `test`, `avr-check`, `fw` and `seeds`, logging each to `build/gate/`, and prints one summary line with the firmware size. Its steps run with `BOOT_512=1`, for the board [Boot section and fuses](hardware.md#boot-section-and-fuses) requires (high fuse `0xDE`). |
| `make size-diff` | Builds the firmware from `BASE` (default `origin/mainline`) in a temporary directory and prints the flash delta, the symbols whose size changed, and the bytes left below the limit `make fw` uses (give `BOOT_512=1` for the 32,256-byte one). |
| `make avr-tools` | Prints the `avr-gcc`, `avr-size`, `avr-objcopy`, `avr-nm` and `avrdude` paths the build uses. |

Each kind of output in `build/` has a stamp of the compiler and flags it was
built with: `build/.host-flags` for the simulation programs and
`build/.avr-flags` for the AVR objects and image. When the compiler or
its flags change (`CC`, `CFLAGS`, `PLANT_SEED`, `AVR_GCC`, `AVR_CFLAGS`,
`FW_CFLAGS`), `make` deletes the outputs built with the old ones and builds
them again, so `make fw` and `make flash` never use an image from other flags.
`BOOT_512` changes only the size limit, which is checked on every run, so it
rebuilds nothing.

`make flash` replaces the application on the board. Lift the robot first.

### The gate and seeds

`make gate` is the check a change must pass: it exits 0 only if every step
passed. `PLANT_SEED=N` runs any target with another noise seed, for example
`make test PLANT_SEED=7 BUILD=build/seed-7`. Give each seed its own `BUILD`,
so that switching seeds does not rebuild everything.

Each step's output is in `build/gate/STEP.log`; on a failure, read that log.
To try other noise seeds, use `make seeds SEEDS="..."`.

### Flash budget

The bench Mac's avr-gcc is 7.3; CI installs Ubuntu's `gcc-avr`, 14.2, which
builds a larger image. The AVR build uses `-mcall-prologues`, which moves each
function's register saves and restores into shared libgcc routines. Measured
on an earlier tree (`make fw BOOT_512=1`):

| Compiler | Without the flag | With `-mcall-prologues` |
| --- | --- | --- |
| avr-gcc 7.3 (bench Mac) | 31,954 bytes | 31,338 bytes |
| avr-gcc 14.2 (CI) | 32,250 bytes | 31,432 bytes |
| avr-gcc 14.3 (`ubuntu:26.04` image) | 32,250 bytes | 31,432 bytes |

The build also uses `-mrelax`: the linker turns each call or jump whose
target is in reach into its 2-byte relative form, which does the same. Under
avr-gcc 7.3 it took the tree before the stiction dither from 31,868 to about
31,450 bytes, and with the dither the image is 31,834 bytes (32,344 without
the flag, over the limit).

Without the flag, gcc 14 left 6 of the 32,256 bytes free. The flag costs
about 12 cycles (under 1 us at 16 MHz) for each call to one of the 16
functions that use the shared routines. Its effect on the loop time has not
yet been measured on the robot. Before the flag, the slowest loop in any log in `data/`
(`loop_us`) was 2,600 us of the 5,000 us period, while wandering with the motors
driven (`data/wander-checksum-ble-2026-11-28.csv`).
To measure CI's compiler locally, run `make fw BOOT_512=1` in `ubuntu:26.04`
after `apt-get install gcc-avr avr-libc binutils-avr make`.

## CI and review

`.github/workflows/ci.yml` runs on every push to `mainline` and on every pull
request. It installs Ubuntu's `gcc-avr`, `avr-libc` and `binutils-avr`, then
runs the steps of `make gate` one at a time, each with its own log:
`make test`, `make avr-check`, `make fw BOOT_512=1` and `make seeds`. Nothing
in it touches a board, so a green run says nothing about the real robot.

`.github/workflows/claude-review.yml` runs when a pull request is given the
`review-requested` label. Claude Code reviews the diff, leaving out
`firmware/stock/` and `data/`, and posts inline comments and a summary whose
first line is `🔍 Review verdict: N findings`. It reviews by reading: it
cannot run `make`, a compiler or Python. The job fails if the review posted
no comments.

## Layout

| Path | Contents |
| --- | --- |
| `core/` | Control core: estimator and controller plugin interfaces, the control loop, a cascaded PID, a complementary filter, the wander and follow behaviours, the flight record's encoding, the link watchdog, the status LEDs' colours, the mode button's debounce and press map, the phone app's commands and the lie-down, and the robot's measured dimensions shared with `sim/`. Plain C11 with no hardware dependencies. |
| `sim/` | Host-only plant model, and tests of the core: closed-loop against the model, and against logs from `data/`. |
| `fw/` | Bare-metal firmware for the ATmega328P. No Arduino core. |
| `tools/` | Host tool for telemetry, timed command runs and measurements; fitting the plant to the logs and choosing gains on it; importing a room scan for [perimeter navigation](perimeter/map-and-route.md#the-importer) (`mapimport.py`, `perimeter/`). |
| `data/` | Logs recorded from the robot. |
| `firmware/stock/` | Checksums of the firmware the board shipped with. `scripts/stock.sh backup` reads your board's copy into it; the image itself is not committed. |
| `firmware/elegoo-v1.1/` | The board's full pin map and which pins our firmware uses, with the provenance and checksums of ELEGOO's published reference material (stock source, pin table, schematic, chip datasheets, lessons, 3D models). `scripts/fetch-elegoo.sh` downloads that material; it is not committed. See [its README](../firmware/elegoo-v1.1/README.md). |
