# Hardware

## Hardware as detected

| Item | Value |
| --- | --- |
| MCU | ATmega328P (signature `1E 95 0F`), 32 KB flash |
| USB serial | CH340 (`1a86:7523`), `/dev/cu.usbserial-1420` on the bench Mac |
| Bootloader | Optiboot 4.4, 115200 baud, STK500v1, at `0x7E00`-`0x7FFF` |
| Fuses | Low `0xFF`, high `0xDE`, extended `0xFC`, lock `0xFF`, written over ISP on 2026-11-29. High `0xDE` gives a 512-byte boot section, so a reset starts Optiboot at `0x7E00`. Extended `0xFC` sets brown-out at 4.3 V: below it the chip is held in reset, not run at 16 MHz under its rated voltage. The board shipped with `0xFF`/`0xDA`/`0xFD` (2 KB boot section, brown-out at 2.7 V). See [Boot section and fuses](#boot-section-and-fuses). |
| Bluetooth LE | DX-SMART DX-BT16 (BLE 4.2), advertises as "ELEGOO BT16"; serial service FFE0: on the robot FFE1 only notifies and FFE2 only takes writes, without response and up to 20 bytes (the datasheet says FFE1 also takes writes; it does not). Shares D0/D1 with the CH340, with no switch: its TXD pulls D0 low through an S8050, D1 drives its RXD directly. 9600 baud from the factory. Its STATUS pin lights the blue LED only, so the firmware cannot see a connection. Per the schematic `BalanceCarRobot-SCH-V06.pdf` and the module's datasheet. |

## Boot section and fuses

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

### Reading and setting the fuses over ISP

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

## Encoder count

One wheel revolution is 576 encoder edges, not the 890 used until
2026-11-23. Five hand turns of the right wheel gave 2881 edges, and the
robot pushed 50 cm along a tape with its motors off counted 32.0 cm with the
old figure, a factor of 1.56 against the expected 890 / 576 = 1.545.

So every wheel angle, speed and distance read before then is 1.545 times
low, including the logs in `data/` from 2026-11-16 to 2026-11-23 (their wheel
columns are as recorded) and the gains tuned on them. The firmware now uses
576, with the speed-loop gains (0.9 and 0.4 before, 0.583 and 0.259 after) and
the default speed ramp (3 rad/s^2 before, 4.64 now) restated in true units,
so the robot behaves as it did. The drive command now means what it says.
The balance gains changed again later, for the robot with a phone on top
(#21; [simulation.md](simulation.md#choosing-the-gains)).

Not yet checked: the battery reading against a meter. The battery pin, divider
ratio and ADC reference come from Elegoo's published source.

### Spurious edges at motor switching

Switching a motor on or off rings the encoder lines. On 2026-12-07, with the
robot on its back and both wheels gripped still, `m 1000 1000 1000` then
`m 2000 2000 500` counted 0.24 rad on the left and 0.70 rad on the right
(each the count at the end of the log, since the board booted),
up to 31 edges at a single switch and almost none in steady drive
(`data/stalled-wheels-usb-2026-12-07.csv`, #25). Balancing, the drive
changes sign several times a second, so the count ran ahead of the ground:
the logged travel read up to 19 cm long against a tape, and the robot,
driving back to correct travel it had not made, came to rest up to 9 cm
short of a commanded point. The firmware now counts an edge only if the
line has changed level since the last counted edge and at least 250 us has
passed (`core/edge.h`): a burst shorter than that counts at most once. That
was 150 us at first, which left 0.22 and 0.33 rad in the same test; at
250 us, 0.00 and 0.14 rad (`data/stalled-wheels-edge250-usb-2026-12-08.csv`):
the bursts mostly last between the two. The right wheel's line (D4, a
pin-change interrupt) still has some longer than that. An RC filter on each
line (about 1 kOhm and 10 nF) would stop the ringing at the source; none is
fitted.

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
