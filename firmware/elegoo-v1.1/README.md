# ELEGOO Tumbller V1.1 reference material

Vendor documentation and code for the robot, for reference. Nothing here is
built or flashed. The material is ELEGOO's and its suppliers', so it is not
committed. Run `scripts/fetch-elegoo.sh` to download it here and check every
file against `SHA256SUMS`. `firmware/stock/` holds the checksums of the
firmware the board shipped with.

## Provenance

| Item | Source |
| --- | --- |
| Everything except `Schematic/` | `ELEGOO TumbllerV1.1 Self-Balancing Car Tutorial 2024.03.01.zip` (145,241,115 bytes, SHA-256 `be6f9737178787b39c06177efcdd534df74f7920001b584e967213db5e003dc0`), from https://download.elegoo.com/02%20Robot%20Car%20Kits/06%20TumbllerV1.1/ELEGOO%20TumbllerV1.1%20Self-Balancing%20Car%20Tutorial%202024.03.01.zip, downloaded 2026-11-26/27 |
| `Schematic/BalanceCarRobot-SCH-V06.pdf` | `Schematic_diagram.zip` in https://github.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial (last pushed 2021-03-09) |

Left out of the zip, to keep the repo small:
- `User Manual(EN)20220812.pdf.pdf` (125.7 MB, a single 1200 x 7101 pt page)
- `Manuel utilisateur(FR)20200825.pdf` (15.3 MB)
- `usbbridgesetup_ca_WIN7.zip` (0.9 MB, a Windows CH340 driver)
- the `.git` folders inside the bundled libraries

Get the manuals from the zip above if you need them. `SHA256SUMS` lists every
file the fetch script keeps.

## The board, as these documents give it

Main board PCB V06: an Arduino Nano (ATmega328P, 16 MHz) on an expansion board.

| Pin | Connected to | Our firmware |
| --- | --- | --- |
| D0/D1 | UART: CH340 USB serial and the DX-BT16 Bluetooth LE module, with no switch | used |
| D2, D4 | Left (M2A) and right (M1A) encoder phase A | used |
| D3 | 4 x WS2812B RGB LEDs (0-1 rear, 2-3 front) | used for status colours |
| D5, D7 / D6, D12 | TB6612 left PWMA, AIN1 / right PWMB, BIN1 (AIN2/BIN2 are inverted copies) | used |
| D8 | TB6612 STBY | used |
| D9 | 2 x IR204C-A IR LEDs, active-low, for 38 kHz bursts | used: Timer1 makes the carrier on OC1A, so the 200 Hz tick is on Timer2 |
| D10 | MODE button S2, active-low, 10 kΩ pull-up | used |
| D11, A3 | HC-SR04 ultrasonic trigger, echo | used |
| D13 | 3-pin header only | free |
| A0, A1 | Left, right IRM-56384 38 kHz IR receivers | used |
| A2 | Battery through 10 kΩ / 1.5 kΩ (x 7.67), 1.1 V reference | used |
| A4, A5 | MPU-6050 (GY-521) I2C; its INT pin is not connected | used |
| A6, A7 | not connected | free |

Not wired to the MCU: the encoder B phases (M2B/M1B stop at the motor
connectors) and the Bluetooth module's STATUS_IND (drives the blue LED only).

Corrections to the vendor's own documents:
- The pin table (`.xlsx`) labels D7 "right direction" and D12 "left". The
  schematic and the code pair D7 with the left motor and D12 with the right.
- Lesson 7 says the battery divider is 1/11 and in places says A4; it is
  10 kΩ / 1.5 kΩ on A2.
- The DX-BT16 datasheet's 1-based AT+BAUD table does not match this unit,
  which reports `+BAUD=0` at 9600.
- The GA37-520 motor datasheet (1:30, 26 pulses) does not fit the 576 encoder
  edges per wheel revolution measured on the robot ([docs/hardware.md, "Encoder count"](../../docs/hardware.md#encoder-count)).

Lights on the robot: the battery box has its own LED, green while charging,
off when full, flashing red when low (manual, "Assembly the battery box" and
"issues" item 2). The stock firmware uses the RGB LEDs for its mode colours.
Our firmware shows its own status colours on them.
