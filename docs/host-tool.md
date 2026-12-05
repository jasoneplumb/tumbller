# Host tool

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
| `tools/fit.py motor [--log FILE.csv --edges 576]` | Measures the motor constants from a voltage sweep, by default `data/sweep-2026-11-16.csv`. `--edges` names the encoder count the log was recorded with, 890 before 2026-11-23 and 576 since ([Encoder count](hardware.md#encoder-count)); it is required with `--log`. |
| `tools/gains.py design` | Searches for balance gains on the identified plant. Needs `make simulate`. |

Opening the port resets the board. The tool sends a stop command when it
exits and refuses a balance command with no time limit. `--port` or
`TUMBLLER_PORT` selects the serial port, and `--baud` or `TUMBLLER_BAUD` its rate.
If no boot line (`tumbller imu=... link=...`) arrives at that rate, the
firmware's link rate is probably the other one (`n`): the tool opens the port
again at the other rate, which resets the board again, and says which one
answered. If neither does, it goes on at `--baud`.

## Over Bluetooth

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
  host tool (see [Phone app](phone-app.md)).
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
