# Recorded data

Logs recorded from the robot over the USB serial link. Each row is one report
line from the firmware with the host time it arrived. Units are in the column
names: `cdeg` is 0.01 degree, `crad_s` is 0.01 rad/s, `mv` is millivolts,
`mrad` is milliradians, `us` is microseconds. Mode 0 is idle, 1 the open-loop
motor test, 2 balance.

**Encoder count.** Every log here was recorded with the firmware taking one
wheel revolution as 890 encoder edges; it is 576 ([docs/hardware.md, "Encoder count"](../docs/hardware.md#encoder-count)).
Their wheel columns (`wheel_crad_s`, `target_crad_s`, `left_mrad`,
`right_mrad`) are as recorded, so multiply them by 890 / 576 = 1.545 for true
units, and the speeds and distances given to the drive commands were 1.545
times what the commands asked for. `tools/fit.py` and `sim/test_wander.c`
scale them as they read them.

All of these were recorded on 2026-11-16 at 50 reports per second.

| File | What it is |
| --- | --- |
| `sweep-2026-11-16.csv` | Motor voltage sweep, wheels in the air: 0.25 V steps to 5 V, one second each, forward then backward. |
| `balance-run1-kd3.0-2026-11-16.csv` | First free-standing balance, 15 s, tilt rate gain 3.0. Shakes from about 9 s. |
| `balance-run2-kd3.0-2026-11-16.csv` | Same gains with the newer wheel direction rule. Shakes from about 8 s. |
| `balance-run3-kd1.5-2026-11-16.csv` | Tilt rate gain 1.5, 15 s. No shake. |
| `balance-run4-kd1.5-60s-2026-11-16.csv` | Tilt rate gain 1.5, 60 s hands off. |
| `balance-run5-kd1.5-taps-2026-11-16.csv` | Tilt rate gain 1.5, 30 s, with a tap by hand at about 19 s and another at about 28 s of host time. |

Recorded on 2026-11-17, with the `target_crad_s` (speed target after the ramp
limit) and `yaw_crad_s` columns added:

| File | What it is |
| --- | --- |
| `drive-run1-0.1mps-2026-11-17.csv` | First drive: balance from 3 s, 0.1 m/s forward for 3 s from 8 s, 0.1 m/s backward for 3 s from 13 s. 6 V limit, ramp limit 3 rad/s^2. |

The balance runs used a 6 V motor limit and these other gains: tilt 27 V/rad,
speed 0.9 V/(rad/s), speed integral 0.4 V/rad. They predate the per-wheel
angle columns, so they have no `left_mrad` or `right_mrad`. The first run was
made with firmware that took wheel direction from the sign of the latest
command.

Recorded on 2026-11-23, same columns and limits:

| File | What it is |
| --- | --- |
| `turn-run1-2026-11-23.csv` | Balance from 3 s, 1 rad/s left turn for 2 s from 8 s, 1 rad/s right turn for 2 s from 12 s. Turned left first. |
| `drive-run2-0.3mps-2026-11-23.csv` | Balance from 3 s, 0.3 m/s forward for 2 s from 8 s, 0.3 m/s backward for 2 s from 13 s. Held at about -11 degrees when balance started. |
| `drive-run3-ramp10-2026-11-23.csv` | Ramp limit 10 rad/s^2, balance from 3 s, 0.3 m/s forward from 8 s. Saturates at 6 V and falls past the 35 degree cutoff at about 9.04 s. |
| `bump-run1-2026-11-23.csv` | Balance from 3 s, 0.15 m/s forward from 6 s into a wall about 40 cm ahead: contact at about 9.05 s, then stalled and leaning on the wall up to 14.6 degrees. |
| `bump-left-2026-11-23.csv` | As above, into a wall at about 45 degrees that the left front meets first, at about 7.86 s: yaw rate +3.00 rad/s. |
| `bump-right-2026-11-23.csv` | The mirror image, right front first at about 8.06 s: yaw rate -3.38 rad/s. |
| `fall-cancel-2026-11-23.csv` | Firmware with the drive and turn commands. Balance from 3 s, 0.5 rad/s left turn for 5 s from 5 s; tipped past the cutoff by hand at 6.5 s and set upright, rearming at 7.9 s. It did not resume the turn. |

Wander runs (`x`, `core/wander.c`), with the `wander` column (the wander phase:
0 off, 1 forward, 2 back up, 3 settle, 4 turn, 5 settle; 6 is
following (`f`) and 7 following with nothing in sight, which no log here has
yet). Balance from 3 s at
6 V, wander from 5 s:

| File | What it is |
| --- | --- |
| `wander-run1-2026-11-23.csv` | 45 s, 4 bumps. Back-up 5 in, not held after it: the robot crept back toward the obstacle each cycle. |
| `wander-run2-2026-11-23.csv` | 45 s, 4 bumps. Back-up end point held through the settle and the turn. |
| `wander-run3-2026-11-23.csv` | 45 s, 4 bumps. Back-up 6 in; turns away from a side bump. The first bump, on the left, was set up. |
| `wander-run4-2026-11-23.csv` | 120 s, 9 bumps, as run 3. |
| `lift-stop-2026-11-23.csv` | Balance from 3 s, picked up at about 15 s: the drive saturated at 15.55 s and the run stopped at 16.04 s. |

Flight records read back with `tools/tumbller.py recorder`: the last 8 s of a
run at 10 Hz, `t_s` counting back from the last sample, in the report line's
units. Tilt saturates at 63.5 degrees and wheel speed at 12.7 rad/s.

| File | What it is |
| --- | --- |
| `untethered-run1-record-2026-11-23.csv` | Untethered start, no cable. Ended "fell": it was picked up at -6.5 s and the wheels spun at full drive until it was tipped. |
| `lift-stop-record-2026-11-23.csv` | The record of `lift-stop-2026-11-23.csv`. Ended "drive saturated". |

Ultrasonic range sensor, with the `distance_mm` column (`d=`):

| File | What it is |
| --- | --- |
| `range-approach-2026-11-23.csv` | Balance from 3 s, 0.15 m/s forward from 6 s at a wall about 80 cm away; contact at about 10.0 s, then pushing until 14 s. Distance 822 mm at the start, 33 to 61 mm in contact. |

Wander with the range stop, recorded on 2026-11-26. **These are in true
units**: the firmware took one wheel revolution as 576 edges, so the 1.545
scaling above does not apply to them. 6 V limit, balance from 3 s, wander from
8 s. The first three report 5 times a second and end at 28 s; the rest report
20 times a second (`r 10`) and end at 43 s. Each ends when the balance time
limit cuts the motors and the robot topples.

| File | What it is |
| --- | --- |
| `wander-range-wall2-2026-11-26.csv` | Head-on at a wall about 1.3 m away. Slows from 48 cm read, stops by range at 14.45 s at 194 mm, closest 159 mm read, 11 cm from its front by tape. Drives over a cable at about 22 s. |
| `wander-low-obstacle-2026-11-26.csv` | A low obstacle under the beam about 1 m ahead: contact at 13.05 s, bump at 13.25 s, leaning up to 11.3 degrees. Then open floor. |
| `wander-chair-leg-2026-11-26.csv` | A chair leg about 1 m ahead: patchy echo until 44 cm, range stop at 12.65 s at 194 mm. A low obstacle hit at about 27.7 s, just before the end. |
| `wander-left-wheel-strike-2026-11-26.csv` | The left tyre strikes a low obstacle at 11.35 s, yaw +1.81 rad/s; bump at 11.70 s, turned right. Two more bumps, both head-on. |
| `wander-left-wheel-strike3-2026-11-26.csv` | Left tyre strike at about 10.4 s, yaw +2.74 rad/s; turned right. |
| `wander-left-wheel-strike4-2026-11-26.csv` | Set up for the left, the right tyre struck at about 11.65 s, yaw -2.05 rad/s; turned left. |
| `wander-cork-45deg-2026-11-26.csv` | A 1 ft cork sheet leaning back at 45 degrees about 1 m ahead, not seen by the sensor: contact at 11.55 s, bump by touch at 11.80 s. Then a range stop at 21.7 s and a slow push stalled at 34.8 s. |
| `wander-wall-alongside-2026-11-26.csv` | Along a wall 10 cm off: 8 m straight with no bump or range stop; closest reading 452 mm, from something ahead it passed. |
| `wander-wall-graze-2026-11-26.csv` | Aimed 15 to 20 degrees into a wall on the left, not seen by the sensor: contact at 15.9 s, bump by touch at 16.26 s with a yaw peak of only +0.16 rad/s, turned right at random. A large pillow at 27.9 s, then the wall on the right at 39.4 s (yaw -1.47 rad/s). |

Over Bluetooth with no cable, recorded on 2026-11-27 with the link at 9600
(`n 1`), through `tools/tumbller.py --ble`.
True units, 5 reports a second (the most 9600 carries), 6 V limit, balance for
40 s. Times count from the Bluetooth connection: nothing resets the board.
Both runs use the same gains.

| File | What it is |
| --- | --- |
| `wander-ble-untethered-2026-11-27.csv` | Balance from 1 s, armed at 7.83 s, then 33 s hands-off within 2.3 degrees. `x` was sent at 6 s, before it armed, and refused. 220 reports, 5.02 a second, longest gap 0.27 s, no broken lines. |
| `wander-ble-untethered2-2026-11-27.csv` | Balance from 0.6 s; `x` sent when it armed at 0.79 s, while still held, so a forward lean past 10 degrees counted as a bump at 2.47 s and it leaned to 19 degrees as it was let go. Then a range stop at 10.6 s (178 mm), a touch bump at 19.1 s and a left side hit at 38.7 s (+1.01 rad/s) before the time limit. 219 reports, 5.02 a second, longest gap 0.27 s, no broken lines. |
| `wander-untethered-ble-2026-11-27.csv` | Untethered start (`u 1`) with no cable, watched over Bluetooth without sending anything. Wandered from 1.9 s, 12 bumps in 179 s, battery 7.05 to 7.03 V. Fell backwards at 181.2 s: pinned 6 cm from an obstacle during a back-up, the wheels barely turned from 177.3 s to 180.2 s (brief creeps of up to 1.2 rad/s: 0.4 rad on the left wheel and 1.0 rad on the right, with a slow yaw of 0.1 to 0.2 rad/s) while the drive rose to 5.6 V, then broke free and tipped past the cutoff. 920 reports, 5.00 a second, longest gap 0.48 s. |

Balance and the mode button on the robot, 2026-11-27, with the tick on
Timer2 and no cable, logged over Bluetooth at 5 reports a second.

| File | What it is |
| --- | --- |
| `balance-timer2-ble-2026-11-27.csv` | First balance on the Timer2 tick, started by a short press of the mode button at the 3 V default. Armed at 13.8 s; about 19 s steady, mean 1.1 degrees from upright. A second press at 33.69 s started a wander, and the push of the press saturated the drive at 3.00 V: stopped at 34.08 s. This is why button runs now use 6 V. |
| `button-6v-ble-2026-11-27.csv` | The same, with button runs at 6 V. Armed at 11.4 s, steady at about 3 degrees forward. A forward push at 22.19 s drove both motors to 6.00 V, and it fell past the cutoff at 22.58 s. Stood up again at 33.0 s, it re-armed and the saturation stop cut it at 33.65 s. |
| `wander-wall-timer2-2026-11-27.csv` | Wander (`x`, 6 V, `b 40`) toward a white wall about 80 cm away. Four approaches; each stopped by a side IR hit at 356-402 mm read (ultrasonic), before the range stop, and turned away from the side seen (right 8 → left; left 7 or 6 → right; right 8 → left). Closest 255 mm. No `back-up stuck`. Loop at most 2.58 ms. |
| `wander-backup-held-2026-11-27.csv` | As above. Stops by IR at 403 mm (right) and 187 mm (left), and one by the right IR alone with no ultrasonic echo ahead. All three back-ups free (wheels to -9 to -10 rad/s), so no `back-up stuck`. |
| `wander-box-pin-2026-11-27.csv` | Wander into a low box held in place. One IR stop at 394 mm, then a touch stop against the box at 12.8 s leaning 7.5-9 degrees forward. The back-up was not pinned: it fell back off the box as the target ramped down (wheels to -8.6 rad/s). The pinned case (leaning back against an obstacle) was not reproduced. |
| `follow-box-ble-2026-11-27.csv` | Follow (`f`, 200 mm) on a box held and moved by hand. Held 192-273 mm, followed forward, backed off a box at 127-160 mm, held still (`x=7`) with nothing in sight, turned right (yaw -0.69 rad/s) on a right IR hit. The left IR reached only 2-4 hits (16.2-16.7 s, with the box close ahead), under the 5 that count as an obstacle, so no left turn. Time limit at 40.7 s. |
| `standup-forward-ble-2026-11-27.csv` | Stand-up from a prop at 21.0 degrees forward, `v 6000` and `b 20`: `standing up` at 1.68 s, `stood up` 0.15 s later, overshoot to 8.7 degrees back. Settled, with the prop pulled away, it leaned -1.7 to +0.8 degrees (mean -0.5). An earlier try with the prop left in place rocked ±4 degrees against it. |
| `standup-backward-ble-2026-11-27.csv` | The same from 17.1 degrees back: `stood up` 0.20 s after `standing up`, overshoot to 7.4 degrees forward. Settled, it leaned +0.3 to +2.7 degrees (mean +1.4): forward of upright, swinging up to about 1.3 degrees either side of that. |

Robot checks on 2026-11-28, firmware `c1eab2f` (follow seeds, back-up
finish, mode-button press map, move off the stand), hardwood floor, battery
6.9-7.0 V idle (low; full is about 8.4 V). Host runs are logged at 5 reports a
second, over Bluetooth with no cable unless noted. Files ending `-record` are
flight records read back with `recorder` after a run started with the mode
button (the last 8 s, 10 samples a second; the first and last sample times are
relative to the end).

| File | What it is |
| --- | --- |
| `button-select-usb-2026-11-28.csv` | Over USB, robot lifted, battery switched off (4.1 V reads USB power). Short presses while stopped printed `button: mode wander`, `mode follow`, `mode balance`, `mode wander` at 45.1, 47.9, 53.7 and 58.6 s (on the console; the CSV holds only the reports, so its `mode` column stays 0); the front pair green, blue, violet, green, the rear white. Loop at most 1.56 ms within 1 s of each press (the mode byte's EEPROM write), no overruns. |
| `standup-forward-lowbatt-ble-2026-11-28.csv` | `v 6000`, `b 30` with the robot propped at only 9-10 degrees forward, under the 12-degree stand-up window: no stand-up. Held upright by hand at 11.2 s, then 20 s balanced within about 2 degrees at 6.92-6.98 V. |
| `standup-forward-lowbatt-ble-2026-11-28-run2.csv` | The same from 22.9 degrees: `standing up` at 3.128 s, `stood up` and `stopped` both at 3.252 s. The drive was cut by an unrecognised command line, probably a damaged heartbeat, and it fell back to -68 degrees. The battery sagged to 6.30 V during the rise. |
| `standup-forward-button-lowbatt-2026-11-28-record.csv` | Button-started (no host) from 22.5 degrees forward: stood up and drove about 14 cm back in 1.2 s (wheels to -9.8 rad/s), then a wheel went off the bench edge and it fell. |
| `standup-forward-button-prop-2026-11-28-record.csv` | The same, further from the edge, with the prop left in place: ended 15-18 cm clear and never rocked back into it. Over the 6.3 s before pickup it leaned -1.0 to +1.0 degrees (mean about -0.3), swaying about ±1 cm with a period of about 3.5 s. Ended by the pickup's saturation stop. |
| `standup-backward-button-prop-2026-11-28-record.csv` | From the backward rest, prop left in place: moved off and stayed clear, but only 2.5-7.5 cm from the prop, as the operator measured, against 15-18 cm from the forward rest. 8 s steady at +1.0 to +3.0 degrees (mean +2.1). Ended when the host's `l` arrived during the run ("stopped by a command"). |
| `button-run-floor-2026-11-28-record.csv` | Button run on the floor: follow (phases 6/7) switched by a short press to balance (0), then a quick double-press back to follow. Never more than 4 degrees. Ended by a long press ("stopped by a command"). |
| `wander-ble-2026-11-28.csv` | `v 6000`, `b 150`, `x` at 8 s. 9 back-ups in 144 s: 7 took 1.6-2.9 s and reached 95% or more of the 7.23 rad; one crawled near its end and ended slow and near at 4.4 s, 4.1 cm short; the first, 1.4 s after release by hand, took 5.8 s. Battery 6.69-6.91 V while driving, loop at most 2.4 ms, no overruns, no `back-up stuck`. |
| `follow-button-2026-11-28-record.csv` | The end of a button-started follow on a box moved by hand: 7.5 s holding (phase 7, nothing in view), then the pickup's saturation stop. The left turn and the dead stop were checked by eye only. |
| `standup-after-fall-ble-2026-11-28.csv` | `v 6000`, `b 55` from a prop at 20.0 degrees: `standing up` at 3.178 s, `stood up` 0.03 s later, then it balanced until the time limit at 57.3 s. No stray `stopped` this time. |
| `standup-after-fall-ble-2026-11-28-run2.csv` | `v 6000`, `b 55`, started already upright (no stand-up); a push at 33.3 s made it fall past the cutoff at 33.66 s, but it knocked the prop over and lay at 69 degrees, outside the window, so the fall-in-window case was not exercised (it is covered by `sim/test_standup.c`). |

Newer firmware ends the report line in `le=`, the command lines the firmware
rejected since power-up (a bad or missing checksum, or too long), and the
host tool logs it as a `rejected_lines` column. No log here has it yet.

The same day, later, firmware `67dbae4` (host lines carry a `*HH`
checksum once the watchdog is on; the untethered wait needs a long
press), battery 7.0-7.25 V after a part charge. Over Bluetooth with no cable,
through the host tool, which now adds the checksum to every line it sends. The
report carries `le=`, the lines refused since power-up; it read 2 throughout,
both deliberate bad checksums sent earlier over USB (`s*00` during a balance
answered `err sum` without stopping).

| File | What it is |
| --- | --- |
| `standup-checksum-ble-2026-11-28-run1.csv` | `v 6000`, `b 20` from a prop that slid from 18 to 11 degrees in the first 4 s, so the robot never lay still in the window and armed the ordinary way. No stray stop. |
| `standup-checksum-ble-2026-11-28-run2.csv` | `standing up` at 3.138 s, `stood up` at 3.379 s, no stray stop. The Bluetooth link dropped at 7.6 s while it balanced calmly (7.22 V, tilt within 2 degrees); the watchdog kept it balancing until the 20 s limit, as the operator watched. The log ends at the drop. The host tool crashed on closing, and had connect trouble around it. |
| `standup-checksum-ble-2026-11-28-run3.csv` | `standing up` at 3.123 s, `stood up` 0.13 s later, balanced until the time limit at 22.3 s. No stray stop. |
| `wander-checksum-ble-2026-11-28.csv` | `v 6000`, `b 150`, `x` at 8 s: 144 s of wander, 9 back-ups, battery 7.09-7.22 V while armed, loop at most 2.6 ms, no overruns, ended on the time limit. No line refused over Bluetooth. |

Since the balance trim was added, the report carries `t0=` after `t=`, the
balance trim θ0 ([docs/behaviour.md, "Balance trim"](../docs/behaviour.md#balance-trim)), logged as a `trim_cdeg` column, and
`t=` (`tilt_cdeg`) is the tilt measured from θ0: the tilt read is
`tilt_cdeg + trim_cdeg`. The flight record's tilt is measured from θ0 too, but
the record does not keep θ0, which can move during a run; `t` after the run
gives where it ended. Every log here predates it, with θ0 at 0, so its
`tilt_cdeg` is the tilt read. No log here has the column yet; the host tool now needs `t0=` in a
report line, so it no longer reads reports from older firmware.

The back stand, 2026-11-29, firmware `8ec3be8`. A stand now clips loosely to the back of the robot (a front stand would block the ultrasonic and side IR), and it moves the centre of mass back. Over Bluetooth with no cable, battery about 7.2 V.

| File | What it is |
| --- | --- |
| `wander-back-stand-ble-2026-11-29.csv` | `v 6000`, `b 90`, `x` at 8 s, starting on the back stand. Rest read +17.4 degrees; `standing up` at 3.134 s and `stood up` at 3.225 s, then the body swung back to -11 degrees with the drive saturated at -6 V from 3.6 s, and `drive saturated, stopped` at 4.039 s. It slid back on the stand to -16.9 degrees; `x` at 8 s was refused (`err x`). No wander ran. |
| `tilt-back-stand-ble-2026-11-29.csv` | 17 s of reports, idle, with the stand clipped on, as the operator held the robot body vertical, rested it on the back stand, then held it where it balanced. Read by value (the phases and the 5 s windows don't line up exactly): vertical 0.2 degrees (-0.1 to 0.5), on the back stand -14.8 degrees, balanced +17 to +25 degrees. So the stand moves the balance angle about 20 degrees forward. |

Balance-trim checks, 2026-11-29, with the clip-on back stand. The first two are on firmware `8f39843`; the rest are on `48ccf2a`, after the Nano's fuses were fixed. These carry the `trim_cdeg` column: the tilt read is `tilt_cdeg + trim_cdeg`.

| File | What it is |
| --- | --- |
| `trim-capture-stand-usb-2026-11-29.csv` | Over USB, θ0 at 0, held at about +20 degrees read and started with a long press. With wander selected, `button: start wander`; the hold was taken for a forward rest on a stand: `standing up` at 14.51 s, `stood up` at 14.68 s, `drive saturated, stopped` at 15.33 s. |
| `trim-capture-stand-usb-2026-11-29-run2.csv` | θ0 set to 20 with `t 20`, held very still at +17.4 degrees read (-2.6 from θ0) from 12 to 18 s after `button: start balance`: it never armed, because that firmware also required a hold within 12 degrees of upright. Then handled by hand, and `battery low, stopped` at 38.2 s as the pack sagged to 4.0 V, just before the board stopped booting. |
| `trim-creep-carpet-ble-2026-11-29.csv` | Over Bluetooth on firmware `48ccf2a`, 3.3 s of balancing before the link dropped at 5.6 s: θ0 16.98 to 16.95 degrees, battery 7.94 V. |
| `trim-creep-floors-usb-2026-11-29.csv` | Over USB, slack cable. Hardwood, 52.8-73.1 s: θ0 captured at 18.03 and refined to 17.20 degrees, nearly still (+0.7 then -0.2 cm/s before the pickup). Carpet, 86.7-99.9 s: captured at 24.74 degrees, about 5 forward of where it balances; it rolled forward at about 6.7 cm/s while θ0 refined to 19.44, then stopped creeping (-1.0 cm/s). An earlier creep was most likely a cable under tension. |
| `wander-carpet-noprop-fall-2026-11-29-record.csv` | Flight record, firmware `48ccf2a`, no prop, on carpet, started held near upright with a long press (wander selected). Armed at -3.8 s, still for about 2 s, wander from -1.9 s: lean 4.5, 9.0 and 11.5 degrees at -1.3, -1.0 and -0.7 s as the drive rose to the 6 V limit, then the saturation stop (mode 0 at -0.4 s) cut the motors and it fell forward to 62 degrees. |

Two battery checks from the evening of 2026-11-29 (firmware `48ccf2a`, over USB, after a full charge), already in the repository but not described until now:

| File | What it is |
| --- | --- |
| `battery-load-test-usb-2026-11-29.csv` | Wheels lifted: idle 7.90 V, `m 6000 6000 3000` 7.85 V (min 7.80), recovered 7.90 V; `m 8000 8000 3000` 7.83 V (min 7.78), recovered 7.89 V. A sag of about 0.07 V: no sign of a weak cell at this low current (free-spinning wheels). |
| `battery-wiggle-test-usb-2026-11-29.csv` | 60 s idle while the operator flexed the battery box, cells, switch and wires: 7.881-7.912 V throughout, no drop to the 4.0 V pack-off level. |

Robot checks on 2026-11-29 (evening) and 2026-11-30, over USB unless noted, battery 7.7-7.9 V unless noted. Firmware `48ccf2a` until the lie-down; `09e6a5b` for the stand-up, held start and carpet wanders; `d7921cd` (`-mcall-prologues`) for the balance checks and motor tests. **From the first carpet wander on 2026-11-30, the left wheel often neither turned nor counted**, so the carpet and balance logs from then until the last motor loop are compromised; per-wheel travel is in each entry, as the range each wheel's position covered over the log (largest minus smallest `left_mrad` / `right_mrad`), not its final value.

| File | What it is |
| --- | --- |
| `lie-down-back-stand-usb-2026-11-29.csv` | `z` while balancing at 16.6 degrees read (θ0 16.7): settled about 0.5 s, tipped back past 10 degrees by 15.75 s, resting at -1.7 degrees read from 15.96 s; `lay down` at 16.77 s, then a clean end. No fall, no forward motion. |
| `standup-back-stand-25-usb-2026-11-30.csv` | Long press resting on the back stand at -2.0 degrees read, saved θ0 16.75: `standing up` at 19.43 s, `stood up` at 19.59 s, then balanced about 21 s (9.2-20.2 degrees read) until picked up. |
| `held-start-25-usb-2026-11-30.csv` | Long press held still at 16.2 degrees read: armed at 10.34 s with θ0 captured at 16.14, balanced about 22 s; the pickup ended it with `drive saturated, stopped` at 32.42 s. Last log with both wheels working: position range left 29.3, right 22.2 rad (final positions -28.7 and -21.6 rad). |
| `wander-carpet-28-ble-2026-11-30.csv` | Over Bluetooth, back stand on, carpet. Balancing at θ0 16.0 and later 21.7, the right IR read 8 hits and the ultrasonic 37-131 mm (the floor) before wander started; wander backed up turning left at once, and both back-ups ended on the saturation stop, resting on the stand. Left wheel travel 0.9 rad against 28.1 right. |
| `wander-carpet-28-nostand-fall-2026-11-30-record.csv` | Flight record, no stand, carpet, 6 V button start: wander from -1.7 s, lean 1.5 to 20.5 degrees as the drive reached 6 V, then `fell` (not the saturation stop). Its wheel column is the mean of both, so the left fault doesn't show here. |
| `wander-carpet-v7500-usb-2026-11-30.csv` | `v 7500`, `b 60`, `x` at 8 s, carpet, no stand: lean 0.9 to 19.5 degrees in 0.8 s with the drive at 7.5 V, then fell forward. Left wheel travel 0.14 rad against 10.9 right. |
| `wander-carpet-v7500-a1500-usb-2026-11-30.csv` | As above with `a 1500`: the speed target rose for 2 s with the wheels barely turning, then a lean of 13 degrees, a back-up, and `drive saturated, stopped` at 11.26 s, falling forward. Left 3.9 rad against 19.3 right, so the earlier stiction reading is in doubt. |
| `call-prologues-balance-usb-2026-11-30.csv` | Battery off at first (`button: err battery`, 4.1 V); then with the pack on, a short balance from 15.34 to 19.17 s, and a second run armed at 42.39 s that ran away backwards and fell at 43.6 s. Left 1.5 rad against 11.9 right. |
| `call-prologues-balance-usb-2026-11-30-run2.csv` | Armed at 8.33 s, then from 10.3 s the robot swung left and fell forward at 11.1 s with the left wheel at 0 counts while driven at 6 V. |
| `call-prologues-balance-usb-2026-11-30-run3.csv` | After the connection came back: θ0 captured at -1.79, balanced 33 s within -1.0 to +1.9 degrees of it, both wheels moving (2.46 and 2.32 rad), loop at most 2.15 ms, no overruns. |
| `left-wheel-motor-test-usb-2026-11-30.csv` | Wheels lifted, `m 3000 3000 3000`: left 0 mrad and the left wheel didn't turn; right 30.3 rad. |
| `motor-test-swapped-usb-2026-11-30.csv` | The same with the motor plugs swapped: the board's left channel still dead, the right channel drove the left motor (35.2 rad), so both motors are fine. |
| `motor-test-restored-usb-2026-11-30.csv` | Plugs back: left 0, right 31.5 rad. |
| `left-channel-wiggle-usb-2026-11-30.csv` | 12 pulses of `m 3000 3000 3000` while the operator pressed around the board: left moved 55 mrad once (27.0-27.2 s), right 430 rad. |
| `left-channel-wiggle-usb-2026-11-30-run2.csv` | Plugs swapped: both channels worked from 3.5 s (left 398, right 435 rad). |
| `left-channel-wiggle-usb-2026-11-30-run3.csv` | Plugs back: left 0 in every pulse except 0.2, 0.1 and 0.5 rad twitches; right 27-32 rad per pulse. |
| `left-channel-wiggle-usb-2026-11-30-run4.csv` | Left 0 in all 6 pulses before the log stopped at about 23 s (USB disturbed); right 25-31 rad. |
| `left-channel-wiggle-usb-2026-11-30-run5.csv` | Battery off (4.1 V): every motor command refused, no movement. |
| `left-channel-wiggle-usb-2026-11-30-run6.csv` | Pulses 1: right only; 2: neither; 3-5: left only (19.1, 34.0, 3.4 rad); 6-12: neither, with the battery at 7.8 V. The dead side moves, so the fault is shared. |
| `left-channel-wiggle-usb-2026-11-30-run7.csv` | Left about 35 rad every pulse; right dead for 3 pulses, then about 31 rad from 12.5 s once the operator pressed the board. |

Wheel check for #11, 2026-12-04, over USB at 115200, battery on, both wheels off the ground. Recorded with 576 encoder edges per turn, so the wheel columns are in true units: read them with `tools/fit.py motor --log FILE --edges 576`. The firmware revision was not read: the boot line does not report it, and no flash is recorded since `d7921cd` (2026-11-30). The account is in [docs/behaviour.md](../docs/behaviour.md).

| File | What it is |
| --- | --- |
| `sweep-wheels-check-2026-12-04.csv` | `tools/tumbller.py sweep` defaults (0.25 V steps to ±5 V, forward then backward). Battery 7.666-7.866 V under the sweep. The right wheel dragged: first moved between 0.75 and 1.00 V, coast-down 32.4 rad/s^2. |
| `sweep-wheels-check-2026-12-04-run2.csv` | The same sweep, after both wheels were turned by hand with the robot off. Battery 7.613-7.781 V. The right wheel first moved between 0.25 and 0.50 V and coasted down at 12.0 rad/s^2, both in its 2026-11-16 band, but its line crossed zero at 0.37 V against 0.18 V then: some drag may remain. |

Loaded balance for #11, 2026-12-05: an iPhone resting on its kickstand on top of the robot, not attached; the operator saw it stay put. All on a hard-wood bench, over USB, battery on, with `v 6000` and a timed `b`. At 5 reports a second: the link was at 9600 for the first four and at 115200 for the turns, but no run sent `r`. Recorded with 576 encoder edges per turn. The "loaded design" gains are `p 0 42319`, `p 1 1184`, `p 2 636`, `p 3 267`, sent at the start of each run and not kept across a reset. The account is in [docs/behaviour.md](../docs/behaviour.md).

| File | What it is |
| --- | --- |
| `balance-no-phone-bench-usb-2026-12-05.csv` | `b 60`, no phone, the robot's own gains. Battery 7.352-7.482 V. Tilt SD 0.48 deg, drive median 0.56 V: today's baseline, in line with 2026-11-16. |
| `balance-phone-kickstand-usb-2026-12-05.csv` | `b 60`, phone on, the robot's own gains. Battery 7.298-7.498 V. Tilt SD 2.32 deg, period 1.4 s, drive median 1.43 V, trim drifting +3.6 to +4.3 deg: about 5 times the baseline rocking. |
| `balance-phone-kickstand-gains-usb-2026-12-05.csv` | `b 60`, phone on, the loaded design gains. Battery 7.283-7.398 V. Tilt SD 0.47 deg, drive median 0.59 V: back to the baseline. |
| `balance-phone-kickstand-gains-drive-usb-2026-12-05.csv` | `b 75`, phone on, loaded design gains; `d 100 0 1000` and `d -100 0 1000` twice, and `d 0 ±500 1000` once each way. Battery 7.107-7.367 V. Straight drives travelled 11.5-15.3 cm for a nominal 10. The left turn, 4 s after a reverse drive, peaked at 1.26 rad/s and touched the 6 V limit. |
| `balance-phone-kickstand-gains-turns-usb-2026-12-05.csv` | `b 60`, phone on, loaded design gains; `d 0 ±300 1500` twice each way and `d 0 ±500 1000` once each way, from rest. Battery 7.199-7.375 V. Every turn within 4 deg of its command, tilt within about 1 deg, at most 1.4 V. |

Checks of the defaults from #22 for #11, 2026-12-07: no phone, a hard-wood bench, over Bluetooth at 9600 (5 reports a second), battery on, `v 6000` and a timed `b`. Recorded with 576 encoder edges per turn. The `oldfw-` runs were made before the board was flashed (an earlier flash had failed for want of the port), so they run the gains and the 2.5 rad move off the stand from before #22; the `newfw-` ones run `mainline` `10c897d`, flashed and verified that day. Each run that ended on its time limit or the saturation stop with no hand on the robot dropped it, and after each the Bluetooth module needed a power cycle. The account is in [docs/behaviour.md](../docs/behaviour.md).

| File | What it is |
| --- | --- |
| `oldfw-balance-no-phone-ble-2026-12-07.csv` | `b 60`, held still to arm. Battery 7.521-8.195 V. A slow rocking from 12 s (wheels about a 2.4 s cycle), tilt SD 0.68 deg, drive median 0.69 V, peak 1.28 V; lifted at 34.9 s and stopped by the saturation stop 0.4 s later. A button run then stood up from the stand and fell when the tool's stop ended it. |
| `oldfw-standup-hold-ble-2026-12-07.csv` | `b 75` from resting on a stand: stood up in 0.15 s and moved off with a 1.5 s, 2.5 rad target, then held for 74 s untouched. Battery 8.057-8.180 V. Fell back when the time limit cut the motors. |
| `oldfw-standup-lift-ble-2026-12-07.csv` | `b 110` from a bench leg: stood up, moved off (peak 2.4 rad, settled at 1.8 rad; the operator measured a 6 cm gap), held, then lifted, tipped past the cutoff twice, re-armed when held upright, and stopped by the saturation stop about 1 s after the drive reached the limit. Battery 8.004-8.172 V. The link was lost at 44.8 s. |
| `newfw-standup-hold-lift-ble-2026-12-07.csv` | `b 110` from a bench leg on the new firmware: a 1.56 s, 3.51 rad move-off target, but the encoders logged only 0.4 rad of travel. Held 15-75 s: tilt SD 0.39-0.59 deg, drive median 0.43-0.50 V, peak 1.13 V. Battery 8.019-8.188 V. Fell back when the time limit cut the motors. |
| `newfw-standup-lift-ble-2026-12-07-run2.csv` | The same from the bench leg: the operator measured it go from 4 to 12 cm from the leg, against about 0.4 rad (1.3 cm) of logged wheel travel. Held 12-38 s: tilt SD 0.46 deg, drive median 0.50 V, peak 1.10 V. Battery 8.019-8.134 V. The time limit ended it as it was lifted. |
| `newfw-lift-swing-ble-2026-12-07.csv` | `b 60`, lifted at once and held at the balance angle (tilt within 0.05 deg of the trim, no drive) until 51 s, then swung gently, about ±1.5 deg: wheels to 4-13 rad/s, drive to 3.5 V, under the limit, so no stop before the time limit. Battery 8.004-8.126 V. |
| `newfw-lift-swing-ble-2026-12-07-run2.csv` | `b 60`, armed at 3.6 s, lifted and swung about ±20-30 deg at about 2 Hz from 9.4 s: the drive at the 6 V limit in 5 of 8 samples to 11.0 s, dipping to 0.6 V between; the saturation stop at 11.2 s. Battery 7.559-8.119 V. |

Distance checks for #11, 2026-12-07, on `mainline` `10c897d`: over Bluetooth at 9600 (5 reports a second), battery on, on the floor beside a tape measure. Recorded with 576 encoder edges per turn; distances below take the wheel radius as 32.5 mm. For the drives, `v 6000`, `b 30` or `b 45`, and `d ±100 0 3000` (0.1 m/s for 3 s, a 30 cm hold point); the operator read where the robot came to rest on the tape. With the phone mounted, Bluetooth connected only once the phone's own Bluetooth was off. The account is in [docs/behaviour.md](../docs/behaviour.md).

| File | What it is |
| --- | --- |
| `encoder-tape-push-ble-2026-12-07.csv` | Motors off, pushed 50 cm by hand along the tape. Battery 8.073-8.119 V. Logged 53.3 / 54.8 cm left / right. |
| `encoder-tape-push-ble-2026-12-07-run2.csv` | The same push, 50 cm. Battery 8.057-8.111 V. Logged 59.7 / 59.3 cm: with no drive the single-channel encoders cannot subtract a roll back, so hand pushes do not calibrate the scale. The link dropped at 47.3 s. |
| `drive-tape-ble-2026-12-07.csv` | No phone, `d 100 0 3000` at 8 s. Battery 7.935-8.103 V. Peak 42.6 cm, settled 29.8 cm logged; 30 cm on the tape. |
| `drive-tape-phone-ble-2026-12-07.csv` | Phone mounted, forward at 8 s and back at 20 s. Battery 7.958-8.126 V. Forward 29 cm on the tape (32.8 logged), peak 42.3; back 26 cm (27.1 logged), 12 cm past. |
| `drive-tape-phone-ble-2026-12-07-run2.csv` | The same. Battery 7.965-8.088 V. Forward 24 cm (23.7 logged), back 24 cm (24.5 logged): about 6 cm short of the hold point both ways, overshoot about 2 cm. |
| `drive-tape-phone-ble-2026-12-07-run3.csv` | The same. Battery 7.858-8.088 V. Forward 28 cm (34.5 logged), back 27 cm (31.2 logged), overshoot 2-4 cm. Ended on the saturation stop as the operator took hold. |

The encoder fault behind #25, 2026-12-07, on `mainline` `10c897d`, with the phone's Bluetooth off. The account is in [docs/hardware.md](../docs/hardware.md#spurious-edges-at-motor-switching).

| File | What it is |
| --- | --- |
| `drive-peak-rest-phone-ble-2026-12-07.csv` | Phone mounted, `b 30`, `d 100 0 3000` at 8 s; the operator marked the furthest point (37 cm) and the rest point (21 cm) on the tape. Measured from where it armed, the log gives about 56 and 28.8 cm, and 3.7 rad (about 12 cm) counted before the drive with no movement seen. |
| `stalled-wheels-usb-2026-12-07.csv` | On its back, both wheels gripped still, over USB at 9600: `m 1000 1000 1000` at 1 s, `m 2000 2000 500` at 3.5 s. 0.24 rad counted on the left and 0.70 rad on the right (the counts at the end, since the board booted), nearly all at the switching. |

The encoder filter on the robot for #25, 2026-12-08: on its back, both wheels gripped still, battery on, over USB at 9600, `m 1000 1000 1000` at 1 s and `m 2000 2000 500` at 3.5 s; and one tape drive. The account is in [docs/hardware.md](../docs/hardware.md#spurious-edges-at-motor-switching).

| File | What it is |
| --- | --- |
| `stalled-wheels-filtered-usb-2026-12-08.csv` | `mainline` `3635616`, a 150 us window. 0.22 rad counted left and 0.33 rad right, at switch-on and switch-off. |
| `stalled-wheels-edge250-usb-2026-12-08.csv` | The same with a 250 us window. 0.00 rad left and 0.14 rad right. |
| `drive-peak-rest-phone-filtered-ble-2026-12-08.csv` | `3635616` (150 us), phone mounted, `b 30` and `d 100 0 3000` at 8 s. From where it armed, the log gives a 33.5 cm peak and a rest of 26-29 cm; the operator marked 28 cm and then a few cm back. It armed at 5.0 s and rolled back about 7 cm before the drive. |
| `wheel-spin-usb-2026-12-08.csv` | `mainline` `afd093f` (250 us), wheels in the air, after the operator saw one wheel not drive once after arming: both wheels turned and counted at ±1, 2 and 3 V (the 3 V default limit capped 4 V). The right ran 4 to 16% slower than the left, most at -1 V. |
| `drive-peak-rest-phone-edge250-ble-2026-12-08.csv` | `afd093f` (250 us), phone mounted, armed at 3.4 s, `d 100 0 3000` at 12 s. From where it armed, the log gives a 39.7 cm peak and 30.5 cm at the end; the operator marked 35.6 cm and 30.5 cm. |

Floor checks for #11, 2026-12-08, on `mainline` `afd093f` (the 250 us encoder filter): phone and mount on top (289 g together), a hard-wood floor, battery on, `v 6000` and a timed `b`, standing up from its stand, 5 reports a second. Distances are from the mean position over the 3 s before the first drive. Runs 2 and 3 were filmed side-on by a fixed camera; the video distances track the near wheel's contact point, scaled from floor boards of known width (run 2) and from the wheel's diameter so measured (run 3), good to about 5%. The videos are not in the repository.

| File | What it is |
| --- | --- |
| `balance-phone-floor-turns-ble-2026-12-08.csv` | Bluetooth. `b 72`, armed at 3.5 s; a hold to 42 s, then `d 0 ±300 1500` at 42, 48, 54 and 60 s (left, right, left, right). Battery 7.835-7.981 V. Hold 10-40 s: tilt SD 0.55 deg, drive median 0.75 V, peak 1.49 V, wheels crept 5 to 7 cm forward. Turns: +23, -21, +21 and -27 deg from the gyro against ±26 asked, tilt within 1.6 deg, peak drive 1.74 V. No fault. |
| `drive-rest-phone-ble-2026-12-08-run1.csv` | Bluetooth. `b 45`, armed at 5.2 s, `d 100 0 3000` at 12 s and `d -100 0 3000` at 26 s. Battery 7.797-7.981 V. Logged: forward peak 41.0 cm, rest 30.9 cm; back to -6.7 cm, rest 5.2 cm. The operator read 35 cm and 27 cm on a tape going forward. |
| `drive-rest-phone-ble-2026-12-08-run2.csv` | Bluetooth. `b 51`, steadied by hand until it armed at 11.6 s, drives at 18 and 32 s. Battery 7.812-7.965 V. Logged: forward peak 39.7 cm, rest 24.4 cm; back to -17.1 cm, rest -7.7 cm. Video: 33.4 and 20.5 cm; -12.2 and -6.7 cm. |
| `drive-rest-phone-usb-2026-12-08-run3.csv` | USB at 9600, the cable trailing. `b 51`, armed at 8.5 s, drives at 18 and 32 s. Battery 7.812-7.965 V. Logged: forward peak 37.8 cm, rest 31.6 cm; back to -6.4 cm, rest 4.0 cm. Video: 34.5 and 28.3 cm; -4.5 and 3.4 cm. Over the whole trace from 17 to 46 s, at the log's 5 reports a second, one scale factor of 1.11 fits the log to the video within 0.4 cm RMS; the four points here fit less well (0.8 cm RMS), the furthest point back being 1.4 cm off. |
