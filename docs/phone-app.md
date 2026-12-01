# Phone app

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
| `4` | tilt forward | lie down backward, onto the back stand (see [Lie-down](behaviour.md#lie-down)) |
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
- Mid-lie-down: it carries on and ends on its stand, as in [Lie-down](behaviour.md#lie-down).

Still to check on the robot, with the ElegooKit app on a phone and the robot
at `n 1`: every button, including `0` and `3` doing nothing; the joystick's
release; whether the app repeats a held button, and how fast (if it does not,
a held joystick stops after 1 s); lie-down onto the back stand then `5`, from
standing still and from a slow drive (expected to lie back onto
the lengthened stand and then stand up); the lean it lies at on its stand;
and the phone
disconnecting mid-drive, mid-wander and mid-lie-down. Also that the host tool
over Bluetooth is unaffected.
