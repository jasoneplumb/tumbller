# Simulation

## Simulation against the robot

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
  the control period (`sim/rig.h`), no extra drag for a wheel at rest to
  break (`roll_stick`; 12% of the robot's weight needs about 1 V to start the
  wheels, as a carpet did), and no rolling resistance at the floor
  (`roll_resist`; about 5% of the robot's weight on the floor of 2026-11-27,
  see [Wander](behaviour.md#wander)).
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

## Fitting the unknown parameters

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

## Choosing the gains

`tools/gains.py` runs a gain set (tilt, tilt rate, speed and speed integral;
the yaw loop is left alone) through four scenarios: standing hands-off, a
tap, the 0.46 m/s step, and 0.3 m/s held for 8 s. It does so on six plants:
the identified one and ones with the least certain parameters moved
(resistance x0.7 and x1.4, play x2, 5 ms more delay, centre of mass x1.3).
Each plant's score weighs the rocking, the tap's peak tilt, settling time
and drive, the step's drive and speed overshoot against what the reference
gains (tilt 27, tilt rate 1.5, speed 0.583, speed integral 0.259, the
unloaded robot's until #21) do on the same plant. A gain set's score is its worst plant's. It
fails if on any plant it falls, does not hold 0.3 m/s within 0.02 m/s, or
changes the drive's sign more than one more time a second than the robot's
gains do. That last is how the model shows the shake.

    tools/gains.py score                         # the firmware's defaults
    tools/gains.py score kp_tilt=42 kd_tilt=1.0  # with some changed
    tools/gains.py design --starts 3

On the identified plant the trade-off is between rocking and shaking. The
rocking falls as the tilt gain rises, since the lean that starts the wheels
is the starting voltage over that gain, but every set that rocks less also
shakes more. The search, held to the robot's shake, found nothing better than
the robot's gains (a score of 6.48 against 6.50). Without that limit it
moved the tilt gain to the top of its range. Raising only the speed gains
makes the model fall. So the defaults stayed as they were until the phone
went on top (below).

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

With a phone on top (#11) the reference gains fall in both driving scenarios
on a model with the phone added, and the robot rocked five times as much. The
gains designed for that load, tilt 42.319, tilt rate 1.184, speed 0.636 and
speed integral 0.267, are now the firmware's defaults (#21; the account is in
[behaviour.md](behaviour.md)). On the unloaded plant they do not fall and
rock about half as much as the reference gains, 0.65 degrees against 1.23,
but change the drive's sign 3.75 times a second against 2.5, past the shake
limit on all six plants. The robot showed no shake on them loaded. An
unloaded hold on the robot will show whether the model's shake is
pessimistic here too; if it does shake, set the reference gains with `p`
(`p 0 27000`, `p 1 1500`, `p 2 583`, `p 3 259`) for runs without the phone.

`tools/gains.py --phone` runs the same scenarios on the plant with the phone
added (`build/simulate phone_h=0.24`, `plant_add_phone` in `sim/plant.h`):
the variants above with the phone, the centre of mass's replaced by the phone
1 cm higher and 2 cm lower, each scored against the reference gains on the
unloaded plant. The defaults came from a search on that plant run before the
mode was in the tool, and the mode does not reproduce its variant set
exactly. It gives:

| Gains, with the phone | Result |
| --- | --- |
| Reference | fall or lose the held speed on all seven variants |
| Defaults | 5.5 to 6.0 on six variants; 7.25 with the resistance x0.7, from a slower settle after the tap |

    tools/gains.py score --phone                 # the defaults, loaded
    tools/gains.py design --phone --starts 3

`sim/test_balance.c`'s `default_gains_shake` holds the defaults to the model's
shake: under 6 sign changes a second with the phone, the limit the reference
gains are held to, and under 9 without it, short of the rate the shaking gain
gives. The model gives 3.1 to 5.2 and 5.6 to 7.2.
