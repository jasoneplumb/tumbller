#!/usr/bin/env python3
"""Fit the simulation's unknown plant parameters to logs from the robot.

    fit.py features     print the features measured from the robot's logs
    fit.py motor        the motor constants measured from the voltage sweep
    fit.py compare [name=value ...]
                        simulate with the given plant parameters and show
                        each feature beside the robot's
    fit.py fit [--starts N] [--seed S] [--ignore TEXT ...]
                        search for the parameters that match best, leaving
                        out features whose name contains TEXT

Both `compare` and `fit` take --set NAME=VALUE (repeatable) to hold any of
build/simulate's options at a value, a fitted parameter included, which then
is not searched: e.g. --set motor_r=8 --set delay_steps=4.

The robot and the simulation are reduced to the same features by the same
code: the size and period of the steady rocking, the shape of the recovery
from a tap, the response to a speed step, and the shake at the higher tilt
rate gain. A tap's strength is unknown, so for each tap the simulated kick is
adjusted until the peak tilt matches, and the rest of the recovery is
compared.

Needs build/simulate (run `make simulate`). Python standard library only.
"""

import argparse
import csv
import math
import os
import random
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIMULATE = os.path.join(ROOT, "build", "simulate")

# What the robot was running when the logs were made (data/README.md), with
# the speed gains in true wheel units (see LOG_SCALE). Everything else not
# searched is the simulation's default (sim/plant.h, sim/rig.h).
FIXED = {"v_max": 6.0, "kp_tilt": 27.0, "kd_tilt": 1.5, "kp_vel": 0.9 / 1.545,
         "ki_vel": 0.4 / 1.545}

# The logs were recorded with an encoder count of 890 edges per turn; it is
# 576 (core/robot.h), so their wheel speeds are scaled up by this to true
# units.
LOG_SCALE = 890.0 / 576.0

# Encoder edges per wheel turn a log was recorded with, to the scale that
# turns its logged angles into true units (docs/hardware.md#encoder-count).
EDGES_SCALE = {890: LOG_SCALE, 576: 1.0}

# Fitted parameters: (start, low, high).
SEARCH = {
    "l_com": (0.0285, 0.01, 0.15),      # axle to body centre of mass, m
    "i_body": (0.0071, 0.0002, 0.02),   # body pitch inertia, kg m^2
    "friction_v": (0.125, 0.02, 1.0),   # dry friction per wheel, V
    "motor_r": (7.8, 1.0, 20.0),        # winding resistance, ohm
    "backlash": (0.031, 0.002, 0.08),   # gear play at the wheel, rad
}

ROCKING_LOG = ("data/balance-run4-kd1.5-60s-2026-11-16.csv", 10.0, 60.0)
TAP_LOG = "data/balance-run5-kd1.5-taps-2026-11-16.csv"
TAP_WINDOWS = ((19.4, 22.5), (27.9, 31.0))  # host seconds, one per tap
# 0.46 m/s forward for 2 s (asked for 0.3 with the old encoder count).
STEP_LOG = "data/drive-run2-0.3mps-2026-11-23.csv"
STEP_SPEED = 0.3 * LOG_SCALE  # m/s
STEP_HOLD = 2.0               # s
STEP_SECONDS = 4.0            # measured from the command
# The tilt rate gain at which the robot shook, and its two runs at that gain.
SHAKE_GAIN = 3.0
SHAKE_LOGS = ("data/balance-run1-kd3.0-2026-11-16.csv",
              "data/balance-run2-kd3.0-2026-11-16.csv")
SHAKE_SECONDS = 35.0  # simulated, long enough for the shake to build up
SHAKE_WINDOW = 2.0    # the shake is measured over its strongest stretch this long
SWEEP_LOG = "data/sweep-2026-11-16.csv"

SETTLE = 10.0     # simulated seconds discarded before measuring rocking
ROCK_SECONDS = 40.0
KICK_TIME = 20.0  # when the simulated tap lands
TAP_SECONDS = 3.0
FELL = 1.0e3      # cost of a simulated robot that does not stay up


# ---- Reading logs -----------------------------------------------------------

def read_log(path, wheel_scale=LOG_SCALE):
    """Rows of a robot CSV as (seconds, tilt deg, wheel rad/s, drive V),
    balance mode only, with the wheel speed scaled to true units."""
    return [row[:4] for row in read_log_with_target(path, wheel_scale)]


def read_log_with_target(path, wheel_scale=LOG_SCALE):
    """As read_log, with the speed target after the ramp limit (rad/s of
    wheel, true units; zero in logs without it) as a fifth column. The tilt
    is the report's, measured from the trim: with the trim right, the
    centre of mass's lean, as in the plant with no `com_offset`."""
    rows = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            if row.get("mode", "2") != "2":
                continue
            rows.append((float(row["host_s"]), float(row["tilt_cdeg"]) / 100,
                         float(row["wheel_crad_s"]) / 100 * wheel_scale,
                         float(row["left_mv"]) / 1000,
                         float(row.get("target_crad_s") or 0) / 100 * wheel_scale))
    return rows


def window(rows, start, end):
    return [row for row in rows if start <= row[0] <= end]


# ---- Features ---------------------------------------------------------------

def swing(values):
    """Half the spread between the 5th and 95th percentiles."""
    ordered = sorted(values)
    last = len(ordered) - 1
    return (ordered[int(0.95 * last)] - ordered[int(0.05 * last)]) / 2


def period(times, values, longest=6.0):
    """Period of a roughly periodic signal: the first clear peak of its
    autocorrelation. Returns NaN when there is none."""
    count = len(values)
    if count < 8:
        return math.nan
    step = (times[-1] - times[0]) / (count - 1)
    mean = sum(values) / count
    centred = [value - mean for value in values]
    power = sum(value * value for value in centred)
    if power == 0:
        return math.nan
    lags = min(int(longest / step), count // 2)
    corr = [sum(centred[i] * centred[i + lag] for i in range(count - lag)) / power
            for lag in range(lags)]
    lag = 1
    while lag < lags and corr[lag] > 0:  # skip the peak at zero lag
        lag += 1
    for lag in range(lag + 1, lags - 1):
        if corr[lag] > 0.3 and corr[lag] > corr[lag - 1] and corr[lag] >= corr[lag + 1]:
            return lag * step
    return math.nan


def rocking_features(rows):
    times = [row[0] for row in rows]
    return {
        "rock tilt swing, deg": swing([row[1] for row in rows]),
        "rock wheel swing, rad/s": swing([row[2] for row in rows]),
        "rock drive swing, V": swing([row[3] for row in rows]),
        "rock period, s": period(times, [row[1] for row in rows]),
    }


def tap_features(rows, label):
    """Shape of a tap recovery, measured from its largest tilt excursion."""
    peak_index = max(range(len(rows)), key=lambda i: abs(rows[i][1]))
    peak_time, peak_tilt = rows[peak_index][0], rows[peak_index][1]
    sign = 1.0 if peak_tilt > 0 else -1.0

    before = [row for row in rows[:peak_index + 1] if row[0] >= peak_time - 0.6]
    after = rows[peak_index:]
    crossing = next((row[0] for row in after if row[1] * sign <= 0), math.nan)
    rebound = [row for row in after if crossing <= row[0] <= crossing + 1.5]
    return {
        label + " peak tilt, deg": peak_tilt,
        label + " peak to upright, s": crossing - peak_time,
        label + " overshoot, deg": max((-sign * row[1] for row in rebound), default=math.nan),
        label + " peak wheel speed, rad/s": max(abs(row[2]) for row in before),
        label + " peak drive, V": max(abs(row[3]) for row in before),
    }


def step_features(rows):
    """Response to a forward speed step, over the rows from the command on:
    how far it leans each way, and its peak wheel speed and drive."""
    tilts = [row[1] for row in rows]
    return {
        "step lean forward, deg": max(tilts),
        "step lean back, deg": -min(tilts),
        "step peak wheel speed, rad/s": max(row[2] for row in rows),
        "step peak drive, V": max(abs(row[3]) for row in rows),
    }


def sign_changes(values):
    return sum(1 for a, b in zip(values, values[1:]) if a * b < 0)


def shake_features(rows, length=SHAKE_WINDOW):
    """The strongest stretch of a shake: over the `length` seconds where the
    drive swings most, that swing and how often the drive changes sign."""
    best = None
    for first in range(len(rows)):
        end = rows[first][0] + length
        if end > rows[-1][0]:
            break
        drive = [row[3] for row in rows[first:] if row[0] < end]
        size = swing(drive)
        if best is None or size > best[0]:
            best = (size, sign_changes(drive) / length)
    return {"shake drive swing, V": best[0], "shake sign changes, 1/s": best[1]}


def step_window(rows):
    """The rows from the first nonzero speed target for STEP_SECONDS."""
    onset = next(row[0] for row in rows if row[4] > 0)
    return window(rows, onset, onset + STEP_SECONDS)


def robot_features():
    path, start, end = ROCKING_LOG
    features = rocking_features(window(read_log(os.path.join(ROOT, path)), start, end))
    taps = read_log(os.path.join(ROOT, TAP_LOG))
    for number, (start, end) in enumerate(TAP_WINDOWS, 1):
        features.update(tap_features(window(taps, start, end), "tap %d" % number))
    features.update(step_features(step_window(
        read_log_with_target(os.path.join(ROOT, STEP_LOG)))))
    # Both shake runs, as one: the mean of each feature.
    shakes = [shake_features(read_log(os.path.join(ROOT, path))) for path in SHAKE_LOGS]
    for name in shakes[0]:
        features[name] = sum(shake[name] for shake in shakes) / len(shakes)
    return features


# ---- The motor sweep --------------------------------------------------------
#
# With the wheels in the air, a wheel turning at w on a steady voltage V takes
#     V = k w + R (tau_c + b w) / k
# where tau_c and b are its dry and viscous drag. When the driver drops into
# standby after the last forward step the wheel coasts down freely:
#     J w' = -(tau_c + b w)
# The two together give k, b / J and J R / k^2 but not R itself.

def read_sweep(path, wheel_scale=LOG_SCALE):
    """Rows of a sweep log as (seconds, mode, left V, (left, right) wheel
    angle rad), angles in true units. `wheel_scale` turns the logged angles
    into true units: LOG_SCALE for a log recorded with the old 890-edge count,
    1.0 for one recorded with 576 (since 2026-11-23)."""
    rows = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            rows.append((float(row["host_s"]), int(row["mode"]), float(row["left_mv"]) / 1000,
                         (float(row["left_mrad"]) / 1000 * wheel_scale,
                          float(row["right_mrad"]) / 1000 * wheel_scale)))
    return rows


def sweep_speeds(rows, wheel):
    """{volts: steady speed} for each motor test step, over its second half."""
    steps = {}
    for row in rows:
        if row[1] == 1:
            steps.setdefault(row[2], []).append(row)
    speeds = {}
    for volts, step in steps.items():
        half = step[len(step) // 2:]
        if len(half) >= 2 and half[-1][0] > half[0][0]:
            speeds[volts] = (half[-1][3][wheel] - half[0][3][wheel]) / (half[-1][0] - half[0][0])
    return speeds


def line(points):
    """Least-squares (slope, intercept) of y on x for (x, y) points."""
    count = len(points)
    mean_x = sum(x for x, _ in points) / count
    mean_y = sum(y for _, y in points) / count
    slope = (sum((x - mean_x) * (y - mean_y) for x, y in points)
             / sum((x - mean_x) ** 2 for x, _ in points))
    return slope, mean_y - slope * mean_x


def coast_down(times, angles):
    """Fit w' = -(decel + rate w) to a free wheel slowing down, from its angle.
    Returns (decel rad/s^2, rate 1/s, starting speed rad/s). Only the samples
    while it still turns are used."""
    t0, a0 = times[0], angles[0]
    turning = [(t - t0, a - a0) for t, a in zip(times, angles)]
    while len(turning) > 3 and abs(turning[-1][1] - turning[-2][1]) < 1e-9:
        turning.pop()
    best = None
    for step in range(1, 400):
        rate = step * 0.01
        # angle = w0 f(t) + decel g(t), linear in w0 and decel for this rate
        rows = [((1 - math.exp(-rate * t)) / rate,
                 (1 - math.exp(-rate * t)) / rate ** 2 - t / rate, angle)
                for t, angle in turning]
        sff = sum(f * f for f, _, _ in rows)
        sfg = sum(f * g for f, g, _ in rows)
        sgg = sum(g * g for _, g, _ in rows)
        sfy = sum(f * y for f, _, y in rows)
        sgy = sum(g * y for _, g, y in rows)
        det = sff * sgg - sfg * sfg
        w0 = (sfy * sgg - sgy * sfg) / det
        decel = (sgy * sff - sfy * sfg) / det
        error = sum((w0 * f + decel * g - y) ** 2 for f, g, y in rows)
        if best is None or error < best[0]:
            best = (error, decel, rate, w0)
    return best[1], best[2], best[3]


def motor_constants(rows, wheel):
    """One wheel's constants from a sweep log: a dict with the line (slope and
    intercept, forward), the start voltage bracket, the coast-down, and the
    plant parameters motor_k and motor_tau (`rate` is coast_rate)."""
    speeds = sweep_speeds(rows, wheel)
    moving = sorted(v for v, w in speeds.items() if v > 0 and w > 0.3)
    still = [v for v, w in speeds.items() if 0 < v < moving[0] and abs(w) <= 0.3]
    slope, intercept = line([(w, v) for v, w in speeds.items() if v >= 0.75])

    # The coast-down follows the last forward step: the first stretch of
    # standby after a motor test of 4 V or more.
    start = next(i for i in range(1, len(rows))
                 if rows[i - 1][1] == 1 and rows[i][1] == 0 and rows[i - 1][2] >= 4.0)
    end = next((i for i in range(start, len(rows)) if rows[i][1] != 0), len(rows))
    coast = rows[start - 1:end]
    decel, rate, _ = coast_down([row[0] for row in coast], [row[3][wheel] for row in coast])

    # slope = k (1 + rate tau) and intercept = tau_c R / k = tau decel k,
    # with tau = J R / k^2: solved by iteration.
    motor_k = slope
    for _ in range(20):
        tau = intercept / (decel * motor_k)
        motor_k = slope / (1 + rate * tau)
    return {"slope": slope, "intercept": intercept, "start": (max(still, default=0.0), moving[0]),
            "decel": decel, "rate": rate, "motor_k": motor_k, "motor_tau": tau}


# ---- Simulation -------------------------------------------------------------

def simulate(params, seconds, kick=None, extra=()):
    """Run build/simulate; returns (rows, stayed_up). `extra` are further
    arguments, such as speed commands."""
    if not os.path.exists(SIMULATE):
        sys.exit("build/simulate is missing; run `make simulate` first")
    args = [SIMULATE, "seconds=%g" % seconds]
    args += ["%s=%.9g" % item for item in {**FIXED, **params}.items()]
    if kick is not None:
        args.append("kick=%g:%.9g" % (KICK_TIME, kick))
    args += list(extra)
    out = subprocess.run(args, capture_output=True, text=True, check=True).stdout
    rows, armed = [], True
    for row in csv.DictReader(out.splitlines()):
        armed = row["armed"] == "1"
        rows.append((float(row["host_s"]), float(row["tilt_cdeg"]) / 100,
                     float(row["wheel_crad_s"]) / 100, float(row["left_mv"]) / 1000))
    return rows, armed


def simulated_tap(params, target_peak, label):
    """Features of a simulated tap whose peak tilt matches `target_peak`.

    The kick that gives that peak is found by bisection on its strength; its
    direction is whichever one tips the robot the way the real tap did.
    Returns None if no kick up to 8 rad/s reaches the peak without a fall.
    """
    def peak_for(kick):
        rows, up = simulate(params, KICK_TIME + TAP_SECONDS, kick)
        feats = tap_features(window(rows, KICK_TIME, KICK_TIME + TAP_SECONDS), label)
        return feats, up

    direction = None
    for trial in (1.0, -1.0):
        feats, up = peak_for(trial * 1.5)
        if up and feats[label + " peak tilt, deg"] * target_peak > 0:
            direction = trial
            break
    if direction is None:
        return None

    low, high = 0.0, 8.0
    feats = None
    for _ in range(12):
        middle = (low + high) / 2
        feats, up = peak_for(direction * middle)
        if up and abs(feats[label + " peak tilt, deg"]) < abs(target_peak):
            low = middle
        else:
            high = middle
    feats, up = peak_for(direction * low)
    if not up or abs(abs(feats[label + " peak tilt, deg"]) - abs(target_peak)) > 1.0:
        return None
    return feats


def simulated_features(params, robot):
    """The robot's features as the simulation produces them, or None if the
    simulated robot falls or a tap cannot be matched."""
    rows, up = simulate(params, ROCK_SECONDS)
    if not up:
        return None
    features = rocking_features(window(rows, SETTLE, ROCK_SECONDS))
    for number in range(1, len(TAP_WINDOWS) + 1):
        label = "tap %d" % number
        tap = simulated_tap(params, robot[label + " peak tilt, deg"], label)
        if tap is None:
            return None
        features.update(tap)

    rows, up = simulate(params, KICK_TIME + STEP_SECONDS, extra=(
        "speed=%g:%.9g" % (KICK_TIME, STEP_SPEED), "speed=%g:0" % (KICK_TIME + STEP_HOLD)))
    if not up:
        return None
    features.update(step_features(window(rows, KICK_TIME, KICK_TIME + STEP_SECONDS)))

    # A shake that tips the robot over still counts; its features are
    # measured up to the fall.
    rows, _ = simulate(dict(params, kd_tilt=SHAKE_GAIN), SHAKE_SECONDS)
    features.update(shake_features(window(rows, SETTLE, SHAKE_SECONDS)))
    return features


# ---- Fitting ----------------------------------------------------------------

def cost(sim, robot, ignore=()):
    """Sum of squared relative errors over the features. The tap peaks are
    matched by construction and do not count, nor does any feature whose name
    contains one of the `ignore` strings."""
    if sim is None:
        return FELL
    total = 0.0
    for name, target in robot.items():
        if name.endswith("peak tilt, deg") or any(text in name for text in ignore):
            continue
        value = sim[name]
        if math.isnan(value):
            total += 4.0  # a missing feature counts as a 200 % error
        else:
            total += ((value - target) / target) ** 2
    return total


def to_params(point):
    """Search coordinates are logs of the parameters, clamped to their range."""
    params = {}
    for coordinate, (name, (_, low, high)) in zip(point, SEARCH.items()):
        params[name] = min(max(math.exp(coordinate), low), high)
    return params


def nelder_mead(func, start, step=0.3, iterations=120, tolerance=1e-4):
    """Minimise `func` over a list of floats. Returns (best point, value)."""
    size = len(start)
    simplex = [list(start)] + [[v + (step if i == j else 0.0) for j, v in enumerate(start)]
                               for i in range(size)]
    values = [func(point) for point in simplex]
    for _ in range(iterations):
        order = sorted(range(size + 1), key=lambda i: values[i])
        simplex = [simplex[i] for i in order]
        values = [values[i] for i in order]
        if values[-1] - values[0] < tolerance:
            break
        centre = [sum(point[j] for point in simplex[:-1]) / size for j in range(size)]

        def along(scale):
            return [c + scale * (w - c) for c, w in zip(centre, simplex[-1])]

        reflected = along(-1.0)
        f_reflected = func(reflected)
        if f_reflected < values[0]:
            expanded = along(-2.0)
            f_expanded = func(expanded)
            if f_expanded < f_reflected:
                simplex[-1], values[-1] = expanded, f_expanded
            else:
                simplex[-1], values[-1] = reflected, f_reflected
        elif f_reflected < values[-2]:
            simplex[-1], values[-1] = reflected, f_reflected
        else:
            contracted = along(0.5)
            f_contracted = func(contracted)
            if f_contracted < values[-1]:
                simplex[-1], values[-1] = contracted, f_contracted
            else:  # shrink towards the best point
                simplex = [simplex[0]] + [[b + 0.5 * (v - b) for b, v in zip(simplex[0], point)]
                                          for point in simplex[1:]]
                values = [values[0]] + [func(point) for point in simplex[1:]]
    best = min(range(size + 1), key=lambda i: values[i])
    return simplex[best], values[best]


# ---- Commands ---------------------------------------------------------------

def show(robot, sim=None):
    print("%-34s %10s %10s" % ("feature", "robot", "simulation" if sim else ""))
    for name, target in robot.items():
        print("%-34s %10.2f %10s" % (name, target, "%.2f" % sim[name] if sim else ""))


def apply_settings(items):
    """--set NAME=VALUE: hold a simulation option, taking it out of the search."""
    for item in items:
        name, _, value = item.partition("=")
        if not value:
            sys.exit("--set needs NAME=VALUE, not '%s'" % item)
        SEARCH.pop(name, None)
        FIXED[name] = float(value)


def cmd_features(_args):
    show(robot_features())


def cmd_motor(args):
    if args.log is None:
        if args.edges not in (None, 890):
            sys.exit("%s was recorded with 890 edges per turn; --edges applies with --log" % SWEEP_LOG)
        path, edges = os.path.join(ROOT, SWEEP_LOG), 890
    elif args.edges is None:
        sys.exit("--log needs --edges: 890 for a sweep recorded before 2026-11-23, "
                 "576 for one since (docs/hardware.md#encoder-count)")
    else:
        path, edges = args.log, args.edges
    print("%s, read as recorded with %d edges per turn" % (os.path.relpath(path, ROOT), edges))
    rows = read_sweep(path, EDGES_SCALE[edges])
    wheels = [motor_constants(rows, wheel) for wheel in (0, 1)]
    print("%-38s %8s %8s %8s" % ("", "left", "right", "mean"))

    def line_out(label, key, fmt="%8.3f"):
        values = [wheel[key] for wheel in wheels]
        print("%-38s " % label + " ".join(fmt % v for v in values + [sum(values) / 2]))

    line_out("sweep slope, V per rad/s", "slope")
    line_out("sweep intercept (dry drag), V", "intercept")
    print("%-38s " % "starts between, V" + " ".join(
        "%3.2f-%3.2f" % wheel["start"] for wheel in wheels))
    line_out("coast-down dry decel, rad/s^2", "decel", "%8.2f")
    line_out("coast-down viscous rate (coast_rate), 1/s", "rate")
    print()
    line_out("motor_k, V s/rad", "motor_k", "%8.4f")
    line_out("motor_tau (J R / k^2), s", "motor_tau", "%8.4f")


def cmd_compare(args):
    apply_settings(args.set)
    params = {name: start for name, (start, _, _) in SEARCH.items()}
    for item in args.params:
        name, _, value = item.partition("=")
        if name not in SEARCH:
            sys.exit("unknown parameter '%s'; choose from %s" % (name, ", ".join(SEARCH)))
        params[name] = float(value)
    robot = robot_features()
    sim = simulated_features(params, robot)
    if sim is None:
        sys.exit("the simulated robot fell, or a tap could not be matched")
    show(robot, sim)
    print("cost %.3f" % cost(sim, robot))


def cmd_fit(args):
    apply_settings(args.set)
    robot = robot_features()
    rng = random.Random(args.seed)

    def score(params):
        return cost(simulated_features(params, robot), robot, args.ignore)

    def objective(point):
        return score(to_params(point))

    results = []
    for attempt in range(args.starts):
        # The first search starts at the nominal values; the others from
        # points up to a factor of two away. Starting anywhere in the full
        # ranges mostly lands where the simulated robot falls, and a search
        # cannot find its way out of that.
        start = [math.log(first) for first, _, _ in SEARCH.values()]
        if attempt > 0:
            start = [value + rng.uniform(-math.log(2), math.log(2)) for value in start]
        point, value = nelder_mead(objective, start)
        results.append((value, to_params(point)))
        print("start %d: cost %.3f  %s" % (attempt + 1, value, "  ".join(
            "%s=%.4g" % item for item in results[-1][1].items())), flush=True)

    results.sort(key=lambda result: result[0])
    value, params = results[0]
    print()
    show(robot, simulated_features(params, robot))
    print("\nbest cost %.3f with" % value)
    for name, fitted in params.items():
        print("  %s = %.4g" % (name, fitted))

    # How firmly each parameter is pinned: the cost when it alone is moved.
    print("\ncost with one parameter changed:")
    for name in params:
        moved = []
        for factor in (0.7, 1.4):
            trial = dict(params, **{name: params[name] * factor})
            moved.append("x%.1f -> %.3f" % (factor, score(trial)))
        print("  %-12s %s" % (name, "   ".join(moved)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("features", help="features of the robot's logs").set_defaults(func=cmd_features)
    motor = sub.add_parser("motor", help="motor constants from a voltage sweep")
    motor.add_argument("--log", help="a sweep log; default %s" % SWEEP_LOG)
    motor.add_argument("--edges", type=int, choices=sorted(EDGES_SCALE),
                       help="encoder edges per turn the log was recorded with; "
                            "required with --log, 890 for the default log")
    motor.set_defaults(func=cmd_motor)
    compare = sub.add_parser("compare", help="simulate and compare with the robot")
    compare.add_argument("params", nargs="*", metavar="name=value")
    compare.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                         help="hold a simulation option at a value")
    compare.set_defaults(func=cmd_compare)
    fit = sub.add_parser("fit", help="search for the best-matching parameters")
    fit.add_argument("--starts", type=int, default=4, help="searches from different points")
    fit.add_argument("--seed", type=int, default=1)
    fit.add_argument("--ignore", action="append", default=[], metavar="TEXT",
                     help="leave out features whose name contains TEXT")
    fit.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                     help="hold a simulation option at a value, out of the search")
    fit.set_defaults(func=cmd_fit)
    args = parser.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
