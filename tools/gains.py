#!/usr/bin/env python3
"""Choose the balance gains on the identified plant, by simulation.

    gains.py score [name=value ...]
                        score a gain set (the firmware's defaults, with any
                        changed) on each plant variant, scenario by scenario
    gains.py design [--starts N] [--seed S]
                        search for the gain set with the lowest score

With --phone, either runs on the plant with a phone on top (PHONE_VARIANTS),
scored against the REFERENCE gains on the unloaded one: how the firmware's
defaults were designed (`gains.py design --phone`).

The gains are the tilt, tilt rate, speed and speed integral gains of the PID
controller (core/ctrl_pid.c), in true wheel units; the yaw loop is left as it
is. A gain set is run through the same scenarios on several variants of the
plant: the identified one (sim/plant.h's defaults) and ones with the least
certain parameters moved, so that the gains do not depend on the fit being
exact. The scenarios:

  - standing hands-off: the size of the steady rocking, and how often the
    drive changes sign, which is how the model shows the shake;
  - a tap of TAP_KICK rad/s: the peak tilt, the time to settle, the drive;
  - a 0.46 m/s speed step for 2 s, as on the robot: the drive it takes (the
    robot runs at a 6 V limit) and how far the speed overshoots the command;
  - 0.3 m/s held for 8 s: the speed must settle within TRACK_TOLERANCE of it,
    as sim/test_balance.c's tracks_speed requires.

Each variant's score is a weighted sum of those terms, each relative to what
the REFERENCE gains give on the same variant, so those gains score the sum of
the weights on every one. A gain set's score is its worst variant's. It costs
FAIL if on any variant it falls, does not hold the speed, or shakes more than
the REFERENCE gains do there (by SHAKE_MARGIN): those gains are known to be
steady on the unloaded robot, and the model's shake is too small to judge by
anything but its rate. The firmware's defaults (DEFAULT) were designed for
the robot with a phone on top, and fail that shake limit on this unloaded
plant.

Needs build/simulate (run `make simulate`). Python standard library only.
"""

import argparse
import math
import os
import random
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fit  # noqa: E402

# The benchmark: the gains the unloaded robot ran until #21, in true units.
# Scores are relative to these, and the search starts from them.
REFERENCE = {"kp_tilt": 27.0, "kd_tilt": 1.5, "kp_vel": 0.9 / 1.545, "ki_vel": 0.4 / 1.545}
# The firmware's defaults (core/ctrl_pid.c), designed for the robot with a
# phone on top (#11, #21); what `score` starts from.
DEFAULT = {"kp_tilt": 42.319, "kd_tilt": 1.184, "kp_vel": 0.636, "ki_vel": 0.267}
# The ranges searched.
RANGES = {"kp_tilt": (10.0, 45.0), "kd_tilt": (0.5, 3.0), "kp_vel": (0.1, 2.0),
          "ki_vel": (0.02, 1.5)}

# The identified plant, then the same with the parameters the fit pins least
# firmly scaled: the winding resistance (only the shake sees it), the gear
# play, the loop delay (one more control period), and the centre of mass.
# Names are build/simulate's.
VARIANTS = {
    "identified": {},
    "resistance x0.7": {"motor_r": 0.7},  # the fits put it at 5.3 to 9.2 ohm
    "resistance x1.4": {"motor_r": 1.4},
    "play x2": {"backlash": 2.0},
    "delay +5 ms": {"delay_steps": None},
    "centre of mass x1.3": {"l_com": 1.3},
}

# The phone on top: the centre's height above the axle fitted to the loaded
# and unloaded holds (sim/plant.h's PHONE_HEIGHT), m. Its variants are the
# unloaded ones with the phone added, the centre of mass's replaced by the
# phone 1 cm higher and 2 cm lower (phone_h moves by that many metres).
PHONE_HEIGHT = 0.24
PHONE_VARIANTS = dict(
    [item for item in VARIANTS.items() if item[0] != "centre of mass x1.3"],
    **{"phone 1 cm higher": {"phone_h": 0.01}, "phone 2 cm lower": {"phone_h": -0.02}})

V_MAX = 6.0        # the robot's motor limit, V
TAP_KICK = 1.2     # rad/s; about a 10 degree tap on the robot's gains
SETTLE_BAND = 3.0  # deg; wider than the steady rocking
# Sign changes of the drive per second standing still, at the logs' 50 Hz.
# On the identified plant the robot's gains give 2.5, and 3.5 with the tilt
# rate gain at 1.8; at 3.0, where the robot shook, 9.4. A gain set may go
# this far above the robot's gains on each variant.
SHAKE_MARGIN = 1.0
TRACK_SPEED = 0.3       # m/s
TRACK_TOLERANCE = 0.02  # m/s, mean over the last 2 s of 8
FAIL = 1.0e3

# Each term of the score: (name, column heading, weight). The speed step's
# drive weighs most: it is the margin to the 6 V limit, and the robot has
# fallen for the lack of it. The shake rate is a limit, not scored.
TERMS = (
    ("shake rate, 1/s", "shake /s", 0.0),
    ("rock tilt swing, deg", "rock deg", 1.0),
    ("tap peak tilt, deg", "tap deg", 1.0),
    ("tap settle, s", "settle s", 1.0),
    ("tap peak drive, V", "tap V", 0.5),
    ("step peak drive, V", "step V", 2.0),
    ("step speed overshoot, m/s", "over m/s", 1.0),
)
WEIGHTS = {name: weight for name, _, weight in TERMS}
# The smallest reference each term is divided by: the robot's gains can give
# zero overshoot or settle at once on some variant.
FLOORS = {
    "rock tilt swing, deg": 0.1,
    "tap peak tilt, deg": 0.5,
    "tap settle, s": 0.05,
    "tap peak drive, V": 0.1,
    "step peak drive, V": 0.1,
    "step speed overshoot, m/s": 0.01,
}


def defaults():
    """build/simulate's default for each option: the identified plant."""
    if not os.path.exists(fit.SIMULATE):
        sys.exit("build/simulate is missing; run `make simulate` first")
    out = subprocess.run([fit.SIMULATE, "defaults"], capture_output=True, text=True,
                         check=True).stdout
    return {name: float(value) for name, _, value in
            (line.partition("=") for line in out.split())}


def variant_params(change, base):
    """The options that make a variant: each named one scaled by its factor,
    except the delay, which is one control period longer, and the phone's
    height, which moves by the metres given. A loaded base's phone height is
    always passed, so its variants stay loaded."""
    params = {"phone_h": base["phone_h"]} if base.get("phone_h") else {}
    for name, factor in change.items():
        if name == "delay_steps":
            params[name] = base[name] + 1
        elif name == "phone_h":
            params[name] = base.get("phone_h", 0.0) + factor
        else:
            params[name] = base[name] * factor
    return params


def plant(phone):
    """(base options, variants) for the unloaded plant, or with the phone."""
    base = defaults()
    if phone:
        return dict(base, phone_h=PHONE_HEIGHT), PHONE_VARIANTS
    return base, VARIANTS


def reference_for(references, label):
    """The REFERENCE gains' terms to score a variant against: those on the
    unloaded variant of that name, or on the identified plant for a phone
    variant, which has no unloaded one."""
    return references.get(label, references["identified"])


def scenarios(gains, plant, r_wheel):
    """The terms of the score for one gain set on one plant variant, or None
    if it falls or does not hold a speed."""
    params = dict(plant, **gains, v_max=V_MAX)
    rows, up = fit.simulate(params, 30.0)
    if not up:
        return None
    rest = fit.window(rows, 10.0, 30.0)
    terms = {
        "shake rate, 1/s": fit.sign_changes([row[3] for row in rest]) / (rest[-1][0] - rest[0][0]),
        "rock tilt swing, deg": fit.swing([row[1] for row in rest]),
    }

    rows, up = fit.simulate(params, fit.KICK_TIME + 4.0, kick=TAP_KICK)
    if not up:
        return None
    tap = fit.window(rows, fit.KICK_TIME, fit.KICK_TIME + 4.0)
    outside = [row[0] for row in tap if abs(row[1]) > SETTLE_BAND]
    terms["tap peak tilt, deg"] = max(abs(row[1]) for row in tap)
    terms["tap settle, s"] = (outside[-1] if outside else fit.KICK_TIME) - fit.KICK_TIME
    terms["tap peak drive, V"] = max(abs(row[3]) for row in tap)

    rows, up = fit.simulate(params, fit.KICK_TIME + fit.STEP_SECONDS, extra=(
        "speed=%g:%.9g" % (fit.KICK_TIME, fit.STEP_SPEED),
        "speed=%g:0" % (fit.KICK_TIME + fit.STEP_HOLD)))
    if not up:
        return None
    step = fit.window(rows, fit.KICK_TIME, fit.KICK_TIME + fit.STEP_SECONDS)
    terms["step peak drive, V"] = max(abs(row[3]) for row in step)
    peak_speed = max(row[2] for row in step) * r_wheel
    terms["step speed overshoot, m/s"] = max(0.0, peak_speed - fit.STEP_SPEED)

    rows, up = fit.simulate(params, fit.KICK_TIME + 8.0, extra=(
        "speed=%g:%.9g" % (fit.KICK_TIME, TRACK_SPEED),))
    held = [row[2] * r_wheel for row in fit.window(rows, fit.KICK_TIME + 6.0, fit.KICK_TIME + 8.0)]
    if not up or abs(sum(held) / len(held) - TRACK_SPEED) > TRACK_TOLERANCE:
        return None
    return terms


def variant_score(terms, reference):
    """A variant's score, or FAIL; `reference` is the robot's gains' terms on
    the same variant."""
    if terms is None or terms["shake rate, 1/s"] > reference["shake rate, 1/s"] + SHAKE_MARGIN:
        return FAIL
    return sum(WEIGHTS[name] * terms[name] / max(reference[name], FLOORS[name])
               for name in WEIGHTS if WEIGHTS[name] > 0)


def evaluate(gains, references, base, variants):
    """(score, {variant: terms or None}) for a gain set over all variants:
    the worst variant's score, so a set must do well on all of them."""
    results, worst = {}, 0.0
    for label, change in variants.items():
        terms = scenarios(gains, variant_params(change, base), base["r_wheel"])
        results[label] = terms
        worst = max(worst, variant_score(terms, reference_for(references, label)))
    return worst, results


def reference_terms():
    """The REFERENCE gains' terms on each unloaded variant."""
    base = defaults()
    references = {}
    for label, change in VARIANTS.items():
        terms = scenarios(REFERENCE, variant_params(change, base), base["r_wheel"])
        if terms is None:
            sys.exit("the reference gains fail on the '%s' plant" % label)
        references[label] = terms
    return references


def to_gains(point):
    gains = {}
    for coordinate, (name, (low, high)) in zip(point, RANGES.items()):
        gains[name] = min(max(math.exp(coordinate), low), high)
    return gains


def show(gains, results, references):
    print("gains: " + "  ".join("%s=%.3f" % item for item in gains.items()))
    print("%-22s" % "variant" + "".join("%10s" % heading for _, heading, _ in TERMS)
          + "%8s" % "score")
    for label, terms in results.items():
        if terms is None:
            print("%-22s  falls or does not hold its speed" % label)
            continue
        print("%-22s" % label + "".join("%10.2f" % terms[name] for name, _, _ in TERMS)
              + "%8.2f" % variant_score(terms, reference_for(references, label)))


def cmd_score(args):
    gains = dict(DEFAULT)
    for item in args.gains:
        name, _, value = item.partition("=")
        if name not in RANGES:
            sys.exit("unknown gain '%s'; choose from %s" % (name, ", ".join(RANGES)))
        gains[name] = float(value)
    base, variants = plant(args.phone)
    references = reference_terms()
    worst, results = evaluate(gains, references, base, variants)
    show(gains, results, references)
    print("score (worst variant) %.3f" % worst)


def cmd_design(args):
    base, variants = plant(args.phone)
    references = reference_terms()
    rng = random.Random(args.seed)
    best = None
    for attempt in range(args.starts):
        start = [math.log(REFERENCE[name]) for name in RANGES]
        if attempt > 0:
            start = [value + rng.uniform(-math.log(2), math.log(2)) for value in start]
        point, value = fit.nelder_mead(
            lambda p: evaluate(to_gains(p), references, base, variants)[0], start, step=0.25)
        gains = to_gains(point)
        print("start %d: score %.3f  %s" % (attempt + 1, value, "  ".join(
            "%s=%.3f" % item for item in gains.items())), flush=True)
        if best is None or value < best[0]:
            best = (value, gains)
    print()
    print("the reference gains:")
    show(REFERENCE, evaluate(REFERENCE, references, base, variants)[1], references)
    print("\nthe best found:")
    show(best[1], evaluate(best[1], references, base, variants)[1], references)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="action", required=True)
    score = sub.add_parser("score", help="score a gain set on each plant variant")
    score.add_argument("gains", nargs="*", metavar="name=value")
    score.add_argument("--phone", action="store_true", help="with a phone on top")
    score.set_defaults(func=cmd_score)
    design = sub.add_parser("design", help="search for the best gain set")
    design.add_argument("--starts", type=int, default=3)
    design.add_argument("--seed", type=int, default=1)
    design.add_argument("--phone", action="store_true", help="with a phone on top")
    design.set_defaults(func=cmd_design)
    args = parser.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
