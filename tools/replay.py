#!/usr/bin/env python3
"""Replay one lap in 2D with things in the way that the map does not have
(docs/perimeter/). No robot and no phone: it shows what the planning rules do.

    replay.py SCENARIO [--direction ccw|cw] [--scenarios FILE]
                       [--max-looks N] [--svg FILE] [--json FILE]

SCENARIO is a name in the scenario file, by default the synthetic ones in
docs/perimeter/fixtures/replay-scenarios.json. The file names its map and the
footprint radius and error allowance to assume.

Exit status: 0 the lap completed, 2 the robot stayed stopped, 1 error.

A map of a home, and anything made from it, is private: keep it outside this
repository.

Python standard library only.
"""

import argparse
import json
import os
import sys

TOOLS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOLS)

import perimeter  # noqa: E402
from perimeter import preview, replay  # noqa: E402

SCENARIOS = os.path.join(TOOLS, os.pardir, "docs", "perimeter", "fixtures",
                         "replay-scenarios.json")


class ScenarioError(Exception):
    pass


def load_scenario(path, name):
    """(room map, counterclockwise route, obstacles, unseen areas)."""
    try:
        with open(path, encoding="utf-8") as handle:
            data = json.load(handle)
        scenario = data["scenarios"].get(name)
        if scenario is None:
            raise ScenarioError("no scenario %r; there are: %s"
                                % (name, ", ".join(data["scenarios"])))
        room_map = perimeter.load_map(os.path.join(os.path.dirname(path), data["map"]))
        clearance = perimeter.Clearance(data["footprint_radius_m"],
                                        data["error_allowance_m"])
        shapes = [[[(float(x), float(y)) for x, y in polygon]
                   for polygon in scenario.get(key, [])]
                  for key in ("obstacles_xy_m", "unseen_xy_m")]
    except (KeyError, TypeError, ValueError, AttributeError) as error:
        raise ScenarioError("%s is not a scenario file: %r" % (path, error))
    return (room_map, perimeter.plan_route(room_map, clearance)) + tuple(shapes)


def report(result, out):
    for time_s, text in result.events:
        out.write("%7.1f s  %s\n" % (time_s, text))
    out.write("%s %s: %s\n" % (result.direction, result.outcome,
                               result.cause or "one lap"))
    out.write("progress: %.2f of %.2f m, %.2f m of it bypassed\n"
              % (result.arc_m, result.length_m, result.bypassed_m))
    out.write("wall reached: %.2f of %.2f m\n" % (result.wall_covered_m, result.wall_m))
    out.write("closest the axle came to anything: %.3f m\n" % result.min_clearance_m)


def main(argv=None, out=None):
    out = out or sys.stdout
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("scenario")
    parser.add_argument("--direction", choices=("ccw", "cw"), default="ccw")
    parser.add_argument("--scenarios", default=SCENARIOS, help="the scenario file")
    parser.add_argument("--max-looks", type=int, default=replay.Settings().max_looks,
                        help="moves toward a hidden way round (default: %(default)s)")
    parser.add_argument("--svg", help="write a top-down trace")
    parser.add_argument("--json", help="write the trace and the report")
    args = parser.parse_args(argv)
    try:
        room_map, route, obstacles, unseen = load_scenario(args.scenarios, args.scenario)
        route = route.toward(args.direction)
        result = replay.run(room_map, route, obstacles, unseen,
                            replay.Settings(max_looks=args.max_looks))
        report(result, out)
        if args.svg:
            with open(args.svg, "w", encoding="utf-8") as handle:
                handle.write(preview.replay_svg(room_map, route, result, obstacles, unseen))
        if args.json:
            with open(args.json, "w", encoding="utf-8") as handle:
                json.dump(dict(result.to_dict(), scenario=args.scenario), handle)
                handle.write("\n")
    except (ScenarioError, perimeter.MapError, perimeter.RouteError, OSError) as error:
        print("replay.py: %s" % error, file=sys.stderr)
        return 1
    return 0 if result.outcome == replay.COMPLETE else 2


if __name__ == "__main__":
    sys.exit(main())
