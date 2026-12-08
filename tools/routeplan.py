#!/usr/bin/env python3
"""Plan the perimeter loop on an approved room map (docs/perimeter/).

    routeplan.py MAP --footprint-radius M --error-allowance M
                     [--standoff M] [--start-run M]
                     [--out ROUTE] [--svg FILE] [--accept-bypass]

The route holds both travel directions. A loop that leaves wall unfollowed is
reported and drawn, but written only with --accept-bypass, after looking at the
preview (exit status 2 without it).

The footprint radius and error allowance are measured on the loaded robot.

A map of a home, and the route and preview made from it, are private: keep
them outside this repository.

Python standard library only.
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import perimeter  # noqa: E402
from perimeter import preview  # noqa: E402


def report(route, out):
    out.write("loop: %.3f m, %d segments, stop and turn at each corner\n"
              % (route.length_m, len(route.segments)))
    out.write("axle-to-wall offset: requested %.3f m, effective %.3f m\n"
              % (route.clearance.offset_m, route.min_wall_m))
    out.write("wall reached: %.2f of %.2f m\n" % (route.wall_covered_m, route.wall_m))
    for bypass in route.bypasses:
        out.write("bypass round %s: wall from (%.2f, %.2f) to (%.2f, %.2f), %.2f m of "
                  "the loop skipped, %.2f m driven instead\n"
                  % ((", ".join(bypass.causes),) + bypass.wall_from + bypass.wall_to
                     + (bypass.skipped_m, bypass.detour_m)))
    for gap in route.uncovered:
        out.write("not covered: %.2f m of wall from (%.2f, %.2f) to (%.2f, %.2f)\n"
                  % ((gap.length_m,) + gap.wall_from + gap.wall_to))


def main(argv=None, out=None):
    out = out or sys.stdout
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("map")
    parser.add_argument("--footprint-radius", type=float, required=True,
                        help="circle about the axle midpoint holding the robot, m")
    parser.add_argument("--error-allowance", type=float, required=True,
                        help="map, pose, tracking and stopping error, m")
    parser.add_argument("--standoff", type=float, default=perimeter.STANDOFF_M,
                        help="extra gap, m (default: %(default)s)")
    parser.add_argument("--start-run", type=float, default=perimeter.START_RUN_M,
                        help="straight loop needed each side of the start, m "
                        "(default: %(default)s)")
    parser.add_argument("--out", help="the route to write")
    parser.add_argument("--svg", help="write a top-down preview")
    parser.add_argument("--accept-bypass", action="store_true",
                        help="write a route that leaves wall unfollowed")
    args = parser.parse_args(argv)
    try:
        room_map = perimeter.load_map(args.map)
        clearance = perimeter.Clearance(args.footprint_radius, args.error_allowance,
                                        args.standoff)
        route = perimeter.plan_route(room_map, clearance, args.start_run)
        report(route, out)
        if args.svg:
            with open(args.svg, "w", encoding="utf-8") as handle:
                handle.write(preview.route_svg(room_map, route))
        if route.needs_review and not args.accept_bypass:
            out.write("not written: review the preview, then use --accept-bypass\n")
            return 2
        if args.out:
            with open(args.out, "w", encoding="utf-8") as handle:
                json.dump(route.to_dict(), handle, indent=2)
                handle.write("\n")
    except (perimeter.MapError, perimeter.RouteError, OSError) as error:
        print("routeplan.py: %s" % error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
