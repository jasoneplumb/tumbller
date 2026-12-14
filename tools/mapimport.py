#!/usr/bin/env python3
"""Turn a local glTF scan into a reviewed room map (docs/perimeter/).

    mapimport.py inspect SOURCE [--review-out FILE] [--svg FILE]
                    [--floor M] [--up-axis A] [--scale S] [--origin X Y]
                    [--room X0 Y0 X1 Y1 | --room-file FILE]
                        floor levels, the proposed outline and obstacle
                        footprints, of one room if --room or --room-file
                        selects it from a whole-floor scan (then also the
                        openings where it cuts through floor); optionally a
                        review file to fill in and a top-down preview
    mapimport.py approve SOURCE REVIEW --out MAP [--svg FILE]
                        the approved map from the filled-in review
    mapimport.py check-scale MAP --span X0 Y0 X1 Y1 TAPE [--span ...]
                        distances in the map against a tape measure, each
                        within max(5 cm, 2%), in at least two directions

SOURCE is a folder with a .gltf and its buffers, a .gltf, a .glb or a ZIP.

A scan of a home, and everything made from it (review, map, preview), is
private: keep those files outside this repository.

Python standard library only.
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import perimeter  # noqa: E402
from perimeter import geometry, preview, roommap  # noqa: E402


def read_selection(args):
    """The room selection polygon from --room or --room-file, or None."""
    if args.room and args.room_file:
        raise perimeter.MapError("give --room or --room-file, not both")
    if args.room:
        return roommap.box(*args.room)
    if args.room_file:
        data = roommap.read_json(args.room_file)
        if isinstance(data, dict):
            data = data.get("room_selection_xy_m")
        if data is None:
            raise perimeter.MapError("%s holds no room polygon" % args.room_file)
        return roommap.room_selection(data)
    return None


def review_template(room, shell, holes, selection=None, openings=(), band=None):
    """A review for `approve`, filled with the proposals. The empty fields are
    the operator's to give, and approval fails until they are."""
    return {
        "_proposed_holes_xy_m": holes,
        "_proposed_doorways_xy_m": [list(opening) for opening in openings],
        "room_selection_xy_m": selection,
        "map_id": None,
        "up_axis": room.frame.up_axis,
        "scale": room.frame.scale,
        "origin_xy_m": room.frame.origin_xy,
        "up_axis_confirmed": False,
        "floor_elevation_m": round(room.floor_elevation, 4),
        "floor_fit": "plane" if room.floor_fitted else "level",
        "height_band_m": list(band or perimeter.scan.default_band(room)),
        "room_shell_xy_m": shell,
        "closed_doorways_xy_m": [],
        "added_obstacles_xy_m": [],
        "dismissed_footprints_xy_m": [],
        "exclusions_xy_m": [],
        "start_xy_m": None,
        "start_yaw_ccw_rad": None,
        "measurements": [],
    }


def write_text(path, text):
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(text)


def cmd_inspect(args, out):
    scene = perimeter.load_scene(args.source)
    frame = perimeter.Frame(args.up_axis, args.scale, tuple(args.origin))
    room = perimeter.survey(scene, frame, args.floor)
    selection = read_selection(args)
    shell, holes = perimeter.outline(room.floor, selection)
    openings = (perimeter.openings(room.floor, selection, args.min_opening)
                if selection else [])
    band = tuple(args.band) if args.band else perimeter.scan.default_band(room)
    if not 0 <= band[0] < band[1]:
        raise perimeter.MapError("--band must rise from 0 or more: LOW below HIGH")
    boxes = perimeter.footprints(room, shell, band)
    for warning in scene.warnings:
        out.write("warning: %s\n" % warning)
    out.write("meshes: %s\n" % ", ".join(
        "%s (%d triangles)" % (part.name, len(part.triangles)) for part in scene.parts))
    # A noisy or tilted floor spans several levels: mark each one that holds
    # part of the floor itself. A separate surface at the same height shares a
    # level with the floor, so the mark says where the floor is, not that the
    # whole level is floor.
    for index, level in enumerate(room.levels):
        out.write("level %.3f m: %.2f m2%s\n"
                  % (level.elevation, level.area,
                     "  <- floor" if index in room.floor_levels else ""))
    out.write("floor: %.3f m, height spread %.1f mm, tilt %.2f deg, support tolerance %.1f mm\n"
              % (room.floor_elevation, room.floor_spread * 1000, room.floor_tilt_deg,
                 room.floor_tolerance * 1000))
    if room.tolerance_limited:
        out.write("warning: the floor's spread wants more than the %.0f mm limit; "
                  "parts of the floor may be left out, so check the preview\n"
                  % (perimeter.scan.FLOOR_TOLERANCE_MAX_M * 1000))
    out.write("height band: %g to %g m above the floor (the floor's own triangles are never "
              "obstacles)\n" % band)
    if not args.band and band[0] > perimeter.scan.HEIGHT_BAND_M[0]:
        out.write("note: the band starts at the floor's support tolerance, above the usual "
                  "%g m, so geometry lower than %g m above the floor is not reported as an "
                  "obstacle; add low or thin things by hand, or leave them to live sensing "
                  "(set --band LOW HIGH to change this)\n"
                  % (perimeter.scan.HEIGHT_BAND_M[0], band[0]))
    out.write("proposed shell: %s\n" % json.dumps(shell))
    out.write("holes in the floor: %d\n" % len(holes))
    if selection:
        out.write("room selection: %s\n" % json.dumps(selection))
    for opening in openings:
        out.write("opening through floor: %s\n" % json.dumps(opening))
    for box in boxes:
        out.write("obstacle footprint: %s\n" % json.dumps(box))
    if args.review_out:
        write_text(args.review_out, json.dumps(
            review_template(room, shell, holes, selection, openings, band), indent=2) + "\n")
    if args.svg:
        write_text(args.svg, preview.svg(room, shell, boxes, selection=selection,
                                         openings=openings))


def cmd_approve(args, out):
    scene = perimeter.load_scene(args.source)
    review = roommap.read_json(args.review)
    room_map = perimeter.approve(scene, review)
    perimeter.save_map(room_map, args.out)
    if args.svg:
        room = perimeter.survey(scene, roommap.frame_of(review), review.get("floor_elevation_m"),
                                roommap.floor_fitted(review))
        write_text(args.svg, preview.svg(
            room, room_map.shell, room_map.obstacles, room_map.exclusions,
            room_map.doorways, room_map.start_xy, room_map.start_yaw_ccw,
            selection=room_map.checks.get("room_selection_xy_m")))
    out.write("approved %s: %d obstacles, %d exclusions, %d doorways\n"
              % (room_map.map_id, len(room_map.obstacles), len(room_map.exclusions),
                 len(room_map.doorways)))


def cmd_check_scale(args, out):
    shell = perimeter.load_map(args.map).shell
    check = perimeter.check_scale(
        perimeter.Span((x0, y0), (x1, y1), tape) for x0, y0, x1, y1, tape in args.span)
    for span in check.spans:
        for end in (span.start, span.end):
            if not geometry.contains(shell, end, roommap.DOORWAY_TOLERANCE_M):
                raise perimeter.MapError("span end (%g, %g) is outside the map's shell" % end)
    for span in check.spans:
        out.write("map %.3f m, tape %.3f m, error %.3f m, limit %.3f m: %s\n"
                  % (span.map_m, span.tape_m, span.error_m, span.limit_m,
                     "OK" if span.ok else "FAIL"))
    if not check.crossed:
        out.write("need two spans that are not collinear or parallel\n")
    out.write("scale check: %s\n" % ("OK" if check.ok else "FAIL"))
    return 0 if check.ok else 1


def main(argv=None, out=None):
    out = out or sys.stdout
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)

    sub = commands.add_parser("inspect", help="levels, proposed outline and footprints")
    sub.add_argument("source")
    sub.add_argument("--review-out", help="write a review file to fill in")
    sub.add_argument("--svg", help="write a top-down preview")
    sub.add_argument("--floor", type=float, help="floor elevation, m (default: chosen)")
    sub.add_argument("--up-axis", default="+y", help="+y (glTF), -y, +z or -z; "
                     "write it as --up-axis=-y")
    sub.add_argument("--scale", type=float, default=1.0, help="scale correction")
    sub.add_argument("--origin", type=float, nargs=2, default=[0.0, 0.0],
                     metavar=("X", "Y"), help="map point to make the origin")
    sub.add_argument("--room", type=float, nargs=4, metavar=("X0", "Y0", "X1", "Y1"),
                     help="take the room from the scan: a box in map coordinates "
                     "(after --up-axis, --scale and --origin)")
    sub.add_argument("--room-file", help="the room as a polygon: a JSON list of [x, y], "
                     "or an object with it as room_selection_xy_m")
    sub.add_argument("--band", type=float, nargs=2, metavar=("LOW", "HIGH"),
                     help="the obstacle height band, metres above the floor (default: "
                     "%g to %g, with LOW raised to the floor's support tolerance when a noisy "
                     "floor widened it past its 3 cm minimum)" % perimeter.scan.HEIGHT_BAND_M)
    sub.add_argument("--min-opening", type=float, default=perimeter.scan.OPENING_MIN_M,
                     metavar="M", help="with a room selection, drop openings through floor "
                     "shorter than this, metres (default %(default)g)")
    sub.set_defaults(func=cmd_inspect)

    sub = commands.add_parser("approve", help="the map from a filled-in review")
    sub.add_argument("source")
    sub.add_argument("review")
    sub.add_argument("--out", required=True, help="the map to write")
    sub.add_argument("--svg", help="write a top-down preview")
    sub.set_defaults(func=cmd_approve)

    sub = commands.add_parser("check-scale", help="map distances against a tape measure")
    sub.add_argument("map")
    sub.add_argument("--span", type=float, nargs=5, action="append", required=True,
                     metavar=("X0", "Y0", "X1", "Y1", "TAPE"))
    sub.set_defaults(func=cmd_check_scale)

    args = parser.parse_args(argv)
    try:
        return args.func(args, out) or 0
    except (perimeter.GltfError, perimeter.SurveyError, perimeter.MapError, OSError) as error:
        print("mapimport.py: %s" % error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
