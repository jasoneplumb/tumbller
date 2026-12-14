"""The approved room map: its JSON form, the scale check, and approval of a
scene against the operator's review.

`load_map` also reads docs/perimeter/fixtures/single-room-map.json, so the
route planner can be built and tested on either.
"""

import json
import math
from dataclasses import dataclass, field

from . import geometry, scan

MAP_VERSION = 1
MAP_FRAME = "Right-handed XY plane in meters, Z up, yaw counterclockwise from +X"
SCALE_LIMIT_M = 0.05
SCALE_LIMIT_SHARE = 0.02
SPAN_ANGLE_DEG = 30.0  # two checked spans must differ in direction by this
DOORWAY_TOLERANCE_M = 0.05  # also how far outside the shell a span may end

REVIEW_KEYS = (
    "map_id", "up_axis", "scale", "origin_xy_m", "up_axis_confirmed",
    "floor_elevation_m", "room_shell_xy_m", "confirmed_floor_xy_m",
    "closed_doorways_xy_m", "added_obstacles_xy_m", "dismissed_footprints_xy_m",
    "exclusions_xy_m", "start_xy_m", "start_yaw_ccw_rad", "measurements",
    "height_band_m", "wall_margin_m", "room_selection_xy_m", "floor_fit")
FLOOR_FITS = ("plane", "level")  # how `inspect` found the floor; a review without it is "level"


class MapError(Exception):
    """A map or a review that cannot be accepted."""


@dataclass
class RoomMap:
    """Reviewed geometry. Points are (x, y) tuples in metres."""
    map_id: str
    shell: list
    floor: list  # confirmed floor
    doorways: list  # [(a, b)] virtual closures, each along the shell
    obstacles: list  # static obstacle polygons
    exclusions: list
    start_xy: tuple
    start_yaw_ccw: float
    floor_elevation: float = 0.0
    source_sha256: str = None  # None for a hand-written map
    checks: dict = field(default_factory=dict)  # scale and up-axis check
    transform: list = None  # 4x4 from glTF world to the map

    @property
    def start_yaw_cw(self):
        return _wrap(self.start_yaw_ccw + math.pi)

    def to_dict(self):
        data = {"map_version": MAP_VERSION, "map_id": self.map_id, "map_frame": MAP_FRAME}
        if self.source_sha256:
            data["source_sha256"] = self.source_sha256
        if self.transform:
            data["source_to_map"] = self.transform
        if self.checks:
            data["checks"] = self.checks
        data.update({
            "floor_elevation_m": self.floor_elevation,
            "room_shell_xy_m": self.shell,
            "confirmed_floor_xy_m": self.floor,
        })
        if len(self.doorways) == 1:
            data["closed_doorway_xy_m"] = self.doorways[0]
        else:
            data["closed_doorways_xy_m"] = self.doorways
        data.update({
            "static_obstacles_xy_m": self.obstacles,
            "exclusions_xy_m": self.exclusions,
            "start_xy_m": self.start_xy,
            "start_yaw_ccw_rad": self.start_yaw_ccw,
            "start_yaw_cw_rad": self.start_yaw_cw,
        })
        return data


def _wrap(angle):
    """In (-pi, pi]."""
    angle = math.remainder(angle, 2 * math.pi)
    return math.pi if angle <= -math.pi else angle


# --- Reading values ---------------------------------------------------------

def _number(value, what):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise MapError("%s must be a number, not %r" % (what, value))
    return float(value)


def _point(value, what):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise MapError("%s must be [x, y], not %r" % (what, value))
    return (_number(value[0], what), _number(value[1], what))


def _list(value, what):
    if not isinstance(value, (list, tuple)):
        raise MapError("%s must be a list, not %r" % (what, value))
    return value


def _polygon(value, what):
    polygon = geometry.normalise([_point(p, what) for p in _list(value, what)])
    if not geometry.is_simple(polygon):
        raise MapError("%s is not a simple polygon with an area" % what)
    return polygon


def _polygons(value, what):
    return [_polygon(p, "%s[%d]" % (what, i)) for i, p in enumerate(_list(value, what))]


def box(x0, y0, x1, y1):
    """The rectangle with these opposite corners, as a selection polygon."""
    low, high = (min(x0, x1), min(y0, y1)), (max(x0, x1), max(y0, y1))
    if low[0] == high[0] or low[1] == high[1]:
        raise MapError("a room selection box needs an area")
    return geometry.normalise([low, (high[0], low[1]), high, (low[0], high[1])])


def room_selection(value):
    """The room selection polygon from its JSON form (None for none)."""
    if value is None:
        return None
    return _polygon(value, "room_selection_xy_m")


def _segment(value, what):
    ends = _list(value, what)
    if len(ends) != 2:
        raise MapError("%s must be two points" % what)
    a, b = (geometry.point(_point(p, what)) for p in ends)
    if a == b:
        raise MapError("%s has no length" % what)
    return [a, b]


def _required(data, key):
    if data.get(key) is None:
        raise MapError("%s is missing" % key)
    return data[key]


def map_from_dict(data):
    """A `RoomMap` from the JSON form. Keys it does not use are ignored."""
    if not isinstance(data, dict):
        raise MapError("a map is a JSON object")
    version = data.get("map_version", data.get("fixture_version"))
    if version != MAP_VERSION:
        raise MapError("map version %r; only %d is read" % (version, MAP_VERSION))
    doorways = data.get("closed_doorways_xy_m")
    if doorways is None:
        single = data.get("closed_doorway_xy_m")
        doorways = [] if single is None else [single]
    return RoomMap(
        map_id=str(_required(data, "map_id")),
        shell=_polygon(_required(data, "room_shell_xy_m"), "room_shell_xy_m"),
        floor=_polygon(_required(data, "confirmed_floor_xy_m"), "confirmed_floor_xy_m"),
        doorways=[_segment(d, "doorway") for d in _list(doorways, "closed_doorways_xy_m")],
        obstacles=_polygons(_required(data, "static_obstacles_xy_m"), "static_obstacles_xy_m"),
        exclusions=_polygons(data.get("exclusions_xy_m", []), "exclusions_xy_m"),
        start_xy=_point(_required(data, "start_xy_m"), "start_xy_m"),
        start_yaw_ccw=_number(_required(data, "start_yaw_ccw_rad"), "start_yaw_ccw_rad"),
        floor_elevation=_number(_required(data, "floor_elevation_m"), "floor_elevation_m"),
        source_sha256=data.get("source_sha256"),
        checks=data.get("checks", {}),
        transform=data.get("source_to_map"))


def read_json(path):
    try:
        with open(path, encoding="utf-8") as handle:
            return json.load(handle)
    except (UnicodeDecodeError, ValueError) as error:
        raise MapError("%s: not JSON: %s" % (path, error))


def load_map(path):
    return map_from_dict(read_json(path))


def save_map(room_map, path):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(room_map.to_dict(), handle, indent=2)
        handle.write("\n")


# --- Scale check ------------------------------------------------------------

@dataclass(frozen=True)
class Span:
    """A distance picked in the map and the same one by tape measure."""
    start: tuple
    end: tuple
    tape_m: float

    @property
    def map_m(self):
        return math.dist(self.start, self.end)

    @property
    def error_m(self):
        return abs(self.map_m - self.tape_m)

    @property
    def limit_m(self):
        return max(SCALE_LIMIT_M, SCALE_LIMIT_SHARE * self.tape_m)

    @property
    def ok(self):
        return self.error_m <= self.limit_m + 1e-9


@dataclass(frozen=True)
class ScaleCheck:
    spans: tuple
    crossed: bool  # two of the spans are not collinear or parallel

    @property
    def ok(self):
        return self.crossed and all(span.ok for span in self.spans)

    def to_dict(self):
        return {"passed": self.ok, "non_collinear": self.crossed, "spans": [
            {"from_xy_m": span.start, "to_xy_m": span.end, "tape_m": span.tape_m,
             "map_m": round(span.map_m, 4), "limit_m": round(span.limit_m, 4),
             "passed": span.ok} for span in self.spans]}


def check_scale(spans):
    """Each span within max(5 cm, 2 %) of its tape value, with at least two of
    them in clearly different directions."""
    spans = tuple(spans)
    for span in spans:
        if not (span.tape_m > 0 and span.map_m > 0):
            raise MapError("a span needs two different points and a positive tape value")
    angles = [math.atan2(s.end[1] - s.start[1], s.end[0] - s.start[0]) for s in spans]
    crossed = any(abs(math.sin(a - b)) >= math.sin(math.radians(SPAN_ANGLE_DEG))
                  for i, a in enumerate(angles) for b in angles[i + 1:])
    return ScaleCheck(spans, crossed)


# --- Approval ---------------------------------------------------------------

def frame_of(review):
    up_axis = review.get("up_axis", "+y")
    if not isinstance(up_axis, str):
        raise MapError("up_axis must be a string")
    return scan.Frame(up_axis,_number(review.get("scale", 1.0), "scale"),
                        _point(review.get("origin_xy_m", [0, 0]), "origin_xy_m"))


def floor_fitted(review):
    """Whether the review's floor elevation is that of a fitted floor plane,
    to be fitted again, not a level named by the operator."""
    fit = review.get("floor_fit", "level")
    if fit not in FLOOR_FITS:
        raise MapError("floor_fit must be one of: %s" % ", ".join(FLOOR_FITS))
    return fit == "plane" and review.get("floor_elevation_m") is not None


def _close_doorways(shell, doorways, start):
    """The shell cut at each doorway, keeping the side with the start."""
    for number, (a, b) in enumerate(doorways):
        pieces = geometry.split_by_chord(shell, a, b, DOORWAY_TOLERANCE_M)
        if pieces is None:
            raise MapError("doorway %d: its ends must be on the shell, along it or "
                           "straight across the room side" % number)
        if len(pieces) > 1:
            kept = [p for p in pieces if geometry.inside(start, p)]
            if len(kept) != 1:
                raise MapError("doorway %d: the start is not clearly on one side" % number)
            shell = geometry.normalise(kept[0])
            if not geometry.is_simple(shell):
                raise MapError("doorway %d: cutting there leaves a pinched shell" % number)
    return shell


def _unsupported(floor, covered, holes):
    """Cells of the confirmed floor with no floor triangle under them."""
    xs, ys = [p[0] for p in floor], [p[1] for p in floor]
    missing = []
    for i in scan.cell_span(min(xs), max(xs)):
        for j in scan.cell_span(min(ys), max(ys)):
            if (i, j) in covered:
                continue
            p = scan.centre((i, j))
            if (geometry.inside(p, floor)
                    and geometry.boundary_distance(p, floor) >= scan.CELL_M / 2
                    and not any(geometry.contains(h, p, scan.CELL_M) for h in holes)):
                missing.append(geometry.point(p))
    return missing


def approve(scene, review):
    """The `RoomMap` for a `gltf.Scene` and the operator's review (the keys in
    REVIEW_KEYS; those starting with "_" are comments)."""
    if not isinstance(review, dict):
        raise MapError("a review is a JSON object")
    unknown = sorted(k for k in review if k not in REVIEW_KEYS and not k.startswith("_"))
    if unknown:
        raise MapError("unknown review keys: %s" % ", ".join(unknown))
    map_id = _required(review, "map_id")
    if not isinstance(map_id, str) or not map_id:
        raise MapError("map_id must be a name")
    if review.get("up_axis_confirmed") is not True:
        raise MapError("up_axis_confirmed: check in the preview that the floor is the "
                       "floor and the room is not mirrored, then set it to true")

    spans = []
    for number, item in enumerate(_list(review.get("measurements", []), "measurements")):
        what = "measurements[%d]" % number
        if not isinstance(item, dict):
            raise MapError("%s must be an object" % what)
        spans.append(Span(_point(item.get("from_xy_m"), what + ".from_xy_m"),
                          _point(item.get("to_xy_m"), what + ".to_xy_m"),
                          _number(item.get("tape_m"), what + ".tape_m")))
    scale = check_scale(spans)
    if not scale.crossed:
        raise MapError("scale check: give two tape measurements that are not collinear "
                       "or parallel")
    if not scale.ok:
        raise MapError("scale check failed: " + "; ".join(
            "map %.3f m against tape %.3f m (limit %.3f m)" % (s.map_m, s.tape_m, s.limit_m)
            for s in scale.spans if not s.ok))

    elevation = review.get("floor_elevation_m")
    if elevation is not None:
        elevation = _number(elevation, "floor_elevation_m")
    frame = frame_of(review)
    room = scan.survey(scene, frame, elevation, floor_fitted(review))

    start = geometry.point(_point(_required(review, "start_xy_m"), "start_xy_m"))
    yaw = _wrap(_number(_required(review, "start_yaw_ccw_rad"), "start_yaw_ccw_rad"))
    shell = _polygon(_required(review, "room_shell_xy_m"), "room_shell_xy_m")
    selection = room_selection(review.get("room_selection_xy_m"))
    if selection is not None and not all(
            geometry.contains(selection, p, scan.CELL_M) for p in shell):
        raise MapError("room_shell_xy_m leaves room_selection_xy_m; the shell is taken "
                       "from the selected room")
    doorways = [_segment(d, "closed_doorways_xy_m[%d]" % i) for i, d in
                enumerate(_list(review.get("closed_doorways_xy_m", []),
                                "closed_doorways_xy_m"))]
    shell = _close_doorways(shell, doorways, start)
    if review.get("confirmed_floor_xy_m") is None:
        floor = shell
    else:
        floor = _polygon(review["confirmed_floor_xy_m"], "confirmed_floor_xy_m")
        if not geometry.within(floor, shell):
            raise MapError("confirmed_floor_xy_m leaves the room shell, as closed at "
                           "its doorways")

    band = _list(review.get("height_band_m", scan.default_band(room)), "height_band_m")
    if len(band) != 2:
        raise MapError("height_band_m must be [low, high]")
    band = [_number(v, "height_band_m") for v in band]
    margin = _number(review.get("wall_margin_m", scan.WALL_MARGIN_M), "wall_margin_m")
    if not (0 <= band[0] < band[1] and margin >= 0):
        raise MapError("height_band_m must rise from 0 or more; wall_margin_m not negative")
    detected = scan.footprints(room, shell, band, margin)
    dismissed = set()
    for number, value in enumerate(_list(review.get("dismissed_footprints_xy_m", []),
                                         "dismissed_footprints_xy_m")):
        p = _point(value, "dismissed_footprints_xy_m[%d]" % number)
        hit = [i for i, polygon in enumerate(detected) if geometry.contains(polygon, p)]
        if not hit:
            raise MapError("dismissed_footprints_xy_m[%d] is in no detected footprint" % number)
        dismissed.update(hit)
    obstacles = [p for i, p in enumerate(detected) if i not in dismissed]
    obstacles += _polygons(review.get("added_obstacles_xy_m", []), "added_obstacles_xy_m")
    exclusions = _polygons(review.get("exclusions_xy_m", []), "exclusions_xy_m")

    missing = _unsupported(floor, scan.floor_cells(room.floor), obstacles + exclusions)
    if missing:
        raise MapError("no floor under %d cells of the confirmed floor, such as %s; mark "
                       "them as exclusions or trace the floor inside the scan"
                       % (len(missing), ", ".join("(%g, %g)" % p for p in missing[:5])))
    if not geometry.inside(start, floor):
        raise MapError("the start is not on the confirmed floor")
    if any(geometry.contains(p, start) for p in obstacles + exclusions):
        raise MapError("the start is inside an obstacle or an exclusion")

    checks = {
        "scale": scale.to_dict(),
        "up_axis": {"up_axis": frame.up_axis, "scale_correction": frame.scale,
                    "confirmed": True},
        "height_band_m": band,
        "wall_margin_m": margin,
        "dismissed_footprints_xy_m": [detected[i] for i in sorted(dismissed)],
    }
    if selection is not None:
        checks["room_selection_xy_m"] = selection
    return RoomMap(map_id, shell, floor, doorways, obstacles, exclusions, start, yaw,
                   round(room.floor_elevation, geometry.DECIMALS) + 0.0, scene.sha256,
                   checks, frame.matrix())
