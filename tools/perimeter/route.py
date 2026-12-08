"""The perimeter route: one ordered, closed loop for the axle centre, driven
either way (docs/perimeter/map-and-route.md, "Plan and follow the loop").

The footprint radius and error allowance have no defaults: neither has been
measured on the loaded robot, so every caller states what it assumes.

Corners are not rounded. Each is a planned stop and turn in place, which for a
circular footprint sweeps only the circle already checked at that point.
"""

import hashlib
import json
import math
from dataclasses import dataclass, replace

from . import freespace, geometry

STANDOFF_M = 0.15  # a starting value for bench validation, not a measurement
START_RUN_M = 0.3  # straight loop needed before and after the start
START_TOLERANCE_M = 0.05  # how far the map's start may be from the loop
START_HEADING_TOLERANCE_DEG = 5.0
WALL_SAMPLE_M = 0.01
WALL_REACH_TOLERANCE_M = 0.05
UNCOVERED_MIN_M = 0.05  # shorter stretches of unreached wall are not reported
CLEARANCE_TOLERANCE_M = 1e-5
_ON_LOOP = 1e-5
_ALONG_M = 5e-4  # a doorway this close to the shell is part of it
DIRECTIONS = ("ccw", "cw")


class RouteError(Exception):
    """No loop can be validated for this map and clearance."""


@dataclass(frozen=True)
class Clearance:
    footprint_radius_m: float  # circle about the axle midpoint holding the robot
    error_allowance_m: float  # map, pose, tracking and stopping error
    standoff_m: float = STANDOFF_M  # extra gap, kept from walls and obstacles

    def __post_init__(self):
        values = (self.footprint_radius_m, self.error_allowance_m, self.standoff_m)
        if not (all(math.isfinite(v) and v >= 0 for v in values)
                and self.footprint_radius_m > 0):
            raise RouteError("the footprint radius must be positive, and the error "
                             "allowance and standoff not negative")

    @property
    def offset_m(self):
        """Least distance from the axle centre to a wall or obstacle."""
        return self.footprint_radius_m + self.error_allowance_m + self.standoff_m


@dataclass(frozen=True)
class Bypass:
    """Where an obstruction takes the loop off the line along the walls."""
    wall_from: tuple  # the wall left unfollowed, in counterclockwise order
    wall_to: tuple
    skipped_m: float  # length of the wall-following line not driven
    detour_m: float  # length driven instead
    skipped: tuple  # that line, as points
    causes: tuple  # such as ("obstacle 0",)


@dataclass(frozen=True)
class Uncovered:
    """Wall the loop does not reach even with no obstacles: too narrow for the
    clearance, or cut off by it."""
    wall_from: tuple
    wall_to: tuple
    length_m: float
    wall: tuple  # points along it


@dataclass(frozen=True)
class Route:
    """`points` is the closed loop without the repeated end: points[0] is the
    start, on a straight run, and the order is the direction of travel."""
    map_id: str
    map_sha256: str
    clearance: Clearance
    direction: str  # "ccw" or "cw", as seen from above
    points: tuple
    min_wall_m: float  # effective axle-to-wall offset
    min_obstacle_m: float  # None without obstacles or exclusions
    bypasses: tuple
    uncovered: tuple
    wall_m: float
    wall_covered_m: float

    @property
    def needs_review(self):
        return bool(self.bypasses or self.uncovered)

    @property
    def segments(self):
        """[(from, to)] in driving order, ending at the start."""
        return list(geometry.edges(list(self.points)))

    @property
    def length_m(self):
        return sum(math.dist(a, b) for a, b in self.segments)

    @property
    def headings(self):
        """Yaw of each segment, counterclockwise from +X."""
        return [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in self.segments]

    @property
    def turns(self):
        """The turn in place at the end of each segment, positive to the left."""
        yaws = self.headings
        return [math.remainder(after - before, 2 * math.pi)
                for before, after in zip(yaws, yaws[1:] + yaws[:1])]

    def toward(self, direction):
        """This loop driven "ccw" or "cw" from the same start."""
        if direction not in DIRECTIONS:
            raise RouteError("direction must be ccw or cw, not %r" % direction)
        if direction == self.direction:
            return self
        return replace(self, direction=direction,
                       points=self.points[:1] + self.points[:0:-1])

    def to_dict(self):
        def closed(route):
            return [geometry.point(p) for p in route.points + route.points[:1]]

        def pose(route):
            return {"loop_xy_m": closed(route),
                    "headings_rad": [round(a, 6) for a in route.headings],
                    "turns_rad": [round(a, 6) for a in route.turns]}

        return {
            "route_version": 1,
            "map_id": self.map_id,
            "map_sha256": self.map_sha256,
            "footprint_radius_m": self.clearance.footprint_radius_m,
            "error_allowance_m": self.clearance.error_allowance_m,
            "standoff_m": self.clearance.standoff_m,
            "requested_offset_m": round(self.clearance.offset_m, 4),
            "effective_wall_offset_m": round(self.min_wall_m, 4),
            "effective_obstacle_offset_m": (None if self.min_obstacle_m is None
                                            else round(self.min_obstacle_m, 4)),
            "corners": "stop and turn",
            "length_m": round(self.length_m, 4),
            "wall_length_m": round(self.wall_m, 4),
            "wall_covered_m": round(self.wall_covered_m, 4),
            "bypasses": [{"wall_from_xy_m": geometry.point(b.wall_from),
                          "wall_to_xy_m": geometry.point(b.wall_to),
                          "skipped_m": round(b.skipped_m, 4),
                          "detour_m": round(b.detour_m, 4),
                          "causes": list(b.causes)} for b in self.bypasses],
            "uncovered_walls": [{"wall_from_xy_m": geometry.point(u.wall_from),
                                 "wall_to_xy_m": geometry.point(u.wall_to),
                                 "length_m": round(u.length_m, 4)} for u in self.uncovered],
            "ccw": pose(self.toward("ccw")),
            "cw": pose(self.toward("cw")),
        }


def map_digest(room_map):
    """Changes when the geometry or the start a route was planned on does."""
    data = room_map.to_dict()
    keys = ("room_shell_xy_m", "confirmed_floor_xy_m", "static_obstacles_xy_m",
            "exclusions_xy_m", "start_xy_m", "start_yaw_ccw_rad")
    geometry_only = [data[key] for key in keys] + [room_map.doorways]
    return hashlib.sha256(json.dumps(geometry_only).encode()).hexdigest()


# --- Checks -----------------------------------------------------------------

def areas(room_map):
    """The polygons the axle centre stays inside."""
    if room_map.shell == room_map.floor:
        return [room_map.floor]
    return [room_map.floor, room_map.shell]


def _closures(room_map):
    """The doorway segments that are not already walls. One along the shell,
    to within the rounding of map coordinates, would only add millimetre jogs
    to the loop."""
    return [(a, b) for a, b in room_map.doorways
            if not all(geometry.boundary_distance(p, room_map.shell) <= _ALONG_M
                       for p in (a, geometry.midpoint(a, b), b))]


def walls(room_map):
    """The wall segments, doorway closures included."""
    sides = [side for area in areas(room_map) for side in geometry.edges(area)]
    return sides + _closures(room_map)


def blocks(room_map):
    """[(name, polygon)] of what the wall-following line may have to go round."""
    return ([("obstacle %d" % i, p) for i, p in enumerate(room_map.obstacles)]
            + [("exclusion %d" % i, p) for i, p in enumerate(room_map.exclusions)])


def check_loop(room_map, points, offset):
    """(least distance to a wall, to an obstacle or exclusion) over the whole
    loop, closure included. Raises RouteError for a segment that is closer than
    `offset`, leaves the floor or enters an obstruction. This does not rely on
    how the loop was built."""
    sides = walls(room_map)
    obstructions = blocks(room_map)
    nearest_wall, nearest_block = math.inf, math.inf
    for a, b in geometry.edges(list(points)):
        wall = min(geometry.segment_gap(a, b, c, d) for c, d in sides)
        block = min((geometry.segment_gap(a, b, c, d) for _, polygon in obstructions
                     for c, d in geometry.edges(polygon)), default=math.inf)
        middle = geometry.midpoint(a, b)
        if (min(wall, block) < offset - CLEARANCE_TOLERANCE_M
                or not all(geometry.inside(middle, area) for area in areas(room_map))
                or any(geometry.inside(middle, polygon) for _, polygon in obstructions)):
            raise RouteError("segment (%.3f, %.3f) to (%.3f, %.3f) is not clear"
                             % (tuple(a) + tuple(b)))
        nearest_wall, nearest_block = min(nearest_wall, wall), min(nearest_block, block)
    return nearest_wall, None if nearest_block == math.inf else nearest_block


def _arc_of(loop, p):
    """Arc length from loop[0] of the loop point nearest to p."""
    best, along = (math.inf, 0.0), 0.0
    for a, b in geometry.edges(loop):
        q = geometry.closest_on_segment(p, a, b)
        gap = math.dist(p, q)
        if gap < best[0]:
            best = (gap, along + math.dist(a, q))
        along += math.dist(a, b)
    return best[1]


def _nearest_wall(room_map, p):
    return min((geometry.closest_on_segment(p, a, b) for a, b in walls(room_map)),
               key=lambda q: math.dist(p, q))


def _runs(flags):
    """[(first, count)] of the true runs in a circular list."""
    total = len(flags)
    if all(flags):
        return [(0, total)]
    start = flags.index(False)
    runs, first = [], None
    for step in range(1, total + 1):
        index = (start + step) % total
        if flags[index] and first is None:
            first, count = index, 0
        if flags[index]:
            count += 1
        elif first is not None:
            runs.append((first, count))
            first = None
    return runs


def _bypasses(room_map, nominal, loop, offset):
    pieces = []
    for a, b in geometry.edges(nominal):
        length = math.dist(a, b)
        cuts = {0.0, 1.0}
        for p in loop:
            if geometry.segment_distance(p, a, b) <= _ON_LOOP:
                cuts.add(math.dist(a, geometry.closest_on_segment(p, a, b)) / length)
        ordered = sorted(cuts)
        for t, u in zip(ordered, ordered[1:]):
            if (u - t) * length > _ON_LOOP:
                pieces.append(tuple((a[0] + v * (b[0] - a[0]), a[1] + v * (b[1] - a[1]))
                                    for v in (t, u)))
    flags = [geometry.boundary_distance(geometry.midpoint(a, b), loop) > _ON_LOOP
             for a, b in pieces]
    total = sum(math.dist(a, b) for a, b in geometry.edges(loop))
    # A mitred corner of the excluded zone reaches sqrt(2) times the offset.
    reach = offset * math.sqrt(2) + CLEARANCE_TOLERANCE_M
    result = []
    for first, count in _runs(flags):
        run = [pieces[(first + i) % len(pieces)] for i in range(count)]
        leave, rejoin = run[0][0], run[-1][1]
        causes = tuple(name for name, polygon in blocks(room_map)
                       if any(geometry.segment_gap(a, b, c, d) <= reach
                              or geometry.inside(a, polygon)
                              for a, b in run for c, d in geometry.edges(polygon)))
        # With none of the line driven, the whole loop is the detour.
        detour = (total if count == len(pieces)
                  else (_arc_of(loop, rejoin) - _arc_of(loop, leave)) % total)
        result.append(Bypass(
            _nearest_wall(room_map, leave), _nearest_wall(room_map, rejoin),
            sum(math.dist(a, b) for a, b in run), detour,
            tuple([leave] + [b for _, b in run]), causes))
    return tuple(result)


def _wall_samples(floor):
    """(point, inward unit normal, length it stands for) along the floor's edge."""
    for a, b in geometry.edges(floor):  # counterclockwise, so left is inward
        length = math.dist(a, b)
        count = max(1, math.ceil(length / WALL_SAMPLE_M))
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        for k in range(count):
            t = (k + 0.5) * length / count
            yield (a[0] + t * ux, a[1] + t * uy), (-uy, ux), length / count


def _reached(sides, sample, normal, offset):
    """One of the driven segments passes this wall point on its room side, no
    farther than a loop is from the corner of a square room."""
    reach = offset * math.sqrt(2) + WALL_REACH_TOLERANCE_M
    for a, b in sides:
        q = geometry.closest_on_segment(sample, a, b)
        if (math.dist(sample, q) <= reach
                and (q[0] - sample[0]) * normal[0] + (q[1] - sample[1]) * normal[1]
                >= offset / 2):
            return True
    return False


def wall_coverage(floor, sides, offset):
    """(wall reached by the driven segments, all wall), in metres."""
    samples = list(_wall_samples(floor))
    return (sum(step for p, n, step in samples if _reached(sides, p, n, offset)),
            sum(step for _, _, step in samples))


def _uncovered(floor, nominal, offset):
    samples = list(_wall_samples(floor))
    sides = list(geometry.edges(nominal))
    flags = [not _reached(sides, p, n, offset) for p, n, _ in samples]
    result = []
    for first, count in _runs(flags):
        run = [samples[(first + i) % len(samples)] for i in range(count)]
        length = sum(step for _, _, step in run)
        if length >= UNCOVERED_MIN_M:
            result.append(Uncovered(run[0][0], run[-1][0], length,
                                    tuple(p for p, _, _ in run)))
    return tuple(result)


# --- Planning ---------------------------------------------------------------

def _outer_loops(room_map, holes, offset):
    try:
        loops = freespace.free_loops(areas(room_map), holes, _closures(room_map), offset)
    except ValueError as error:
        raise RouteError(str(error))
    return [loop for loop in loops if geometry.signed_area(loop) > 0]


def plan(room_map, clearance, start_run_m=START_RUN_M):
    """The counterclockwise `Route`; `toward("cw")` gives the other direction.

    A route with `needs_review` leaves part of the wall unfollowed, listed in
    `bypasses` and `uncovered`; an operator accepts it before it is used."""
    offset = clearance.offset_m
    start = room_map.start_xy
    loops = _outer_loops(room_map, room_map.obstacles + room_map.exclusions, offset)
    if not loops:
        raise RouteError("no space is left for the axle centre at %.3f m from walls "
                         "and obstacles" % offset)
    loop = min(loops, key=lambda ring: geometry.boundary_distance(start, ring))
    sides = list(geometry.edges(loop))
    index, (a, b) = min(enumerate(sides),
                        key=lambda item: geometry.segment_distance(start, *item[1]))
    on_loop = geometry.closest_on_segment(start, a, b)
    if math.dist(start, on_loop) > START_TOLERANCE_M:
        raise RouteError("the start is %.3f m from the loop at %.3f m offset; the "
                         "nearest loop point is (%.3f, %.3f)"
                         % ((math.dist(start, on_loop), offset) + on_loop))
    run = min(math.dist(a, on_loop), math.dist(on_loop, b))
    if run < start_run_m - CLEARANCE_TOLERANCE_M:
        raise RouteError("the start needs %.2f m of straight loop on both sides; it "
                         "has %.2f m" % (start_run_m, run))
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    error = math.remainder(room_map.start_yaw_ccw - yaw, 2 * math.pi)
    if abs(error) > math.radians(START_HEADING_TOLERANCE_DEG):
        raise RouteError("start_yaw_ccw_rad is %.3f; the counterclockwise loop heads "
                         "%.3f there" % (room_map.start_yaw_ccw, yaw))
    points = [on_loop] + [loop[(index + 1 + i) % len(loop)] for i in range(len(loop))]
    points = tuple(p for i, p in enumerate(points)
                   if i == 0 or math.dist(p, on_loop) > _ON_LOOP)
    if not geometry.is_simple(list(points)):
        raise RouteError("the loop touches itself, so it is not one ordered ring")
    min_wall, min_block = check_loop(room_map, points, offset)

    nominal = [ring for ring in _outer_loops(room_map, [], offset)
               if geometry.contains(ring, on_loop, _ON_LOOP)]
    if len(nominal) != 1:
        raise RouteError("the loop has no single wall-following line to compare with")
    covered, wall = wall_coverage(room_map.floor, list(geometry.edges(list(points))), offset)
    return Route(
        room_map.map_id, map_digest(room_map), clearance, "ccw", points,
        min_wall, min_block,
        _bypasses(room_map, nominal[0], list(points), offset),
        _uncovered(room_map.floor, nominal[0], offset), wall, covered)
