"""A bounded A* over heading states, from the stopped axle pose to a rejoin point
ahead on the same lap.

The robot drives forward only: short straight steps and arcs, and turns in
place. The footprint is a circle about the axle, so a turn in place sweeps only
the circle already checked at that point.

A move is accepted when every sample along it is in the approved static free
space (the same offset from walls, obstacles and exclusions as the loop) and
passes the caller's live check.
"""

import heapq
import math
from dataclasses import dataclass

from . import geometry
from .occupancy import HALF_DIAGONAL_M
from .route import CLEARANCE_TOLERANCE_M, areas, blocks, walls

STEP_M = 0.15  # length of a straight step or an arc
HEADINGS = 16
TURN = 2 * math.pi / HEADINGS
BIN_M = 0.1  # poses this close, with one heading, count as one search state
SAMPLE_M = 0.025
CONNECT_M = 0.6  # farthest straight run onto a rejoin point
CANDIDATE_M = 0.1  # spacing of rejoin points along the loop
TURN_COST_M = 0.1  # metres of path one radian of turning in place is worth
NEAR_M = 0.2  # moves with less spare room than this are penalised
NEAR_COST = 1.0
SKIP_COST = 1.0  # per metre of loop passed over


@dataclass(frozen=True)
class Window:
    """The bounds of one search."""
    max_skip_m: float = 3.0  # how far ahead the rejoin may be
    max_length_m: float = 5.0
    max_states: int = 20000


@dataclass(frozen=True)
class Move:
    """Drive `length` while turning by `turn`; a turn in place has no length."""
    length: float
    turn: float

    def poses(self, pose):
        """The poses along the move from `pose` (x, y, yaw), its end included
        and its start not."""
        x, y, yaw = pose
        if self.length == 0:
            return [(x, y, yaw + self.turn)]
        count = max(1, int(math.ceil(self.length / SAMPLE_M)))
        result = []
        step = self.length / count
        for k in range(count):
            heading = yaw + self.turn * (k + 0.5) / count
            x, y = x + step * math.cos(heading), y + step * math.sin(heading)
            result.append((x, y, yaw + self.turn * (k + 1) / count))
        return result


PRIMITIVES = (Move(STEP_M, 0.0), Move(STEP_M, TURN), Move(STEP_M, -TURN),
              Move(0.0, TURN), Move(0.0, -TURN))


@dataclass(frozen=True)
class Plan:
    moves: tuple
    rejoin_arc_m: float
    length_m: float


class StaticSpace:
    """Where the approved map lets the axle centre be."""

    def __init__(self, room_map, offset):
        self.offset = offset
        self.areas = areas(room_map)
        self.blocks = [polygon for _, polygon in blocks(room_map)]
        self.sides = walls(room_map) + [side for polygon in self.blocks
                                        for side in geometry.edges(polygon)]
        self._cache = {}

    def gap(self, p):
        """Distance to the nearest wall or obstruction; negative outside."""
        distance = min(geometry.segment_distance(p, a, b) for a, b in self.sides)
        if (all(geometry.inside(p, area) for area in self.areas)
                and not any(geometry.inside(p, block) for block in self.blocks)):
            return distance
        return -distance

    def near_gap(self, p):
        """`gap` at a point within a few centimetres of p, from a cache."""
        key = (round(p[0] / 0.05), round(p[1] / 0.05))
        if key not in self._cache:
            self._cache[key] = self.gap((key[0] * 0.05, key[1] * 0.05))
        return self._cache[key]

    def clear(self, p):
        limit = self.offset - CLEARANCE_TOLERANCE_M
        gap = self.near_gap(p)
        if abs(gap - limit) <= HALF_DIAGONAL_M:  # too close to call from the cache
            gap = self.gap(p)
        return gap >= limit


def _turn_to(yaw, heading):
    return Move(0.0, math.remainder(heading - yaw, 2 * math.pi))


def rejoin_points(progress, window, usable, ahead_m):
    """[(arc, (x, y), yaw)] ahead of the progress made. `usable` must hold along
    the loop for `ahead_m` past each, so the lap can go on from it."""
    first = progress.arc_m + CANDIDATE_M
    last = min(progress.length_m, progress.arc_m + window.max_skip_m)
    arcs = [first + k * CANDIDATE_M
            for k in range(max(0, int((last - first) / CANDIDATE_M) + 1))]
    if last == progress.length_m:
        arcs.append(last)
    result = []
    for arc in arcs:
        count = int(math.ceil(ahead_m / SAMPLE_M))
        ahead = (progress.pose_at(min(arc + k * SAMPLE_M, progress.length_m))[0]
                 for k in range(count + 1))
        if all(usable(p) for p in ahead):
            point, yaw = progress.pose_at(arc)
            result.append((arc, point, yaw))
    return result


def _connect(pose, point, heading, usable):
    """Turn, drive straight and turn, onto the point and its heading."""
    x, y, yaw = pose
    distance = math.dist((x, y), point)
    if distance > CONNECT_M:
        return None
    if distance < 1e-6:
        return (_turn_to(yaw, heading),)
    bearing = math.atan2(point[1] - y, point[0] - x)
    straight = Move(distance, 0.0)
    if not all(usable(p[:2]) for p in straight.poses((x, y, bearing))):
        return None
    return (_turn_to(yaw, bearing), straight, _turn_to(bearing, heading))


def search(pose, arc_now, candidates, static, live, window):
    """(the cheapest `Plan`, or None; True when the state limit ended the
    search). `candidates` come from `rejoin_points`; `live(p)` says whether the
    observations allow the axle at p. The start pose is where the robot is, so
    it is not checked."""
    if not candidates:
        return None, False

    def usable(p):
        return static.clear(p) and live(p)

    def heuristic(p):
        return min(math.dist(p, point) + SKIP_COST * (arc - arc_now)
                   for arc, point, _ in candidates)

    def nearness(p):
        """0 with NEAR_M of spare room, 1 with none."""
        spare = min(static.near_gap(p) - static.offset, NEAR_M)
        # Obstacles the map does not have: a wider live check means more room.
        for extra in (NEAR_M / 2, NEAR_M):
            if not live(p, extra):
                spare = min(spare, extra - NEAR_M / 2)
                break
        return min(max(0.0, 1 - spare / NEAR_M), 1.0)

    def move_cost(move, poses):
        if move.length == 0:
            return TURN_COST_M * abs(move.turn)
        near = sum(nearness(p[:2]) for p in poses) / len(poses)
        return move.length * (1 + NEAR_COST * near)

    def key(p):
        return (round(p[0] / BIN_M), round(p[1] / BIN_M), round(p[2] / TURN) % HEADINGS)

    # Entries: (estimate, order, cost, length, pose, trail, rejoin arc or None).
    queue = [(heuristic(pose[:2]), 0, 0.0, 0.0, pose, None, None)]
    best = {key(pose): 0.0}
    order, expanded = 0, 0
    while queue:
        _, _, cost, length, here, trail, arrived = heapq.heappop(queue)
        if arrived is not None:
            moves = []
            while trail:
                move, trail = trail
                moves.append(move)
            return Plan(tuple(reversed(moves)), arrived, length), False
        if cost > best.get(key(here), math.inf):
            continue
        expanded += 1
        if expanded > window.max_states:
            return None, True
        for arc, point, heading in candidates:
            joined = _connect(here, point, heading, usable)
            if joined is None:
                continue
            total = length + sum(m.length for m in joined)
            if total > window.max_length_m:
                continue
            end_cost = cost + SKIP_COST * (arc - arc_now)
            extended, pose_now = trail, here
            for move in joined:
                poses = move.poses(pose_now)
                pose_now = poses[-1]
                end_cost += move_cost(move, poses)
                if move.length or abs(move.turn) > 1e-9:
                    extended = (move, extended)
            order += 1
            heapq.heappush(queue, (end_cost, order, end_cost, total, here, extended, arc))
        for move in PRIMITIVES:
            if length + move.length > window.max_length_m:
                continue
            poses = move.poses(here)
            if move.length and not all(usable(p[:2]) for p in poses):
                continue
            after = poses[-1]
            after_cost = cost + move_cost(move, poses)
            if after_cost >= best.get(key(after), math.inf):
                continue
            best[key(after)] = after_cost
            order += 1
            heapq.heappush(queue, (after_cost + heuristic(after[:2]), order, after_cost,
                                   length + move.length, after, (move, trail), None))
    return None, False
