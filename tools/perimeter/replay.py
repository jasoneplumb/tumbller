"""A deterministic 2D replay of one lap with things in the way that are not in
the map (docs/perimeter/map-and-route.md, "Detour around a new obstruction").

The robot is kinematic: it does exactly the bounded speed and yaw rate it is
given and stops at once. Pose is exact. Balance, overshoot, latency, tracking
error, the ultrasonic and IR vetoes and moving obstacles are not modelled. A
replay shows what the planning rules do, not what the robot will do.

While following the loop, the robot stops when something occupied is in the
braking corridor, or part of the corridor ahead is unknown. Stopped, it looks
around if the turn is clear, and goes on if the corridor proves clear.
Otherwise it searches for a detour. If the way round is hidden, it may drive up
to `max_looks` short, verified moves toward it and look again. If no detour is
verified it stays stopped, and lap progress is unchanged.
"""

import math
from dataclasses import dataclass, field

from . import detour, geometry
from .occupancy import FREE, HALF_DIAGONAL_M, OCCUPIED, Grid, Sensor
from .progress import Progress
from .route import wall_coverage

TICK_S = 0.1
SPEED_M_S = 0.10  # the design's starting command cap
YAW_RATE_RAD_S = 0.8
BRAKE_M = 0.6  # sight needed ahead to stop; made up until measured
AGE_LIMIT_S = 30.0  # made up until measured
FRAME_M, FRAME_RAD, FRAME_S = 0.1, math.radians(15), 2.0  # when to take a frame
LOOK_TOWARD_M = 0.15  # a move to see more must go at least this far
MAX_STOPS = 10  # in one lap, before asking for the operator

COMPLETE, STOPPED = "complete", "stopped"
BLOCKED = "blocked: no way round within the search window"
UNVERIFIED = "unverified: every way round needs space that has not been seen"
WINDOW = "search window exceeded: the state limit ran out"
TOO_MANY = "too many stops in one lap"


@dataclass(frozen=True)
class Settings:
    speed_m_s: float = SPEED_M_S
    yaw_rate_rad_s: float = YAW_RATE_RAD_S
    brake_m: float = BRAKE_M
    age_limit_s: float = AGE_LIMIT_S
    max_looks: int = 3  # moves toward a hidden way round, per obstruction
    sensor: Sensor = Sensor()
    window: detour.Window = detour.Window()


@dataclass
class Result:
    outcome: str  # COMPLETE or STOPPED
    cause: str  # None when complete
    direction: str
    arc_m: float
    length_m: float
    bypassed: list  # [(from arc, to arc)]
    wall_covered_m: float
    wall_m: float
    min_clearance_m: float  # axle to anything really there, over the whole run
    time_s: float
    trace: list  # (time, x, y, yaw, arc, state) at every tick
    events: list = field(default_factory=list)  # (time, text)
    detours: list = field(default_factory=list)  # [(x, y)] paths planned

    @property
    def bypassed_m(self):
        return sum(b - a for a, b in self.bypassed)

    def to_dict(self):
        return {
            "outcome": self.outcome, "cause": self.cause, "direction": self.direction,
            "progress_m": round(self.arc_m, 3), "loop_m": round(self.length_m, 3),
            "bypassed_arcs_m": [[round(a, 3), round(b, 3)] for a, b in self.bypassed],
            "bypassed_m": round(self.bypassed_m, 3),
            "wall_covered_m": round(self.wall_covered_m, 3),
            "wall_length_m": round(self.wall_m, 3),
            "min_clearance_m": round(self.min_clearance_m, 3),
            "time_s": round(self.time_s, 1),
            "events": [{"time_s": round(t, 1), "text": text} for t, text in self.events],
            "detours_xy_m": [[[round(x, 3), round(y, 3)] for x, y in path]
                             for path in self.detours],
            "trace_columns": ["time_s", "x_m", "y_m", "yaw_rad", "progress_m", "state"],
            "trace": [[round(t, 1), round(x, 3), round(y, 3), round(yaw, 3),
                       round(arc, 3), state] for t, x, y, yaw, arc, state in self.trace],
        }


class _Stop(Exception):
    """The lap cannot go on."""


class Replay:
    def __init__(self, room_map, route, obstacles=(), unseen=(), settings=Settings()):
        self.room_map, self.route, self.settings = room_map, route, settings
        self.obstacles = [[tuple(p) for p in polygon] for polygon in obstacles]
        self.unseen = [[tuple(p) for p in polygon] for polygon in unseen]
        clearance = route.clearance
        self.footprint_m = clearance.footprint_radius_m
        self.radius_m = clearance.footprint_radius_m + clearance.error_allowance_m
        self.surfaces = [side for polygon in
                         [room_map.shell] + room_map.obstacles + self.obstacles
                         for side in geometry.edges(polygon)]
        self.static = detour.StaticSpace(room_map, clearance.offset_m)
        self.grid = Grid(room_map.shell, settings.age_limit_s)
        self.progress = Progress(route)
        x, y = route.points[0]
        self.pose = (x, y, route.headings[0])
        self.time_s = 0.0
        self.trace, self.events, self.detours, self.driven = [], [], [], []
        self.min_clearance_m = math.inf
        self.stops = 0
        self._framed = None

    # --- The world and the robot ----------------------------------------

    def _frame(self, force=False):
        x, y, yaw = self.pose
        if not force and self._framed is not None:
            when, last = self._framed
            if (self.time_s - when < FRAME_S and math.dist(last[:2], (x, y)) < FRAME_M
                    and abs(math.remainder(yaw - last[2], 2 * math.pi)) < FRAME_RAD):
                return
        self._framed = (self.time_s, self.pose)
        self.grid.stand_on((x, y), self.footprint_m, self.time_s)
        self.grid.observe(self.settings.sensor, (x, y), yaw, self.surfaces,
                          self.time_s, self.unseen)

    def _record(self, state):
        x, y, yaw = self.pose
        self.trace.append((self.time_s, x, y, yaw, self.progress.arc_m, state))
        self.min_clearance_m = min(self.min_clearance_m,
                                   min(geometry.segment_distance((x, y), a, b)
                                       for a, b in self.surfaces))

    def _drive(self, speed, yaw_rate, duration, state):
        """The one way the robot moves: a bounded speed and yaw rate."""
        assert 0 <= speed <= self.settings.speed_m_s + 1e-9
        assert abs(yaw_rate) <= self.settings.yaw_rate_rad_s + 1e-9
        x, y, yaw = self.pose
        heading = yaw + yaw_rate * duration / 2
        self.pose = (x + speed * duration * math.cos(heading),
                     y + speed * duration * math.sin(heading), yaw + yaw_rate * duration)
        self.time_s += duration
        self._record(state)
        self._frame()

    def _ticks(self, move):
        """(speed, yaw rate, duration) commands that make this move."""
        duration = max(move.length / self.settings.speed_m_s,
                       abs(move.turn) / self.settings.yaw_rate_rad_s)
        count = int(math.ceil(duration / TICK_S - 1e-9))
        for _ in range(count):
            yield (move.length / duration, move.turn / duration, duration / count)

    def _log(self, text):
        self.events.append((self.time_s, text))

    # --- Checks ---------------------------------------------------------

    def _cells(self, a, b, half_width):
        """(state, distance along a-b) of cells within `half_width` of it."""
        length = math.dist(a, b)
        if length < 1e-9:
            return
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        i0, j0 = self.grid.cell((min(a[0], b[0]) - half_width, min(a[1], b[1]) - half_width))
        i1, j1 = self.grid.cell((max(a[0], b[0]) + half_width, max(a[1], b[1]) + half_width))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                x, y = self.grid.centre(i, j)
                along = (x - a[0]) * ux + (y - a[1]) * uy
                beyond = along - min(max(along, 0.0), length)
                if math.hypot(beyond, (y - a[1]) * ux - (x - a[0]) * uy) < half_width:
                    yield self.grid.state(i, j, self.time_s), along

    def _corridor(self):
        """None when the braking corridor along the loop is clear, or what is in
        it. Unknown cells count on the straight being driven, where the sensor
        can see them: farther ahead than they are to the side."""
        half = self.radius_m + HALF_DIAGONAL_M
        x, y, yaw = self.pose
        left, along = self.settings.brake_m, 0.0
        first = True
        for a, b in self.route.segments:
            length = math.dist(a, b)
            skip = self.progress.arc_m - along
            along += length
            if first and skip >= length - 1e-6:
                continue
            if first:
                a = (x, y)
                length = math.dist(a, b)
            if left <= 0:
                break
            if length > left:
                b = (a[0] + (b[0] - a[0]) * left / length,
                     a[1] + (b[1] - a[1]) * left / length)
            facing = abs(math.remainder(math.atan2(b[1] - a[1], b[0] - a[0]) - yaw,
                                        2 * math.pi)) < 0.01
            for state, ahead in self._cells(a, b, half):
                if state == OCCUPIED and (not first or ahead > 0):
                    return "an obstacle"
                if first and facing and state != FREE and half + 0.1 <= ahead <= length:
                    return "unknown space"
            left -= length
            first = False
        return None

    def _live(self):
        """The observations now, as the detour search's `live(p, extra=0)`."""
        masks = {}

        def live(p, extra=0.0):
            if extra not in masks:
                masks[extra] = self.grid.inflated(self.radius_m + extra, self.time_s,
                                                  lambda state: state != FREE)
            return masks[extra](p)

        return live

    def _hopeful(self):
        """As `_live`, but with unknown space passable: only for choosing where
        to look and for naming the cause of a stop, never for driving."""
        mask = self.grid.inflated(self.radius_m, self.time_s,
                                  lambda state: state == OCCUPIED)
        return lambda p, extra=0.0: extra > 0 or mask(p)

    # --- Stopped --------------------------------------------------------

    def _look_around(self):
        if not self._live()(self.pose[:2]):
            self._log("not looking around: the turn is not verified clear")
            self._frame(force=True)
            return
        for _ in range(4):
            for command in self._ticks(detour.Move(0.0, math.pi / 2)):
                self._drive(*command, state="look")
            self._frame(force=True)

    def _search(self, live, window):
        candidates = detour.rejoin_points(
            self.progress, window,
            lambda p: self.static.clear(p) and live(p), self.settings.brake_m)
        return detour.search(self.pose, self.progress.arc_m, candidates, self.static,
                             live, window)

    def _cause(self, limited):
        """Why no detour was verified."""
        if not limited:
            plan, limited = self._search(self._hopeful(), self.settings.window)
            if plan:
                return UNVERIFIED
        return WINDOW if limited else BLOCKED

    def _verified_part(self):
        """The moves of a hoped-for detour that the observations already
        verify, or None when there are none worth driving."""
        plan, _ = self._search(self._hopeful(), self.settings.window)
        if not plan:
            return None
        live = self._live()
        pose, moves = self.pose, []
        for move in plan.moves:
            if move.length == 0:
                moves.append(move)
                pose = move.poses(pose)[-1]
                continue
            poses = move.poses(pose)
            good = 0
            while (good < len(poses) and self.static.clear(poses[good][:2])
                   and live(poses[good][:2])):
                good += 1
            if good:
                share = good / len(poses)
                moves.append(detour.Move(move.length * share, move.turn * share))
                pose = poses[good - 1]
            if good < len(poses):
                break
        if math.dist(pose[:2], self.pose[:2]) < LOOK_TOWARD_M:
            return None
        return moves

    def _path(self, moves):
        pose, path = self.pose, [self.pose[:2]]
        for move in moves:
            poses = move.poses(pose)
            path += [p[:2] for p in poses if move.length]
            pose = poses[-1]
        return path

    def _follow(self, moves, state):
        """Drive a verified path, checking what is within stopping distance of
        it. False when something is in the way."""
        self.detours.append(self._path(moves))
        remaining = list(moves)
        checked = None
        while remaining:
            if checked != self._framed:
                checked = self._framed
                live, pose, ahead = self._live(), self.pose, 0.0
                for move in remaining:
                    poses = move.poses(pose)
                    if move.length:
                        if not all(live(p[:2]) for p in poses):
                            return False
                        ahead += move.length
                    pose = poses[-1]
                    if ahead >= self.settings.brake_m:
                        break
            move = remaining.pop(0)
            commands = list(self._ticks(move))
            speed, yaw_rate, duration = commands[0]
            self._drive(speed, yaw_rate, duration, state)
            if len(commands) > 1:
                share = 1 - 1 / len(commands)
                remaining.insert(0, detour.Move(move.length * share, move.turn * share))
        return True

    def _recover(self, found):
        """Stopped for `found`: end up back on the loop, or raise _Stop."""
        self.stops += 1
        self._record("stop")
        self._log("stopped at progress %.2f m: %s in the braking corridor"
                  % (self.progress.arc_m, found))
        if self.stops > MAX_STOPS:
            raise _Stop(TOO_MANY)
        self._look_around()
        self._face_loop()
        if self._corridor() is None:
            self._log("the corridor is clear; going on")
            return
        looks = 0
        while True:
            plan, limited = self._search(self._live(), self.settings.window)
            if plan:
                self._log("detour of %.2f m, rejoining at progress %.2f m"
                          % (plan.length_m, plan.rejoin_arc_m))
                if self._follow(plan.moves, "detour"):
                    skipped = plan.rejoin_arc_m - self.progress.arc_m
                    self.progress.rejoin(plan.rejoin_arc_m, self.pose[:2], self.pose[2])
                    self._log("rejoined; %.2f m of the loop bypassed" % skipped)
                    self._frame(force=True)
                    return
                self._log("stopped on the detour: it is no longer verified clear")
                self.stops += 1
                if self.stops > MAX_STOPS:
                    raise _Stop(TOO_MANY)
                self._look_around()
                continue
            moves = self._verified_part() if looks < self.settings.max_looks else None
            if moves is None:
                raise _Stop(self._cause(limited))
            looks += 1
            self._log("no verified detour; moving to see more (%d of %d)"
                      % (looks, self.settings.max_looks))
            self._follow(moves, "peek")
            self._look_around()

    def _face_loop(self):
        """Turn back to the loop's heading after looking around."""
        heading = self.progress.pose_at(self.progress.arc_m)[1]
        turn = math.remainder(heading - self.pose[2], 2 * math.pi)
        if abs(turn) > 1e-6:
            for command in self._ticks(detour.Move(0.0, turn)):
                self._drive(*command, state="turn")
        self._frame(force=True)

    # --- The lap --------------------------------------------------------

    def _next_move(self):
        """The turn or the short straight that follows the loop from here."""
        arc = self.progress.arc_m
        heading = self.progress.pose_at(arc)[1]
        along = 0.0
        for a, b in self.route.segments:
            along += math.dist(a, b)
            if along > arc + 1e-6:
                break
        step = min(self.settings.speed_m_s * TICK_S, max(along - arc, 1e-3))
        # Steer onto a point a short way ahead, to take up a rejoin's offset.
        target = self.progress.pose_at(min(arc + 0.2, along))[0]
        if math.dist(self.pose[:2], target) > 0.05:
            heading = math.atan2(target[1] - self.pose[1], target[0] - self.pose[0])
        turn = math.remainder(heading - self.pose[2], 2 * math.pi)
        limit = self.settings.yaw_rate_rad_s * TICK_S
        if abs(turn) > limit:
            return detour.Move(0.0, math.copysign(limit, turn))
        return detour.Move(step, turn)

    def run(self):
        self._record("start")
        self._frame(force=True)
        outcome, cause = COMPLETE, None
        # Time enough for the lap and every allowed stop: a guard, not a rule.
        deadline = 10 * self.progress.length_m / self.settings.speed_m_s + 600
        try:
            while not self.progress.complete:
                if self._corridor():
                    self._frame(force=True)
                    found = self._corridor()
                    if found:
                        self._recover(found)  # MAX_STOPS ends a repeat
                        continue
                move = self._next_move()
                for command in self._ticks(move):
                    self._drive(*command, state="track")
                self.progress.update(self.pose[:2], self.pose[2])
                if self.time_s > deadline:
                    raise _Stop("no progress")
        except _Stop as stop:
            outcome, cause = STOPPED, str(stop)
            self._record("stopped")
            self._log("staying stopped: %s" % cause)
        covered, wall = wall_coverage(self.room_map.floor, self._driven_loop(),
                                      self.route.clearance.offset_m)
        return Result(outcome, cause, self.route.direction, self.progress.arc_m,
                      self.progress.length_m, list(self.progress.bypassed), covered, wall,
                      self.min_clearance_m, self.time_s, self.trace, self.events,
                      self.detours)

    def _driven_loop(self):
        """The parts of the loop followed: all of the progress, less what the
        detours passed over."""
        gaps = sorted(self.progress.bypassed) + [(self.progress.arc_m,) * 2]
        pieces, start = [], 0.0
        for low, high in gaps:
            along = 0.0
            for a, b in self.route.segments:
                length = math.dist(a, b)
                t, u = max(start - along, 0.0), min(low - along, length)
                if u - t > 1e-6:
                    pieces.append(tuple((a[0] + (b[0] - a[0]) * v / length,
                                         a[1] + (b[1] - a[1]) * v / length) for v in (t, u)))
                along += length
            start = high
        return pieces


def run(room_map, route, obstacles=(), unseen=(), settings=Settings()):
    """Replay one lap of `route` with `obstacles` that are not in the map, and
    `unseen` areas that give the sensor no usable return."""
    return Replay(room_map, route, obstacles, unseen, settings).run()
