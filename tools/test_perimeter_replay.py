"""Tests for the occupancy grid, the detour search and the 2D replay, on the
synthetic room and the synthetic scenarios beside it. No scan of a real place is
used, and the robot, sensor and clearance values are made up."""

import contextlib
import functools
import io
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import perimeter  # noqa: E402
import replay as command  # noqa: E402
from perimeter import detour, geometry, occupancy, replay  # noqa: E402

OFFSET = 0.45
INFLATION = 0.3  # footprint radius + error allowance of the scenarios


@functools.lru_cache(maxsize=None)
def run(name, direction, max_looks=3):
    """(scenario, result); a replay is deterministic, so each is run once."""
    room_map, route, obstacles, unseen = command.load_scenario(command.SCENARIOS, name)
    route = route.toward(direction)
    result = replay.run(room_map, route, obstacles, unseen,
                        replay.Settings(max_looks=max_looks))
    return (room_map, route, obstacles, unseen), result


class Occupancy(unittest.TestCase):
    ROOM = [(0, 0), (4, 0), (4, 2), (0, 2)]
    BOX = [(1.5, 0.7), (1.8, 0.7), (1.8, 1.3), (1.5, 1.3)]

    def observed(self, unseen=()):
        grid = occupancy.Grid(self.ROOM, age_limit_s=10)
        surfaces = [s for p in (self.ROOM, self.BOX) for s in geometry.edges(p)]
        grid.observe(occupancy.Sensor(range_m=2.5), (0.5, 1.0), 0.0, surfaces, 0.0, unseen)
        return grid

    def at(self, grid, p, now=0.0):
        return grid.state(*grid.cell(p), now)

    def test_free_occupied_and_unknown(self):
        grid = self.observed()
        self.assertEqual(self.at(grid, (1.0, 1.0)), occupancy.FREE)
        self.assertEqual(self.at(grid, (1.51, 1.01)), occupancy.OCCUPIED)
        for p in ((2.2, 1.0),  # behind the box
                  (0.2, 1.0),  # behind the sensor
                  (0.6, 1.8),  # outside the field of view
                  (3.5, 0.2),  # out of range
                  (9.0, 9.0)):  # off the grid
            self.assertEqual(self.at(grid, p), occupancy.UNKNOWN, p)

    def test_cells_age_into_unknown(self):
        grid = self.observed()
        for p in ((1.0, 1.0), (1.51, 1.01)):
            self.assertNotEqual(self.at(grid, p, 10.0), occupancy.UNKNOWN)
            self.assertEqual(self.at(grid, p, 10.1), occupancy.UNKNOWN)

    def test_no_return_leaves_unknown(self):
        grid = self.observed(unseen=[[(0.8, 0.5), (1.3, 0.5), (1.3, 1.5), (0.8, 1.5)]])
        self.assertEqual(self.at(grid, (1.0, 1.0)), occupancy.UNKNOWN)

    def test_unknown_is_inflated_like_an_obstacle(self):
        grid = self.observed()
        clear = grid.inflated(0.2, 0.0, lambda state: state != occupancy.FREE)
        self.assertTrue(clear((1.1, 1.0)))
        self.assertFalse(clear((1.35, 1.0)))  # 0.15 m short of the box
        self.assertFalse(clear((0.5, 1.0)))  # nothing seen behind it
        self.assertFalse(clear((-3.0, 1.0)))


class Search(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map, cls.route, _, _ = command.load_scenario(command.SCENARIOS, "clear")
        cls.static = detour.StaticSpace(cls.map, OFFSET)

    def search(self, window=detour.Window(), live=lambda p, extra=0.0: True):
        progress = perimeter.Progress(self.route)
        progress.arc_m = 1.5
        point, yaw = progress.pose_at(1.5)
        candidates = detour.rejoin_points(progress, window, self.static.clear, 0.6)
        return progress, detour.search(point + (yaw,), 1.5, candidates, self.static,
                                       live, window)

    def test_moves_are_forward_and_end_on_the_loop(self):
        def around(p, extra=0.0):  # something at (2.0, 0.45)
            return math.dist(p, (2.0, 0.45)) > 0.4

        progress, (plan, limited) = self.search(live=around)
        self.assertFalse(limited)
        pose = progress.pose_at(1.5)[0] + (progress.pose_at(1.5)[1],)
        for move in plan.moves:
            self.assertGreaterEqual(move.length, 0)
            for x, y, _ in move.poses(pose):
                self.assertTrue(self.static.clear((x, y)))
                if move.length:
                    self.assertTrue(around((x, y)))
            pose = move.poses(pose)[-1]
        point, yaw = progress.pose_at(plan.rejoin_arc_m)
        self.assertGreater(plan.rejoin_arc_m, 1.5)
        self.assertLessEqual(math.dist(pose[:2], point), 1e-6)
        self.assertAlmostEqual(math.remainder(pose[2] - yaw, 2 * math.pi), 0)

    def test_the_window_bounds_the_search(self):
        def nowhere(p, extra=0.0):
            return p[0] < 0.7  # short of the first rejoin point

        _, (plan, limited) = self.search(detour.Window(max_states=5), nowhere)
        self.assertIsNone(plan)
        self.assertTrue(limited)
        progress, (plan, _) = self.search(detour.Window(max_skip_m=0.5))
        self.assertLessEqual(plan.rejoin_arc_m - progress.arc_m, 0.5 + 1e-9)


class Rejoin(unittest.TestCase):
    def test_only_forward_and_only_onto_the_loop(self):
        _, route, _, _ = command.load_scenario(command.SCENARIOS, "clear")
        progress = perimeter.Progress(route)
        progress.arc_m = 2.0
        point, yaw = progress.pose_at(4.0)
        for arc, position, heading in (
                (1.0,) + progress.pose_at(1.0),  # behind
                (progress.length_m + 1, point, yaw),  # another lap
                (4.0, (point[0], point[1] + 0.5), yaw),  # off the loop
                (4.0, point, yaw + math.pi)):  # the wrong way round
            with self.assertRaises(ValueError):
                progress.rejoin(arc, position, heading)
        self.assertEqual((progress.arc_m, progress.bypassed), (2.0, []))
        progress.rejoin(4.0, point, yaw)
        self.assertEqual((progress.arc_m, progress.bypassed), (4.0, [(2.0, 4.0)]))


class Lap(unittest.TestCase):
    def assert_safe(self, scenario, result):
        """Whatever happened: forward only, bounded, clear of everything really
        there, inside the approved space, and progress that never goes back."""
        room_map, route, obstacles, _ = scenario
        static = detour.StaticSpace(room_map, OFFSET)
        self.assertGreaterEqual(result.min_clearance_m, INFLATION)
        for before, after in zip(result.trace, result.trace[1:]):
            dt = after[0] - before[0]
            dx, dy = after[1] - before[1], after[2] - before[2]
            step = math.hypot(dx, dy)
            self.assertLessEqual(step, replay.SPEED_M_S * dt + 1e-9)
            self.assertLessEqual(abs(after[3] - before[3]),
                                 replay.YAW_RATE_RAD_S * dt + 1e-9)
            self.assertGreaterEqual(dx * math.cos(after[3]) + dy * math.sin(after[3]),
                                    -1e-9)
            self.assertGreaterEqual(after[4], before[4])
            if after[5] != "track":
                self.assertGreaterEqual(static.gap(after[1:3]), OFFSET - 0.01)
            for polygon in obstacles:
                self.assertFalse(geometry.inside(after[1:3], polygon))

    def assert_stopped(self, name, direction, cause, max_looks=3):
        scenario, result = run(name, direction, max_looks)
        self.assert_safe(scenario, result)
        self.assertEqual(result.outcome, replay.STOPPED)
        self.assertTrue(result.cause.startswith(cause), result.cause)
        first_stop = next(row for row in result.trace if row[5] == "stop")
        self.assertEqual(result.arc_m, first_stop[4])  # no progress since
        self.assertEqual(result.bypassed, [])
        self.assertEqual(result.trace[-1][5], "stopped")
        return result, first_stop

    def assert_detoured(self, name, direction):
        scenario, result = run(name, direction)
        self.assert_safe(scenario, result)
        self.assertEqual((result.outcome, result.cause), (replay.COMPLETE, None))
        self.assertEqual(len(result.bypassed), 1)
        left, rejoined = result.bypassed[0]
        self.assertGreater(rejoined, left)
        self.assertLessEqual(rejoined - left, detour.Window().max_skip_m)
        self.assertLessEqual(rejoined, result.length_m)
        self.assertGreaterEqual(result.arc_m, result.length_m - 0.15)
        self.assertLess(result.wall_covered_m, result.wall_m)
        route = scenario[1]
        end = result.trace[-1]
        self.assertLessEqual(math.dist(end[1:3], route.points[0]), 0.15)
        self.assertLessEqual(abs(math.remainder(end[3] - route.headings[0], 2 * math.pi)),
                             math.radians(15))
        return scenario, result

    def test_clear_lap(self):
        for direction in ("ccw", "cw"):
            scenario, result = run("clear", direction)
            self.assert_safe(scenario, result)
            self.assertEqual(result.outcome, replay.COMPLETE)
            self.assertEqual((result.bypassed, result.events), ([], []))
            self.assertAlmostEqual(result.wall_covered_m, result.wall_m)

    def test_obstruction_is_passed_on_the_room_side(self):
        for direction in ("ccw", "cw"):
            scenario, result = self.assert_detoured("obstruction", direction)
            box = scenario[2][0]
            # It stopped short of the box and went round above it.
            stop = next(row for row in result.trace if row[5] == "stop")
            self.assertGreaterEqual(geometry.boundary_distance(stop[1:3], box), 0.6)
            self.assertGreater(max(row[2] for row in result.trace if row[5] == "detour"),
                               0.85 + INFLATION)
            self.assertAlmostEqual(result.bypassed_m, 2.2, delta=0.4)

    def test_obstruction_near_the_start(self):
        for direction in ("ccw", "cw"):
            _, result = self.assert_detoured("near-start-" + direction, direction)
            self.assertAlmostEqual(result.bypassed[0][1], result.length_m, delta=0.3)

    def test_without_looks_a_hidden_bypass_is_not_taken(self):
        for direction in ("ccw", "cw"):
            result, stop = self.assert_stopped("obstruction", direction, replay.UNVERIFIED,
                                               max_looks=0)
            self.assertLessEqual(math.dist(result.trace[-1][1:3], stop[1:3]), 1e-9)

    def test_solid_blockage(self):
        for direction in ("ccw", "cw"):
            result, stop = self.assert_stopped("blockage", direction, replay.BLOCKED)
            self.assertLessEqual(math.dist(result.trace[-1][1:3], stop[1:3]), 1e-9)

    def test_cul_de_sac_is_not_entered(self):
        for direction in ("ccw", "cw"):
            result, stop = self.assert_stopped("cul-de-sac-" + direction, direction,
                                               replay.BLOCKED)
            for row in result.trace:
                if row[0] >= stop[0]:  # it only turned where it stopped
                    self.assertLessEqual(math.dist(row[1:3], stop[1:3]), 1e-9)

    def test_occluded_bypass(self):
        for direction in ("ccw", "cw"):
            result, _ = self.assert_stopped("occluded", direction, replay.UNVERIFIED)
            for row in result.trace:
                if row[5] in ("peek", "detour"):
                    self.assertLess(row[2], 0.85)  # never into the unseen area

    def test_search_window_exceeded(self):
        room_map, route, obstacles, _ = command.load_scenario(command.SCENARIOS,
                                                              "obstruction")
        result = replay.run(room_map, route, obstacles, settings=replay.Settings(
            max_looks=0, window=detour.Window(max_states=5)))
        self.assertEqual((result.outcome, result.cause), (replay.STOPPED, replay.WINDOW))
        self.assertEqual(result.bypassed, [])


class CommandLine(unittest.TestCase):
    def call(self, *argv):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(err):
            status = command.main(list(argv), out)
        return status, out.getvalue(), err.getvalue()

    def test_writes_the_trace(self):
        with tempfile.TemporaryDirectory() as folder:
            svg, trace = os.path.join(folder, "a.svg"), os.path.join(folder, "a.json")
            status, out, _ = self.call("occluded", "--svg", svg, "--json", trace)
            self.assertEqual(status, 2)
            self.assertIn(replay.UNVERIFIED, out)
            with open(trace, encoding="utf-8") as handle:
                data = json.load(handle)
            self.assertEqual((data["scenario"], data["outcome"]), ("occluded", "stopped"))
            self.assertEqual(len(data["trace"][0]), len(data["trace_columns"]))
            with open(svg, encoding="utf-8") as handle:
                self.assertIn("<svg", handle.read())

    def test_errors(self):
        status, _, err = self.call("no-such-scenario")
        self.assertEqual(status, 1)
        self.assertIn("obstruction", err)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "bad.json")
            with open(path, "w", encoding="utf-8") as handle:
                handle.write('{"scenarios": {"x": {}}}')
            status, _, err = self.call("x", "--scenarios", path)
            self.assertEqual(status, 1)
            self.assertIn("not a scenario file", err)


if __name__ == "__main__":
    unittest.main()
