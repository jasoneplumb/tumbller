"""Tests for the route planner, progress tracking and the route command, on the
synthetic room and on rooms built here. No scan of a real place is used, and the
footprint and error values are made up: they add up, with the default standoff,
to the fixture's 0.45 m offset."""

import contextlib
import io
import json
import math
import os
import random
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import perimeter  # noqa: E402
import routeplan  # noqa: E402
from perimeter import geometry  # noqa: E402

FIXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                        "docs", "perimeter", "fixtures")
REFERENCE = os.path.join(FIXTURES, "single-room-map.json")
with open(REFERENCE, encoding="utf-8") as handle:
    FIXTURE = json.load(handle)
CLEARANCE = perimeter.Clearance(0.2, 0.1)
OFFSET = 0.45
TOLERANCE_M = 1e-4  # agreement with the reference loops: map precision


def box(x0, y0, x1, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def fixture_map(**changes):
    return perimeter.map_from_dict(dict(FIXTURE, **changes))


def room(shell, start, yaw, obstacles=(), **changes):
    return fixture_map(room_shell_xy_m=shell, confirmed_floor_xy_m=shell,
                       closed_doorway_xy_m=None, static_obstacles_xy_m=list(obstacles),
                       start_xy_m=start, start_yaw_ccw_rad=yaw, **changes)


def samples(route, step=0.01):
    for a, b in route.segments:
        count = math.ceil(math.dist(a, b) / step)
        for k in range(count):
            yield (a[0] + (b[0] - a[0]) * k / count, a[1] + (b[1] - a[1]) * k / count)


class SyntheticRoom(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map = perimeter.load_map(REFERENCE)
        cls.ccw = perimeter.plan_route(cls.map, CLEARANCE)
        cls.cw = cls.ccw.toward("cw")

    def assert_loop(self, route, reference):
        self.assertEqual(len(route.points) + 1, len(reference))
        for got, want in zip(route.points + route.points[:1], reference):
            self.assertLessEqual(math.dist(got, want), TOLERANCE_M, (got, want))

    def test_both_directions_match_the_reference_loops(self):
        self.assert_loop(self.ccw, FIXTURE["reference_loop_ccw_xy_m"])
        self.assert_loop(self.cw, FIXTURE["reference_loop_cw_xy_m"])
        self.assertAlmostEqual(self.ccw.headings[0], FIXTURE["start_yaw_ccw_rad"])
        self.assertAlmostEqual(self.cw.headings[0], FIXTURE["start_yaw_cw_rad"])
        self.assertFalse(self.ccw.needs_review)
        self.assertAlmostEqual(self.ccw.wall_covered_m, self.ccw.wall_m)

    def test_each_is_one_simple_closed_loop_over_the_same_perimeter(self):
        for route, turn in ((self.ccw, 2 * math.pi), (self.cw, -2 * math.pi)):
            self.assertTrue(geometry.is_simple(list(route.points)))
            self.assertEqual(route.segments[-1][1], route.points[0])
            self.assertAlmostEqual(sum(route.turns), turn)
            self.assertAlmostEqual(route.turns[-1], 0)  # the start is not a corner
        self.assertEqual(self.cw.segments, [(b, a) for a, b in self.ccw.segments][::-1])
        self.assertAlmostEqual(self.cw.length_m, self.ccw.length_m)
        self.assertEqual(self.cw.toward("ccw"), self.ccw)
        with self.assertRaises(perimeter.RouteError):
            self.ccw.toward("left")

    def test_clearance_and_no_crossing(self):
        walls = list(geometry.edges(self.map.shell)) + [tuple(d) for d in self.map.doorways]
        for p in samples(self.ccw):
            self.assertTrue(geometry.inside(p, self.map.floor))
            for a, b in walls:
                self.assertGreaterEqual(geometry.segment_distance(p, a, b), OFFSET - 1e-6)
            for obstacle in self.map.obstacles:
                self.assertFalse(geometry.inside(p, obstacle))
                self.assertGreaterEqual(geometry.boundary_distance(p, obstacle), OFFSET - 1e-6)
        self.assertAlmostEqual(self.ccw.min_wall_m, OFFSET)
        self.assertGreaterEqual(self.ccw.min_obstacle_m, OFFSET)

    def test_check_loop_rejects_bad_loops(self):
        for points in (
                box(0.45, -0.5, 4.55, 3.0),  # through the closed doorway wall
                box(0.45, 0.45, 4.55, 1.7),  # through the obstacle
                box(0.3, 0.3, 4.7, 2.7)):  # too close to the walls
            with self.assertRaises(perimeter.RouteError):
                perimeter.check_loop(self.map, points, OFFSET)

    def test_doorway_across_the_room_is_kept_clear(self):
        closed = fixture_map(closed_doorway_xy_m=[[2.5, 0], [2.5, 0.7]])
        route = perimeter.plan_route(closed, CLEARANCE)
        for p in samples(route):
            self.assertGreaterEqual(geometry.segment_distance(p, (2.5, 0), (2.5, 0.7)),
                                    OFFSET - 1e-6)

    def test_the_approved_map_from_the_gltf_gives_the_same_loop(self):
        review = {
            "map_id": "synthetic-notched-room", "up_axis_confirmed": True,
            "room_shell_xy_m": FIXTURE["room_shell_xy_m"],
            "closed_doorways_xy_m": [FIXTURE["closed_doorway_xy_m"]],
            "start_xy_m": FIXTURE["start_xy_m"],
            "start_yaw_ccw_rad": FIXTURE["start_yaw_ccw_rad"],
            "measurements": [{"from_xy_m": [0, 1], "to_xy_m": [5, 1], "tape_m": 5},
                             {"from_xy_m": [3, 0], "to_xy_m": [3, 4], "tape_m": 4}],
        }
        approved = perimeter.approve(perimeter.load_scene(FIXTURES), review)
        route = perimeter.plan_route(approved, CLEARANCE)
        self.assert_loop(route, FIXTURE["reference_loop_ccw_xy_m"])

    def test_a_turned_room_gives_the_turned_loop(self):
        def turn(p, angle=0.4):
            c, s = math.cos(angle), math.sin(angle)
            return [c * p[0] - s * p[1], s * p[0] + c * p[1]]

        turned = fixture_map(
            room_shell_xy_m=[turn(p) for p in FIXTURE["room_shell_xy_m"]],
            confirmed_floor_xy_m=[turn(p) for p in FIXTURE["confirmed_floor_xy_m"]],
            closed_doorway_xy_m=[turn(p) for p in FIXTURE["closed_doorway_xy_m"]],
            static_obstacles_xy_m=[[turn(p) for p in FIXTURE["static_obstacles_xy_m"][0]]],
            start_xy_m=turn(FIXTURE["start_xy_m"]),
            start_yaw_ccw_rad=FIXTURE["start_yaw_ccw_rad"] + 0.4)
        route = perimeter.plan_route(turned, CLEARANCE)
        self.assertFalse(route.needs_review)
        for got, want in zip(route.points, FIXTURE["reference_loop_ccw_xy_m"]):
            self.assertLessEqual(math.dist(got, turn(want)), 3e-4)


class Obstructions(unittest.TestCase):
    def test_an_obstacle_on_the_ring_is_bypassed_inward_and_reported(self):
        block = FIXTURE["detour_case"]["new_obstacle_xy_m"]
        # Alone: together with the fixed one the two close the gap between them.
        blocked = fixture_map(static_obstacles_xy_m=[block])
        route = perimeter.plan_route(blocked, CLEARANCE)
        self.assertTrue(route.needs_review)
        self.assertEqual(route.uncovered, ())
        [bypass] = route.bypasses
        self.assertEqual(bypass.causes, ("obstacle 0",))
        self.assertAlmostEqual(bypass.skipped_m, 1.8)  # x 1.25 to 3.05
        self.assertAlmostEqual(bypass.detour_m, 3.5)  # in to y 1.30 and back
        self.assertAlmostEqual(bypass.wall_from[0], 1.25)
        self.assertAlmostEqual(bypass.wall_to[0], 3.05)
        self.assertEqual((bypass.wall_from[1], bypass.wall_to[1]), (0, 0))
        self.assertLess(route.wall_covered_m, route.wall_m - 0.5)
        for p in samples(route):
            self.assertFalse(geometry.inside(p, block))
            self.assertGreaterEqual(geometry.boundary_distance(p, block), OFFSET - 1e-6)
        self.assertEqual(route.toward("cw").points[1:], route.points[:0:-1])

    def test_exclusions_are_kept_clear_too(self):
        excluded = fixture_map(exclusions_xy_m=[box(2.5, 3.8, 3, 4)])
        route = perimeter.plan_route(excluded, CLEARANCE)
        self.assertEqual([b.causes for b in route.bypasses], [("exclusion 0",)])
        self.assertGreaterEqual(route.min_obstacle_m, OFFSET - 1e-6)

    def test_standoff_larger_than_a_narrow_aisle_reports_the_wall_left_out(self):
        # Two 3 m squares joined by a passage 0.7 m wide, less than twice 0.45.
        shell = [[0, 0], [3, 0], [3, 1], [5, 1], [5, 0], [8, 0], [8, 3], [5, 3],
                 [5, 1.7], [3, 1.7], [3, 3], [0, 3]]
        aisle = room(shell, [0.45, 1.5], -math.pi / 2)
        route = perimeter.plan_route(aisle, CLEARANCE)
        self.assertTrue(route.needs_review)
        self.assertLess(max(p[0] for p in route.points), 3)
        self.assertGreater(sum(u.length_m for u in route.uncovered), 10)
        # With less standoff the passage is wide enough and nothing is left out.
        narrow = perimeter.Clearance(0.2, 0.1, 0.0)
        wide = room(shell, [0.3, 1.5], -math.pi / 2)
        route = perimeter.plan_route(wide, narrow)
        self.assertFalse(route.needs_review)
        self.assertGreater(max(p[0] for p in route.points), 7)

    def test_a_loop_that_cannot_be_made_is_refused(self):
        with self.assertRaisesRegex(perimeter.RouteError, "no space"):
            perimeter.plan_route(fixture_map(), perimeter.Clearance(0.2, 0.1, 2.0))
        with self.assertRaisesRegex(perimeter.RouteError, "from the loop"):
            perimeter.plan_route(fixture_map(start_xy_m=[2, 2]), CLEARANCE)
        with self.assertRaisesRegex(perimeter.RouteError, "straight loop"):
            perimeter.plan_route(fixture_map(start_xy_m=[0.45, 0.6]), CLEARANCE)
        with self.assertRaisesRegex(perimeter.RouteError, "heads"):
            perimeter.plan_route(fixture_map(start_yaw_ccw_rad=math.pi / 2), CLEARANCE)

    def test_random_obstacles_never_yield_an_unclear_loop(self):
        rng = random.Random(10)
        planned = 0
        for number in range(40):
            blocks = []
            for _ in range(rng.randint(1, 3)):
                x, y = rng.uniform(1, 4.5), rng.uniform(0, 3.5)
                w, h, turn = rng.uniform(0.05, 0.8), rng.uniform(0.05, 0.8), rng.uniform(0, 3)
                blocks.append([[x + u * math.cos(turn) - v * math.sin(turn),
                                y + u * math.sin(turn) + v * math.cos(turn)]
                               for u, v in ((0, 0), (w, 0), (w, h), (0, h))])
            if number % 2:  # on a grid, so that edges coincide
                blocks = [[[round(c * 20) / 20 for c in p] for p in b] for b in
                          [box(b[0][0], b[0][1], b[0][0] + 0.4, b[0][1] + 0.3) for b in blocks]]
            try:
                route = perimeter.plan_route(fixture_map(static_obstacles_xy_m=blocks),
                                             CLEARANCE)
            except perimeter.RouteError:
                continue
            planned += 1
            self.assertGreaterEqual(route.min_obstacle_m, OFFSET - 1e-5)
            self.assertGreaterEqual(route.min_wall_m, OFFSET - 1e-5)
            self.assertTrue(all(b.causes for b in route.bypasses), number)
        self.assertGreater(planned, 15)

    def test_clearance_values_are_checked(self):
        for values in ((0, 0.1), (0.2, -0.1), (0.2, 0.1, float("nan"))):
            with self.assertRaises(perimeter.RouteError):
                perimeter.Clearance(*values)
        self.assertEqual(CLEARANCE.standoff_m, 0.15)


class OrderedProgress(unittest.TestCase):
    def setUp(self):
        self.route = perimeter.plan_route(fixture_map(), CLEARANCE)

    def drive(self, progress, route):
        for p in samples(route, 0.05):
            progress.update(p, route.headings[0])
            self.assertTrue(progress.on_route)

    def test_one_full_lap_completes_in_either_direction(self):
        for direction in ("ccw", "cw"):
            route = self.route.toward(direction)
            progress = perimeter.Progress(route)
            self.drive(progress, route)
            progress.update(route.points[0], route.headings[0])
            self.assertTrue(progress.complete, direction)
            self.assertGreaterEqual(progress.arc_m, route.length_m - 1e-9)

    def test_near_the_start_early_in_the_lap_neither_jumps_nor_completes(self):
        progress = perimeter.Progress(self.route)
        start, yaw = self.route.points[0], self.route.headings[0]
        # Just behind the start is also the end of the loop.
        for p in (start, (start[0], start[1] + 0.1), (start[0], start[1] - 0.1)):
            progress.update(p, yaw)
            self.assertFalse(progress.complete)
            self.assertLessEqual(progress.arc_m, 0.1 + 1e-9)

    def test_a_parallel_or_later_segment_does_not_take_progress(self):
        # A slot in the north wall: its two sides are close, parallel loop
        # segments far apart along the lap.
        shell = [[0, 0], [5, 0], [5, 3], [3.05, 3], [3.05, 1.5], [2.95, 1.5], [2.95, 3],
                 [0, 3]]
        slot = room(shell, [0.45, 1.5], -math.pi / 2)
        route = perimeter.plan_route(slot, CLEARANCE)
        progress = perimeter.Progress(route)
        for p in samples(route, 0.05):
            if p[0] > 3.4 and p[1] > 2.5:  # on the way to the slot's east side
                break
            progress.update(p)
        before = progress.arc_m
        progress.update((2.5, 1.8))  # the west side, reached later in the lap
        self.assertFalse(progress.on_route)
        self.assertEqual(progress.arc_m, before)

    def test_progress_never_goes_back(self):
        progress = perimeter.Progress(self.route)
        progress.update((0.45, 1.3))
        progress.update((0.45, 1.5))
        self.assertAlmostEqual(progress.arc_m, 0.25)

    def test_finishing_needs_the_heading(self):
        progress = perimeter.Progress(self.route)
        self.drive(progress, self.route)
        progress.complete = False
        progress.update(self.route.points[0])
        progress.update(self.route.points[0], self.route.headings[0] + math.pi / 2)
        self.assertFalse(progress.complete)


class Command(unittest.TestCase):
    ARGS = ["--footprint-radius", "0.2", "--error-allowance", "0.1"]

    def run_command(self, *extra, map_path=REFERENCE):
        out, errors = io.StringIO(), io.StringIO()
        with contextlib.redirect_stderr(errors):
            status = routeplan.main([map_path] + self.ARGS + list(extra), out=out)
        return status, out.getvalue() + errors.getvalue()

    def test_writes_the_route_and_the_preview(self):
        with tempfile.TemporaryDirectory() as folder:
            path, svg = os.path.join(folder, "route.json"), os.path.join(folder, "r.svg")
            status, text = self.run_command("--out", path, "--svg", svg)
            self.assertEqual(status, 0, text)
            self.assertIn("requested 0.450 m, effective 0.450 m", text)
            with open(path, encoding="utf-8") as handle:
                data = json.load(handle)
            self.assertEqual(data["cw"]["loop_xy_m"], data["ccw"]["loop_xy_m"][::-1])
            self.assertEqual(data["bypasses"], [])
            with open(svg, encoding="utf-8") as handle:
                self.assertIn("effective 0.45 m", handle.read())

    def test_a_bypass_is_written_only_when_accepted(self):
        with tempfile.TemporaryDirectory() as folder:
            map_path = os.path.join(folder, "map.json")
            perimeter.save_map(fixture_map(exclusions_xy_m=[box(2.5, 3.8, 3, 4)]), map_path)
            path, svg = os.path.join(folder, "route.json"), os.path.join(folder, "r.svg")
            status, text = self.run_command("--out", path, "--svg", svg, map_path=map_path)
            self.assertEqual(status, 2, text)
            self.assertIn("bypass round exclusion 0", text)
            self.assertFalse(os.path.exists(path))
            self.assertTrue(os.path.exists(svg))
            status, text = self.run_command("--out", path, "--accept-bypass",
                                            map_path=map_path)
            self.assertEqual(status, 0, text)
            self.assertTrue(os.path.exists(path))

    def test_failures_are_reported(self):
        status, text = self.run_command("--standoff", "2")
        self.assertEqual(status, 1)
        self.assertIn("no space", text)
        status, _ = self.run_command(map_path=os.path.join(FIXTURES, "missing.json"))
        self.assertEqual(status, 1)


if __name__ == "__main__":
    unittest.main()
