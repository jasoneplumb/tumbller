"""Tests for the survey, the approved map and the map command, on the synthetic
room and on boxes built here. No scan of a real place is used."""

import contextlib
import io
import json
import math
import os
import random
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mapimport  # noqa: E402
import perimeter  # noqa: E402
from perimeter import geometry  # noqa: E402

FIXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                        "docs", "perimeter", "fixtures")
REFERENCE = os.path.join(FIXTURES, "single-room-map.json")
SHELL = [[0, 0], [5, 0], [5, 4], [1.2, 4], [1.2, 3.2], [0, 3.2]]


def review(**changes):
    """The operator's review of the synthetic room. The tape values are made
    up to match it."""
    result = {
        "map_id": "synthetic-notched-room",
        "up_axis_confirmed": True,
        "room_shell_xy_m": SHELL,
        "closed_doorways_xy_m": [[[2.2, 0], [3.15, 0]]],
        "start_xy_m": [0.45, 1.55],
        "start_yaw_ccw_rad": -math.pi / 2,
        "measurements": [
            {"from_xy_m": [0, 1], "to_xy_m": [5, 1], "tape_m": 5.02},
            {"from_xy_m": [3, 0], "to_xy_m": [3, 4], "tape_m": 3.98},
        ],
    }
    result.update(changes)
    return result


def quad(a, b, c, d):
    return [(a, b, c), (a, c, d)]


def level(x0, y0, x1, y1, z):
    """A horizontal rectangle, given in map coordinates, as glTF triangles."""
    return quad((x0, z, -y0), (x1, z, -y0), (x1, z, -y1), (x0, z, -y1))


def upright(a, b, low, high):
    return quad((a[0], low, -a[1]), (b[0], low, -b[1]), (b[0], high, -b[1]), (a[0], high, -a[1]))


def scene_of(*triangles):
    return perimeter.Scene([perimeter.Part("test", [t for group in triangles for t in group])],
                           "0" * 64)


SQUARE = [[0, 0], [2, 0], [2, 2], [0, 2]]
ROOM = [[0, 0], [4, 0], [4, 4], [0, 4]]


def solid(x0, y0, x1, y1, height=0.8):
    """A box standing on the floor, in map coordinates. Boxes built from the
    same corner coordinates share their mesh vertices, as in a scan."""
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    result = level(x0, y0, x1, y1, height)
    for a, b in zip(corners, corners[1:] + corners[:1]):
        result += upright(a, b, 0, height)
    return result


def square_review(**changes):
    result = review(room_shell_xy_m=SQUARE, closed_doorways_xy_m=[], start_xy_m=[0.5, 0.5],
                    measurements=[{"from_xy_m": [0, 0], "to_xy_m": [2, 0], "tape_m": 2},
                                  {"from_xy_m": [0, 0], "to_xy_m": [0, 2], "tape_m": 2}])
    result.update(changes)
    return result


class SyntheticRoom(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = perimeter.load_scene(FIXTURES)
        cls.reference = perimeter.load_map(REFERENCE)

    def test_survey_finds_floor_walls_doorway_and_obstruction(self):
        room = perimeter.survey(self.scene)
        self.assertAlmostEqual(room.floor_elevation, 0)
        self.assertEqual([round(item.elevation, 3) for item in room.levels], [0, 0.5])
        self.assertAlmostEqual(room.levels[0].area, 19.04, places=3)
        shell, holes = perimeter.outline(room.floor)
        self.assertEqual((shell, holes), (self.reference.shell, []))
        self.assertEqual(perimeter.footprints(room, shell), self.reference.obstacles)
        self.assertEqual({height for height, _, _ in room.walls}, {0.3, 1.0, 1.8})
        south = [sorted((a[0], b[0])) for _, a, b in room.walls
                 if abs(a[1]) < 1e-6 and abs(b[1]) < 1e-6]
        self.assertTrue(south)
        self.assertFalse([s for s in south if s[0] < 3.1 and s[1] > 2.25])

    def test_approved_map_agrees_with_the_reference(self):
        room_map = perimeter.approve(self.scene, review())
        for name in ("map_id", "shell", "floor", "doorways", "obstacles", "exclusions",
                     "start_xy", "start_yaw_ccw", "floor_elevation"):
            with self.subTest(name=name):
                self.assertEqual(getattr(room_map, name), getattr(self.reference, name))
        self.assertAlmostEqual(room_map.start_yaw_cw, math.pi / 2)
        self.assertEqual(room_map.source_sha256, self.scene.sha256)
        self.assertTrue(room_map.checks["scale"]["passed"])
        self.assertTrue(room_map.checks["up_axis"]["confirmed"])
        self.assertEqual(room_map.transform,
                         [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])

    def test_saved_map_has_the_reference_keys_and_loads_back(self):
        room_map = perimeter.approve(self.scene, review())
        with tempfile.TemporaryDirectory() as root:
            path = os.path.join(root, "map.json")
            perimeter.save_map(room_map, path)
            with open(path) as handle:
                saved = json.load(handle)
            again = perimeter.load_map(path)
        with open(REFERENCE) as handle:
            reference = json.load(handle)
        for key in ("map_id", "map_frame", "floor_elevation_m", "room_shell_xy_m",
                    "confirmed_floor_xy_m", "closed_doorway_xy_m", "static_obstacles_xy_m",
                    "start_xy_m", "start_yaw_ccw_rad", "start_yaw_cw_rad"):
            with self.subTest(key=key):
                self.assertEqual(saved[key], reference[key])
        self.assertEqual(again.shell, room_map.shell)
        self.assertEqual(json.loads(json.dumps(again.to_dict())), saved)

    def test_origin_and_scale_corrections_move_the_room(self):
        room = perimeter.survey(self.scene, perimeter.Frame(scale=2.0, origin_xy=(1, 1)))
        shell, _ = perimeter.outline(room.floor)
        self.assertEqual((shell[0], max(shell)), ((-1, -1), (9, 7)))

    def test_flipped_up_axis_is_not_silently_accepted(self):
        with self.assertRaises((perimeter.MapError, perimeter.SurveyError)):
            perimeter.approve(self.scene, review(up_axis="+z"))

    def test_approval_refuses_an_incomplete_or_wrong_review(self):
        one_way = [{"from_xy_m": [0, 1], "to_xy_m": [5, 1], "tape_m": 5},
                   {"from_xy_m": [0, 2], "to_xy_m": [5, 2], "tape_m": 5}]
        wrong = [dict(one_way[0]), {"from_xy_m": [3, 0], "to_xy_m": [3, 4], "tape_m": 4.2}]
        for pattern, changes in (
                ("up_axis_confirmed", {"up_axis_confirmed": False}),
                ("not collinear", {"measurements": one_way}),
                ("scale check failed", {"measurements": wrong}),
                ("unknown review keys: exclusion_xy_m", {"exclusion_xy_m": []}),
                ("map_id", {"map_id": None}),
                ("start_xy_m", {"start_xy_m": None}),
                ("start is not on", {"start_xy_m": [0.5, 3.6], "closed_doorways_xy_m": []}),
                ("inside an obstacle", {"start_xy_m": [3.7, 1.7]}),
                ("not a simple polygon", {"room_shell_xy_m": [[0, 0], [1, 1], [1, 0], [0, 1]]}),
                ("leaves the room shell", {"confirmed_floor_xy_m": [[0, 0], [6, 0], [6, 3]]}),
                ("its ends must be on", {"closed_doorways_xy_m": [[[1, 1], [2, 1]]]}),
                ("no floor under", {"room_shell_xy_m": [[0, 0], [5, 0], [5, 4], [0, 4]]}),
                ("no detected footprint", {"dismissed_footprints_xy_m": [[1, 1]]}),
                ("height_band_m", {"height_band_m": [0.5, 0.1]}),
        ):
            with self.subTest(pattern=pattern):
                with self.assertRaisesRegex(perimeter.MapError, pattern):
                    perimeter.approve(self.scene, review(**changes))

    def test_unsupported_floor_can_be_excluded(self):
        notch = [[0, 3.2], [1.2, 3.2], [1.2, 4], [0, 4]]
        room_map = perimeter.approve(self.scene, review(
            room_shell_xy_m=[[0, 0], [5, 0], [5, 4], [0, 4]], exclusions_xy_m=[notch]))
        self.assertEqual(len(room_map.exclusions), 1)

    def test_operator_adds_and_dismisses_obstacles(self):
        added = [[2, 2], [2.2, 2], [2.2, 2.2], [2, 2.2]]
        room_map = perimeter.approve(self.scene, review(
            added_obstacles_xy_m=[added], dismissed_footprints_xy_m=[[3.7, 1.7]]))
        self.assertEqual(room_map.obstacles, [[tuple(p) for p in added]])
        self.assertEqual(room_map.checks["dismissed_footprints_xy_m"], self.reference.obstacles)


class Rooms(unittest.TestCase):
    def test_doorway_closure_cuts_off_the_floor_beyond_it(self):
        """The floor runs on through a doorway into a passage."""
        scene = scene_of(level(0, 0, 2, 2, 0), level(0.5, 2, 1.5, 3, 0))
        traced = [[0, 0], [2, 0], [2, 2], [1.5, 2], [1.5, 3], [0.5, 3], [0.5, 2], [0, 2]]
        self.assertEqual(len(perimeter.outline(perimeter.survey(scene).floor)[0]), len(traced))
        for door in ([[0.5, 2], [1.5, 2]], [[1.5, 2], [0.5, 2]]):
            room_map = perimeter.approve(scene, square_review(
                room_shell_xy_m=traced, closed_doorways_xy_m=[door]))
            self.assertEqual(geometry.signed_area(room_map.shell), 4)
            self.assertEqual(room_map.floor, room_map.shell)

    def test_floor_is_chosen_below_the_ceiling_and_above_stray_triangles(self):
        scene = scene_of(level(0, 0, 2, 2, 1.0), level(0, 0, 2, 2, 3.4),
                         level(0, 0, 0.2, 0.2, 0.2), level(0.5, 0.5, 1, 1, 1.7))
        self.assertAlmostEqual(perimeter.survey(scene).floor_elevation, 1.0)
        self.assertAlmostEqual(perimeter.survey(scene, floor_elevation=3.4).floor_elevation, 3.4)
        with self.assertRaisesRegex(perimeter.SurveyError, "no horizontal surface at"):
            perimeter.survey(scene, floor_elevation=2.0)

    def test_rising_surfaces_do_not_chain_into_the_floor(self):
        """Steps 3 cm apart, each larger than the last, which would drag a
        running average upwards."""
        steps = [level(i, 0, i + 1, 2 ** i / 8, 0.029 * i) for i in range(6)]
        room = perimeter.survey(scene_of(*steps), floor_elevation=0.0145)
        self.assertEqual(len(room.levels), 3)
        self.assertTrue(all(b.elevation - a.elevation > 0.03
                            for a, b in zip(room.levels, room.levels[1:])))
        self.assertEqual(max(p[0] for t in room.floor for p in t), 2)

    def test_a_noisy_floor_is_one_floor(self):
        scene = scene_of(level(0, 0, 1, 2, 0.0), level(1, 0, 1.5, 2, 0.02),
                         level(1.5, 0, 2, 2, 0.035))
        shell, holes = perimeter.outline(perimeter.survey(scene).floor)
        self.assertEqual((shell, holes), (geometry.normalise(SQUARE), []))

    def noisy_floor(self, noise, tilt_deg=1.0, size=(5, 4), step=0.25):
        """A floor of small squares with seeded height noise and a slight tilt
        along x, plus a ceiling."""
        rng = random.Random(7)
        slope = math.tan(math.radians(tilt_deg))
        squares = []
        for i in range(int(size[0] / step)):
            for j in range(int(size[1] / step)):
                x = i * step
                squares += level(x, j * step, x + step, (j + 1) * step,
                                 slope * (x + step / 2) + rng.uniform(-noise, noise))
        return scene_of(squares, level(0, 0, size[0], size[1], 2.5))

    def test_a_noisy_tilted_floor_is_recovered_in_one_piece(self):
        room = perimeter.survey(self.noisy_floor(0.02))
        shell, holes = perimeter.outline(room.floor)
        self.assertEqual((shell, holes), (geometry.normalise([[0, 0], [5, 0], [5, 4], [0, 4]]), []))
        self.assertLess(abs(room.floor_elevation - math.tan(math.radians(1)) * 2.5), 0.01)
        self.assertAlmostEqual(room.floor_tilt_deg, 1.0, delta=0.2)
        self.assertTrue(0.005 < room.floor_spread < 0.02)
        self.assertGreater(room.floor_tolerance, perimeter.scan.FLOOR_TOLERANCE_M)
        self.assertFalse(room.tolerance_limited)

    def test_a_separate_surface_near_the_floor_height_is_not_floor(self):
        scene = scene_of(level(0, 0, 4, 4, 0.0), level(6, 0, 7, 1, 0.05))
        room = perimeter.survey(scene)
        self.assertEqual(max(p[0] for t in room.floor for p in t), 4)
        self.assertEqual((room.floor_spread, room.floor_tolerance), (0.0, perimeter.scan.FLOOR_TOLERANCE_M))

    def test_a_floor_noisier_than_the_limit_says_so(self):
        room = perimeter.survey(self.noisy_floor(0.09, tilt_deg=0))
        self.assertTrue(room.tolerance_limited)
        self.assertEqual(room.floor_tolerance, perimeter.scan.FLOOR_TOLERANCE_MAX_M)

    def test_a_floor_tilted_past_the_limit_is_not_fitted(self):
        """The plane fit is refused, the floor is taken as level, and only a
        part of the sloping surface is supported: the preview shows it."""
        scene = self.noisy_floor(0.02, tilt_deg=5)
        room = perimeter.survey(scene)
        self.assertEqual(room.floor_tilt_deg, 0)
        self.assertLess(len(room.floor), len(perimeter.survey(self.noisy_floor(0.02)).floor) / 4)

    def test_levels_holding_floor_are_marked_not_those_merely_near_it(self):
        """A floor over two levels, and a shelf level between the support
        tolerance and the floor that holds none of it."""
        rng = random.Random(3)
        squares = []
        for i in range(16):
            for j in range(16):
                squares += level(i / 4, j / 4, (i + 1) / 4, (j + 1) / 4, rng.uniform(-0.025, 0.025))
        scene = scene_of(squares, level(6, 0, 7, 1, 0.045))
        room = perimeter.survey(scene)
        self.assertGreater(room.floor_tolerance, 0.03)
        shelf = min(range(len(room.levels)), key=lambda i: abs(room.levels[i].elevation - 0.045))
        self.assertLess(abs(room.levels[shelf].elevation - room.floor_elevation),
                        room.floor_tolerance + 0.03)
        self.assertNotIn(shelf, room.floor_levels)
        self.assertGreater(len(room.floor_levels), 1)
        self.assertEqual(max(p[0] for t in room.floor for p in t), 4)

    def test_raised_patch_inside_the_tolerance_is_floor_and_a_box_on_it_is_not(self):
        """A noisy floor widens the support tolerance past the band's lower
        edge. A level patch between the two is floor, so it gives no
        footprint; a box standing on it does."""
        rng = random.Random(5)
        squares = []
        for i in range(16):
            for j in range(16):
                if 4 <= i < 8 and 4 <= j < 8:
                    continue  # the patch is here
                squares += level(i / 4, j / 4, (i + 1) / 4, (j + 1) / 4, rng.uniform(-0.03, 0.03))
        patch = 0.04
        box = level(1.25, 1.25, 1.75, 1.75, patch + 0.8)
        corners = [(1.25, 1.25), (1.75, 1.25), (1.75, 1.75), (1.25, 1.75)]
        for a, b in zip(corners, corners[1:] + corners[:1]):
            box += upright(a, b, patch, patch + 0.8)
        flat = scene_of(squares, level(1, 1, 2, 2, patch))
        room = perimeter.survey(flat)
        self.assertGreater(room.floor_tolerance, patch)
        self.assertGreater(patch, perimeter.scan.HEIGHT_BAND_M[0])
        shell, holes = perimeter.outline(room.floor)
        self.assertEqual(holes, [])
        self.assertEqual(perimeter.footprints(room, shell), [])
        room = perimeter.survey(scene_of(squares, level(1, 1, 2, 2, patch), box))
        found = perimeter.footprints(room, shell)
        self.assertEqual(len(found), 1)
        xs = [p[0] for p in found[0]]
        ys = [p[1] for p in found[0]]
        self.assertEqual((min(xs), max(xs), min(ys), max(ys)), (1.25, 1.75, 1.25, 1.75))

    def test_named_level_does_not_exempt_a_separate_surface_near_it(self):
        """With --floor, every flat triangle within 3 cm joins the floor
        list; only the connected stretch is exempt from being an obstacle."""
        shelf = level(6, 0, 7, 1, 0.025) + upright((6, 0), (7, 0), 0.025, 0.6)
        room = perimeter.survey(scene_of(level(0, 0, 4, 4, 0), shelf), floor_elevation=0)
        self.assertEqual(len(room.floor_members), 2)  # the floor's two triangles, not the shelf's
        self.assertNotEqual(perimeter.footprints(room, [[0, 0], [8, 0], [8, 4], [0, 4]]), [])

    def test_inspect_reports_the_height_band(self):
        status, out, _ = run("inspect", FIXTURES)
        self.assertEqual(status, 0)
        self.assertIn("height band: 0.02 to 0.6 m above the floor", out)

    def rough_floor_with_box(self):
        """A floor noisy enough for a tolerance past the fixed 2 cm edge, with
        ramps of rough near-floor geometry (too tilted to be floor, and lower
        than the tolerance) and a box."""
        floor = self.noisy_floor(0.04, tilt_deg=0).parts[0].triangles
        ramps = []
        for x in (0.5, 1.0, 3.5, 4.0):
            ramps += quad((x, 0.0, -0.5), (x + 0.25, 0.06, -0.5),
                          (x + 0.25, 0.06, -0.75), (x, 0.0, -0.75))
        box = level(2, 2, 2.5, 2.5, 0.8)
        corners = [(2, 2), (2.5, 2), (2.5, 2.5), (2, 2.5)]
        for a, b in zip(corners, corners[1:] + corners[:1]):
            box += upright(a, b, 0.0, 0.8)
        return scene_of(floor, ramps, box)

    def test_the_default_band_starts_at_a_rough_floors_tolerance(self):
        scene = self.rough_floor_with_box()
        room = perimeter.survey(scene)
        low, high = perimeter.scan.default_band(room)
        self.assertGreater(room.floor_tolerance, perimeter.scan.FLOOR_TOLERANCE_M)
        self.assertEqual((low, high), (room.floor_tolerance, perimeter.scan.HEIGHT_BAND_M[1]))
        shell, _ = perimeter.outline(room.floor)
        found = perimeter.footprints(room, shell)
        self.assertEqual(len(found), 1)
        xs = [p[0] for p in found[0]]
        ys = [p[1] for p in found[0]]
        self.assertEqual((min(xs), max(xs), min(ys), max(ys)), (2, 2.5, 2, 2.5))
        # A band given is used as given: from 2 cm the ramps are obstacles too.
        self.assertGreater(len(perimeter.footprints(room, shell, (0.02, 0.6))), 1)

    def test_inspect_says_when_the_band_was_raised_and_the_review_records_it(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        source = os.path.join(root.name, "rough.glb")
        write_glb(source, self.rough_floor_with_box().parts[0].triangles)
        status, out, _ = run("inspect", source, "--review-out",
                             os.path.join(root.name, "review.json"))
        self.assertEqual(status, 0)
        self.assertRegex(out, r"height band: 0\.0[5-8]\d* to 0\.6 m")
        self.assertIn("is not reported as an obstacle", out)
        with open(os.path.join(root.name, "review.json")) as handle:
            recorded = json.load(handle)["height_band_m"]
        self.assertGreater(recorded[0], perimeter.scan.HEIGHT_BAND_M[0])
        self.assertEqual(recorded[1], 0.6)
        # A review without the band gets the same default, so the map matches.
        with open(os.path.join(root.name, "review.json")) as handle:
            filled = json.load(handle)
        filled.update(map_id="rough", up_axis_confirmed=True, start_xy_m=[1, 1],
                      start_yaw_ccw_rad=0.0, measurements=[
                          {"from_xy_m": [0, 1], "to_xy_m": [5, 1], "tape_m": 5.0},
                          {"from_xy_m": [3, 0], "to_xy_m": [3, 4], "tape_m": 4.0}])
        scene = perimeter.load_scene(source)
        recorded_map = perimeter.approve(scene, filled)
        del filled["height_band_m"]
        omitted_map = perimeter.approve(scene, filled)
        self.assertEqual(len(recorded_map.obstacles), 1)
        self.assertEqual(omitted_map.obstacles, recorded_map.obstacles)
        self.assertEqual(omitted_map.checks["height_band_m"], recorded)
        status, out, _ = run("inspect", source, "--band", "0.02", "0.6")
        self.assertIn("height band: 0.02 to 0.6 m", out)
        self.assertNotIn("not reported as an obstacle", out)
        self.assertGreater(out.count("obstacle footprint"), 1)
        status, _, err = run("inspect", source, "--band", "0.5", "0.1")
        self.assertEqual(status, 1)
        self.assertIn("--band", err)

    def test_a_fitted_floor_is_found_again_from_its_elevation(self):
        scene = self.noisy_floor(0.02, tilt_deg=2.5)
        room = perimeter.survey(scene)
        elevation = round(room.floor_elevation, 4)
        again = perimeter.survey(scene, floor_elevation=elevation, fitted=True)
        self.assertEqual(sorted(again.floor), sorted(room.floor))
        self.assertTrue(again.floor_fitted)
        named = perimeter.survey(scene, floor_elevation=elevation)
        self.assertFalse(named.floor_fitted)
        self.assertLess(len(named.floor), len(room.floor))  # a level, taken as level

    def test_inspect_then_approve_on_a_noisy_tilted_floor(self):
        """`approve` fits the floor again from the review, so the floor that
        `inspect` showed in one piece is the floor under the approved shell."""
        with tempfile.TemporaryDirectory() as root:
            source = os.path.join(root, "noisy.glb")
            write_glb(source, self.noisy_floor(0.02, tilt_deg=2.5).parts[0].triangles)
            path = os.path.join(root, "review.json")
            status, out, _ = run("inspect", source, "--review-out", path)
            self.assertEqual(status, 0)
            # The floor spans several levels, and each is marked.
            self.assertGreater(sum("<- floor" in line for line in out.splitlines()), 1)
            with open(path) as handle:
                filled = json.load(handle)
            self.assertEqual(filled["floor_fit"], "plane")
            filled.update(map_id="noisy", up_axis_confirmed=True, start_xy_m=[1, 1],
                          start_yaw_ccw_rad=0.0, measurements=[
                              {"from_xy_m": [0, 1], "to_xy_m": [5, 1], "tape_m": 5.0},
                              {"from_xy_m": [3, 0], "to_xy_m": [3, 4], "tape_m": 4.0}])
            scene = perimeter.load_scene(source)
            room_map = perimeter.approve(scene, filled)
            self.assertEqual(room_map.shell, geometry.normalise([[0, 0], [5, 0], [5, 4], [0, 4]]))
            # Taken as a level, the same elevation supports only part of the shell.
            with self.assertRaisesRegex(perimeter.MapError, "no floor under"):
                perimeter.approve(scene, dict(filled, floor_fit="level"))
            with self.assertRaisesRegex(perimeter.MapError, "floor_fit"):
                perimeter.approve(scene, dict(filled, floor_fit="sloped"))

    def test_inspect_reports_the_floor_spread_and_tilt(self):
        out = io.StringIO()
        with tempfile.TemporaryDirectory() as root:
            mapimport.main(["inspect", FIXTURES, "--svg", os.path.join(root, "a.svg")], out)
        self.assertIn("height spread 0.0 mm, tilt 0.00 deg", out.getvalue())

    def test_missing_floor_and_implausible_scale(self):
        with self.assertRaisesRegex(perimeter.SurveyError, "floor"):
            perimeter.survey(scene_of(upright((0, 0), (2, 0), 0, 2)))
        with self.assertRaisesRegex(perimeter.SurveyError, "scale"):
            perimeter.survey(scene_of(level(0, 0, 500, 400, 0)))

    def test_narrow_legs_and_single_faces_are_kept(self):
        """A table: four 2 cm legs under a top above the height band. And a
        thin panel with no depth at all."""
        legs = []
        for x, y in ((0.8, 0.8), (1.2, 0.8), (0.8, 1.2), (1.2, 1.2)):
            legs += upright((x, y), (x + 0.02, y), 0, 0.7)
            legs += upright((x + 0.02, y), (x + 0.02, y + 0.02), 0, 0.7)
        room = perimeter.survey(scene_of(level(0, 0, 2, 2, 0), legs,
                                         level(0.8, 0.8, 1.22, 1.22, 0.72),
                                         upright((1.6, 0.4), (1.6, 0.6), 0.1, 0.3)))
        boxes = perimeter.footprints(room, geometry.normalise(SQUARE))
        self.assertEqual(len(boxes), 5)
        self.assertTrue(all(geometry.signed_area(box) > 0 for box in boxes))

    def test_an_l_shaped_wall_joined_to_a_box_keeps_its_shape(self):
        """One connected mesh: the convex hull of the three boxes would cover
        the floor in the crook of the L."""
        room = perimeter.survey(scene_of(
            level(0, 0, 4, 4, 0), solid(1, 1, 3, 1.1), solid(1, 1.1, 1.1, 3),
            solid(2.5, 1.1, 3, 1.6)))
        shell = geometry.normalise(ROOM)
        [wall] = perimeter.footprints(room, shell)
        self.assertEqual(wall, geometry.normalise(
            [(1, 1), (3, 1), (3, 1.6), (2.5, 1.6), (2.5, 1.1), (1.1, 1.1), (1.1, 3), (1, 3)]))
        self.assertTrue(geometry.is_simple(wall))
        for free in ((2, 2), (1.5, 1.5), (2.2, 1.5), (3.5, 1.2)):
            self.assertFalse(geometry.contains(wall, free), free)

    def test_an_open_face_does_not_spoil_a_box_on_the_same_row(self):
        room = perimeter.survey(scene_of(
            level(0, 0, 4, 4, 0), solid(1, 1, 2, 1.5), upright((3, 1.2), (3, 1.4), 0, 0.8),
            upright((1.2, 2.5), (1.8, 2.5), 0, 0.8)))
        pieces = perimeter.footprints(room, geometry.normalise(ROOM))
        box = [p for p in pieces if geometry.inside((1.5, 1.25), p)]
        self.assertEqual(box, [geometry.normalise([(1, 1), (2, 1), (2, 1.5), (1, 1.5)])])
        self.assertTrue(any(geometry.inside((3, 1.3), p) or geometry.boundary_distance((3, 1.3), p) < 0.06
                            for p in pieces))

    def test_a_face_sharing_a_corner_with_a_box_is_kept_beyond_the_box(self):
        room = perimeter.survey(scene_of(
            level(0, 0, 4, 4, 0), solid(1, 1, 2, 1.5), upright((2, 1.5), (2, 3), 0, 0.8)))
        pieces = perimeter.footprints(room, geometry.normalise(ROOM))
        self.assertTrue(any(geometry.inside((2, 2.5), p) or geometry.boundary_distance((2, 2.5), p) < 0.06
                            for p in pieces))

    def test_a_ring_of_walls_is_cut_so_that_the_floor_inside_is_not_covered(self):
        room = perimeter.survey(scene_of(
            level(0, 0, 4, 4, 0), solid(1, 1, 3, 1.1), solid(1, 2.9, 3, 3),
            solid(1, 1.1, 1.1, 2.9), solid(2.9, 1.1, 3, 2.9)))
        pieces = perimeter.footprints(room, geometry.normalise(ROOM))
        self.assertTrue(len(pieces) > 1)
        self.assertAlmostEqual(sum(geometry.signed_area(p) for p in pieces), 2 * 0.2 + 2 * 1.8 * 0.1)
        for piece in pieces:
            self.assertTrue(geometry.is_simple(piece))
            self.assertFalse(geometry.inside((2, 2), piece))
        self.assertFalse(any(geometry.inside((2, 2), p) for p in pieces))

    def test_floor_between_inward_walls_and_a_box_stays_free(self):
        """A scanned room: single wall faces that look into it, with gaps,
        standing inside a shell drawn a little outside them, and a closed box.
        Pairing a wall face with the box, or with the opposite wall, would
        fill the floor between them."""
        walls = []
        for a, b in (((0.2, 0.2), (0.2, 2.6)), ((0.2, 3.0), (0.2, 3.8)),
                     ((0.2, 3.8), (1.0, 3.8)), ((1.4, 3.8), (3.8, 3.8)),
                     ((3.8, 3.8), (3.8, 3.2)), ((3.8, 2.8), (3.8, 0.2)),
                     ((3.8, 0.2), (0.2, 0.2))):
            walls += upright(a, b, 0, 1.8)
        room = perimeter.survey(scene_of(level(0, 0, 4, 4, 0), walls, solid(1.5, 1.5, 2.5, 2.3)))
        pieces = perimeter.footprints(room, geometry.normalise(ROOM))
        box = geometry.normalise([(1.5, 1.5), (2.5, 1.5), (2.5, 2.3), (1.5, 2.3)])
        self.assertIn(box, pieces)
        for free in ((1.0, 1.9), (3.0, 1.9), (2.0, 1.0), (2.0, 3.0), (0.7, 0.7), (3.3, 3.3)):
            self.assertFalse(any(geometry.contains(p, free) for p in pieces), free)
        # Apart from the box, a footprint is only a strip along a wall face
        # (the geometry in the band), never floor between them.
        for piece in pieces:
            if piece != box:
                for x, y in piece:
                    self.assertLessEqual(min(abs(x - 0.2), abs(x - 3.8), abs(y - 0.2), abs(y - 3.8)), 0.051)

    def test_a_box_that_looks_inward_or_is_open_fills_nothing(self):
        """Faces that look into a solid, or are not closed along a line, do
        not bound one: only the cells next to them are kept."""
        inward = []
        for a, b in (((1, 1), (1, 2)), ((1, 2), (2, 2)), ((2, 2), (2, 1)), ((2, 1), (1, 1))):
            inward += upright(a, b, 0, 0.8)
        open_ended = upright((3, 1), (3, 2), 0, 0.8) + upright((3.4, 2), (3.4, 1), 0, 0.8)
        room = perimeter.survey(scene_of(level(0, 0, 4, 4, 0), inward, open_ended))
        pieces = perimeter.footprints(room, geometry.normalise(ROOM))
        for free in ((1.5, 1.5), (3.2, 1.5)):
            self.assertFalse(any(geometry.contains(p, free) for p in pieces), free)

    def test_the_approved_map_and_route_take_a_non_convex_obstacle(self):
        scene = scene_of(level(0, 0, 4, 4, 0), solid(1, 1, 3, 1.1), solid(1, 1.1, 1.1, 3))
        room_map = perimeter.approve(scene, square_review(
            room_shell_xy_m=ROOM, start_xy_m=[3.55, 2.5], start_yaw_ccw_rad=math.pi / 2,
            measurements=[{"from_xy_m": [0, 0], "to_xy_m": [4, 0], "tape_m": 4},
                          {"from_xy_m": [0, 0], "to_xy_m": [0, 4], "tape_m": 4}]))
        [wall] = room_map.obstacles
        self.assertEqual(len(wall), 6)
        route = perimeter.plan_route(room_map, perimeter.Clearance(0.2, 0.1))
        for a, b in route.segments:
            for k in range(21):
                p = (a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20)
                self.assertFalse(geometry.contains(wall, p))
                self.assertGreaterEqual(geometry.boundary_distance(p, wall), 0.45 - 1e-6)

    def test_holes_are_reported(self):
        ring = (level(0, 0, 2, 0.5, 0) + level(0, 1.5, 2, 2, 0)
                + level(0, 0.5, 0.5, 1.5, 0) + level(1.5, 0.5, 2, 1.5, 0))
        shell, holes = perimeter.outline(perimeter.survey(scene_of(ring)).floor)
        self.assertEqual(shell, geometry.normalise(SQUARE))
        self.assertEqual(holes, [[(0.5, 0.5), (1.5, 0.5), (1.5, 1.5), (0.5, 1.5)]])


class Scale(unittest.TestCase):
    def test_limit_is_the_greater_of_five_centimetres_and_two_percent(self):
        for tape, limit in ((1.0, 0.05), (2.5, 0.05), (4.0, 0.08)):
            self.assertAlmostEqual(perimeter.Span((0, 0), (tape, 0), tape).limit_m, limit)
            self.assertTrue(perimeter.Span((0, 0), (tape + limit, 0), tape).ok)
            self.assertFalse(perimeter.Span((0, 0), (tape - limit - 0.001, 0), tape).ok)

    def test_needs_two_directions(self):
        along = perimeter.Span((0, 0), (2, 0), 2)
        self.assertFalse(perimeter.check_scale([along]).ok)
        self.assertFalse(perimeter.check_scale(
            [along, perimeter.Span((2, 1), (0, 1), 2)]).ok)
        self.assertTrue(perimeter.check_scale([along, perimeter.Span((0, 0), (0, 3), 3)]).ok)
        with self.assertRaises(perimeter.MapError):
            perimeter.check_scale([perimeter.Span((0, 0), (0, 0), 1)])


def run(*argv):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stderr(err):
        status = mapimport.main(list(argv), out)
    return status, out.getvalue(), err.getvalue()


class Command(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)

    def path(self, name):
        return os.path.join(self.root.name, name)

    def test_inspect_then_approve(self):
        status, out, _ = run("inspect", FIXTURES, "--review-out", self.path("review.json"),
                             "--svg", self.path("preview.svg"))
        self.assertEqual(status, 0)
        self.assertIn("<- floor", out)
        self.assertIn("obstacle footprint: [[3.45, 1.45]", out)
        status, _, err = run("approve", FIXTURES, self.path("review.json"),
                             "--out", self.path("map.json"))
        self.assertEqual(status, 1)  # not yet filled in
        self.assertIn("map_id", err)
        with open(self.path("review.json")) as handle:
            filled = json.load(handle)
        filled.update({key: value for key, value in review().items()
                       if key != "room_shell_xy_m"})
        with open(self.path("review.json"), "w") as handle:
            json.dump(filled, handle)
        status, out, err = run("approve", FIXTURES, self.path("review.json"),
                               "--out", self.path("map.json"), "--svg", self.path("map.svg"))
        self.assertEqual((status, err), (0, ""))
        self.assertEqual(perimeter.load_map(self.path("map.json")).shell,
                         perimeter.load_map(REFERENCE).shell)
        for name in ("preview.svg", "map.svg"):
            with open(self.path(name)) as handle:
                self.assertTrue(handle.read().startswith("<svg"))

    def test_check_scale(self):
        status, out, _ = run("check-scale", REFERENCE, "--span", "0", "1", "5", "1", "5.04",
                             "--span", "3", "0", "3", "4", "4.0")
        self.assertEqual(status, 0)
        self.assertIn("scale check: OK", out)
        status, out, _ = run("check-scale", REFERENCE, "--span", "0", "1", "5", "1", "5.2",
                             "--span", "3", "0", "3", "4", "4.0")
        self.assertEqual(status, 1)
        self.assertIn("scale check: FAIL", out)

    def test_bad_input_is_reported_without_a_traceback(self):
        status, out, err = run("inspect", self.path("absent.glb"))
        self.assertEqual((status, out), (1, ""))
        self.assertIn("no such file", err)


def write_glb(path, triangles):
    """A self-contained .glb of non-indexed triangles, in glTF coordinates."""
    data = b"".join(struct.pack("<3f", *p) for t in triangles for p in t)
    doc = json.dumps({
        "asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "type": "VEC3",
                       "count": 3 * len(triangles)}],
        "bufferViews": [{"buffer": 0, "byteLength": len(data)}],
        "buffers": [{"byteLength": len(data)}]}).encode()
    doc += b" " * (-len(doc) % 4)
    body = (struct.pack("<I4s", len(doc), b"JSON") + doc
            + struct.pack("<I4s", len(data), b"BIN\0") + data)
    with open(path, "wb") as handle:
        handle.write(struct.pack("<4sII", b"glTF", 2, 12 + len(body)) + body)


def two_rooms():
    """Two 4 m x 3 m rooms side by side, a table in each, and floor only in
    the doorway between them (the wall has no floor under it)."""
    return (level(0, 0, 4, 3, 0) + level(4.1, 0, 8.1, 3, 0) + level(4, 1, 4.1, 2, 0)
            + upright((4.05, 0), (4.05, 1), 0, 2) + upright((4.05, 2), (4.05, 3), 0, 2)
            + level(1, 1, 1.5, 1.5, 0.3) + level(6, 1, 6.5, 1.5, 0.3))


ROOM_A = [[0, 0], [4, 0], [4, 3], [0, 3]]
DOOR = [[4, 1], [4, 2]]
DOOR_PTS = [(4.0, 1.0), (4.0, 2.0)]


class SelectRoom(unittest.TestCase):
    """A whole-floor scan with two rooms: one is inspected and approved."""

    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.source = os.path.join(self.root.name, "floor.glb")
        write_glb(self.source, two_rooms())
        self.scene = perimeter.load_scene(self.source)
        self.floor = perimeter.survey(self.scene).floor
        self.box = geometry.normalise([(-0.5, -0.5), (4, -0.5), (4, 3.5), (-0.5, 3.5)])

    def path(self, name):
        return os.path.join(self.root.name, name)

    def test_without_a_selection_the_whole_floor_is_one_shell(self):
        shell, _ = perimeter.outline(self.floor)
        self.assertEqual(max(p[0] for p in shell), 8.1)

    def test_selection_gives_one_room_and_its_opening(self):
        shell, holes = perimeter.outline(self.floor, self.box)
        self.assertEqual((shell, holes), (geometry.normalise(ROOM_A), []))
        self.assertEqual(perimeter.openings(self.floor, self.box), [DOOR_PTS])
        other = geometry.normalise([(4.1, -1), (9, -1), (9, 4), (4.1, 4)])
        self.assertEqual(perimeter.outline(self.floor, other)[0],
                         geometry.normalise([[4.1, 0], [8.1, 0], [8.1, 3], [4.1, 3]]))

    def test_openings_are_taken_from_a_polygon_too(self):
        chamfered = geometry.normalise([(-1, -1), (4, -1), (4, 4), (0, 4), (-1, 3)])
        self.assertEqual(perimeter.openings(self.floor, chamfered), [DOOR_PTS])
        self.assertEqual(perimeter.outline(self.floor, chamfered)[0],
                         geometry.normalise(ROOM_A))

    def test_a_noisy_stretch_cut_by_a_slanted_edge_is_one_opening(self):
        # Open floor, not a doorway: the selection edge is slanted, so the cut
        # is stair-stepped, and scan noise leaves holes in the floor beyond it.
        tile = 0.05
        noisy = level(0, 0, 4, 3, 0)
        for i in range(80, 92):
            for j in range(60):
                if (i * 7 + j * 3) % 5:
                    noisy += level(i * tile, j * tile, (i + 1) * tile, (j + 1) * tile, 0)
        noisy += level(4.6, 0, 8, 3, 0)
        floor = perimeter.survey(scene_of(noisy)).floor
        slanted = geometry.normalise([(-1, -1), (4, -1), (4.4, 4), (-1, 4)])
        found = perimeter.openings(floor, slanted)
        self.assertEqual(len(found), 1)
        (ax, ay), (bx, by) = found[0]
        self.assertLessEqual(ay, 0.2)  # the holes in the floor may trim an end
        self.assertGreaterEqual(by, 2.8)
        self.assertTrue(4.0 <= ax <= 4.45 and 4.0 <= bx <= 4.45)
        self.assertGreater(len(perimeter.openings(floor, slanted, 0.0)), 0)

    def test_an_opening_shorter_than_the_minimum_is_dropped(self):
        self.assertEqual(perimeter.openings(self.floor, self.box, 1.5), [])
        self.assertEqual(perimeter.openings(self.floor, self.box, 1.0), [DOOR_PTS])

    def test_selection_that_misses_the_floor_is_refused(self):
        with self.assertRaisesRegex(perimeter.SurveyError, "covers no floor"):
            perimeter.outline(self.floor, roommap_box(20, 20, 21, 21))

    def test_footprints_are_those_of_the_selected_room(self):
        room = perimeter.survey(self.scene)
        shell, _ = perimeter.outline(room.floor, self.box)
        boxes = perimeter.footprints(room, shell)
        self.assertEqual(len(boxes), 1)
        self.assertEqual(boxes[0][0], (1, 1))

    def test_inspect_shows_the_selection_and_approve_reproduces_it(self):
        status, out, _ = run("inspect", self.source, "--room", "-0.5", "-0.5", "4", "3.5",
                             "--review-out", self.path("review.json"),
                             "--svg", self.path("preview.svg"))
        self.assertEqual(status, 0)
        self.assertIn("opening through floor: [[4.0, 1.0], [4.0, 2.0]]", out)
        self.assertEqual(out.count("obstacle footprint"), 1)
        with open(self.path("preview.svg")) as handle:
            text = handle.read()
        self.assertIn("1 openings through floor", text)
        with open(self.path("review.json")) as handle:
            filled = json.load(handle)
        self.assertEqual(filled["room_shell_xy_m"], ROOM_A)
        self.assertEqual(filled["_proposed_doorways_xy_m"], [DOOR])
        self.assertEqual(filled["room_selection_xy_m"], [list(p) for p in self.box])
        filled.update({
            "map_id": "two-rooms", "up_axis_confirmed": True, "start_xy_m": [0.4, 0.4],
            "start_yaw_ccw_rad": 0, "closed_doorways_xy_m": filled["_proposed_doorways_xy_m"],
            "measurements": [{"from_xy_m": [0, 0], "to_xy_m": [4, 0], "tape_m": 4},
                             {"from_xy_m": [0, 0], "to_xy_m": [0, 3], "tape_m": 3}]})
        with open(self.path("review.json"), "w") as handle:
            json.dump(filled, handle)
        status, _, err = run("approve", self.source, self.path("review.json"),
                             "--out", self.path("map.json"), "--svg", self.path("map.svg"))
        self.assertEqual((status, err), (0, ""))
        room_map = perimeter.load_map(self.path("map.json"))
        self.assertEqual(room_map.shell, geometry.normalise(ROOM_A))
        self.assertEqual(room_map.doorways, [DOOR_PTS])
        self.assertEqual(len(room_map.obstacles), 1)
        with open(self.path("map.json")) as handle:
            self.assertEqual(json.load(handle)["checks"]["room_selection_xy_m"],
                             [list(p) for p in self.box])
        with open(self.path("map.svg")) as handle:
            self.assertIn("stroke-dasharray=\"2 5\"", handle.read())

    def test_room_file_and_the_box_agree(self):
        with open(self.path("room.json"), "w") as handle:
            json.dump([list(p) for p in self.box], handle)
        outputs = []
        for args in (("--room", "-0.5", "-0.5", "4", "3.5"),
                     ("--room-file", self.path("room.json"))):
            outputs.append(run("inspect", self.source, *args)[1])
        self.assertEqual(outputs[0], outputs[1])

    def test_bad_selections_are_reported(self):
        status, _, err = run("inspect", self.source, "--room", "1", "1", "1", "2")
        self.assertEqual(status, 1)
        self.assertIn("needs an area", err)
        status, _, err = run("inspect", self.source, "--room", "0", "0", "1", "1",
                             "--room-file", self.path("none.json"))
        self.assertEqual(status, 1)
        self.assertIn("not both", err)
        with open(self.path("empty.json"), "w") as handle:
            json.dump({"room_selection_xy_m": None}, handle)
        status, _, err = run("inspect", self.source, "--room-file", self.path("empty.json"))
        self.assertEqual(status, 1)
        self.assertIn("holds no room polygon", err)

    def test_preview_frames_a_selection_larger_than_the_scan(self):
        run("inspect", self.source, "--room", "-0.5", "-0.5", "4", "3.5",
            "--svg", self.path("p.svg"))
        with open(self.path("p.svg")) as handle:
            text = handle.read()
        height = float(text.split('height="')[1].split('"')[0])
        self.assertGreaterEqual(height, (3.5 + 0.5 + 0.6) * 120 - 1)

    def test_approval_refuses_a_shell_outside_the_selection(self):
        whole = [[0, 0], [8.1, 0], [8.1, 3], [0, 3]]
        review_ = dict(square_review(room_shell_xy_m=whole, start_xy_m=[0.4, 0.4]),
                       room_selection_xy_m=[list(p) for p in self.box])
        review_["measurements"] = [{"from_xy_m": [0, 0], "to_xy_m": [4, 0], "tape_m": 4},
                                   {"from_xy_m": [0, 0], "to_xy_m": [0, 3], "tape_m": 3}]
        with self.assertRaisesRegex(perimeter.MapError, "leaves room_selection_xy_m"):
            perimeter.approve(self.scene, review_)


def roommap_box(*corners):
    return perimeter.roommap.box(*corners)


if __name__ == "__main__":
    unittest.main()
