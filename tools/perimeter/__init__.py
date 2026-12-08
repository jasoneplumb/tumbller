"""Perimeter navigation on the Mac (docs/perimeter/). So far: the map importer
and the route planner.

    scene = load_scene(path)               # folder, .gltf, .glb or ZIP
    room = survey(scene, Frame())          # floor, walls, in the map frame
    shell, holes = outline(room.floor)     # proposals for review
    boxes = footprints(room, shell)
    room_map = approve(scene, review)      # review: dict, see roommap.REVIEW_KEYS
    save_map(room_map, "map.json")
    room_map = load_map("map.json")        # also reads the synthetic fixture
    check_scale([Span(a, b, tape_m), ...]).ok

    clearance = Clearance(footprint_radius_m, error_allowance_m)
    route = plan_route(room_map, clearance)  # counterclockwise
    route.toward("cw")                       # same loop, same start, reversed
    route.points, route.segments, route.headings, route.turns, route.length_m
    route.needs_review, route.bypasses, route.uncovered
    progress = Progress(route)
    progress.update(position_xy, yaw)        # arc length; progress.complete

Failures raise GltfError, SurveyError, MapError or RouteError. Plane geometry
helpers are in `perimeter.geometry`. The command lines are tools/mapimport.py
and tools/routeplan.py.
"""

from .gltf import GltfError, Part, Scene, load as load_scene
from .progress import Progress
from .roommap import (MapError, RoomMap, ScaleCheck, Span, approve, check_scale,
                      load_map, map_from_dict, save_map)
from .route import (START_RUN_M, STANDOFF_M, Bypass, Clearance, Route, RouteError,
                    Uncovered, check_loop, plan as plan_route)
from .scan import Frame, Survey, SurveyError, footprints, outline, survey

__all__ = [
    "Bypass", "Clearance", "Frame", "GltfError", "MapError", "Part", "Progress",
    "RoomMap", "Route", "RouteError", "START_RUN_M", "STANDOFF_M", "ScaleCheck",
    "Scene", "Span", "Survey", "SurveyError", "Uncovered", "approve", "check_loop",
    "check_scale", "footprints", "load_map", "load_scene", "map_from_dict",
    "outline", "plan_route", "save_map", "survey",
]
