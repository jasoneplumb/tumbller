"""Perimeter navigation on the Mac (docs/perimeter/). So far: the map importer.

    scene = load_scene(path)               # folder, .gltf, .glb or ZIP
    room = survey(scene, Frame())          # floor, walls, in the map frame
    shell, holes = outline(room.floor)     # proposals for review
    boxes = footprints(room, shell)
    room_map = approve(scene, review)      # review: dict, see roommap.REVIEW_KEYS
    save_map(room_map, "map.json")
    room_map = load_map("map.json")        # also reads the synthetic fixture
    check_scale([Span(a, b, tape_m), ...]).ok

Failures raise GltfError, SurveyError or MapError. Plane geometry helpers are
in `perimeter.geometry`. The command line is tools/mapimport.py.
"""

from .gltf import GltfError, Part, Scene, load as load_scene
from .roommap import (MapError, RoomMap, ScaleCheck, Span, approve, check_scale,
                      load_map, map_from_dict, save_map)
from .scan import Frame, Survey, SurveyError, footprints, outline, survey

__all__ = [
    "Frame", "GltfError", "MapError", "Part", "RoomMap", "ScaleCheck", "Scene",
    "Span", "Survey", "SurveyError", "approve", "check_scale", "footprints",
    "load_map", "load_scene", "map_from_dict", "outline", "save_map", "survey",
]
