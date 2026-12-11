"""Tests for the glTF loader, on the synthetic room and on small scenes built
here. No scan of a real place is used."""

import base64
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import perimeter  # noqa: E402

FIXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                        "docs", "perimeter", "fixtures")
CORNERS = [(0, 0, 0), (1, 0, 0), (0, 0, -1)]


def positions(points):
    return b"".join(struct.pack("<3f", *p) for p in points)


def document(data, count=3, uri="mesh.bin", **changes):
    """A one-triangle glTF over `data`; `changes` replace top-level keys."""
    result = {
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "count": count,
                       "type": "VEC3"}],
        "bufferViews": [{"buffer": 0, "byteLength": len(data)}],
        "buffers": [{"byteLength": len(data)}],
    }
    if uri is not None:
        result["buffers"][0]["uri"] = uri
    result.update(changes)
    return result


def glb(doc, binary=None, length=None):
    def chunk(kind, data, pad):
        data += pad * (-len(data) % 4)
        return struct.pack("<I4s", len(data), kind) + data

    body = chunk(b"JSON", json.dumps(doc).encode(), b" ")
    if binary is not None:
        body += chunk(b"BIN\0", binary, b"\0")
    return struct.pack("<4sII", b"glTF", 2, length or 12 + len(body)) + body


class Folder(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)

    def write(self, name, data):
        path = os.path.join(self.root, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "wb") as handle:
            handle.write(data)
        return path

    def scene(self, doc, data=None, name="mesh.gltf"):
        if data is not None:
            self.write("mesh.bin", data)
        return perimeter.load_scene(self.write(name, json.dumps(doc).encode()))

    def triangle(self, doc, data=None):
        (only,) = list(self.scene(doc, data or positions(CORNERS)).triangles())
        return only

    def assert_points(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for a, b in zip(actual, expected):
            for x, y in zip(a, b):
                self.assertAlmostEqual(x, y, places=5)

    def refuses(self, pattern, doc, data=None):
        with self.assertRaisesRegex(perimeter.GltfError, pattern):
            self.scene(doc, positions(CORNERS) if data is None else data)


class SyntheticRoom(unittest.TestCase):
    def test_nested_translations_and_companion_buffer(self):
        scene = perimeter.load_scene(os.path.join(FIXTURES, "single-room.gltf"))
        self.assertEqual([(p.name, len(p.triangles)) for p in scene.parts],
                         [("Floor", 4), ("Walls", 14), ("Fixed obstruction", 10)])
        for axis, (low, high) in enumerate(((0, 5), (0, 2.4), (-4, 0))):
            values = [p[axis] for t in scene.triangles() for p in t]
            self.assertAlmostEqual(min(values), low, places=5)
            self.assertAlmostEqual(max(values), high, places=5)

    def test_folder_and_zip_give_the_same_scene(self):
        with tempfile.TemporaryDirectory() as root:
            path = os.path.join(root, "export.zip")
            with zipfile.ZipFile(path, "w") as archive:
                for name in ("single-room.gltf", "single-room.bin"):
                    archive.write(os.path.join(FIXTURES, name), "export/" + name)
                archive.writestr("__MACOSX/export/._single-room.gltf", b"junk")
            zipped = perimeter.load_scene(path)
        folder = perimeter.load_scene(FIXTURES)
        self.assertEqual(zipped.parts, folder.parts)
        self.assertEqual(zipped.sha256, folder.sha256)


class Inputs(Folder):
    def test_glb_with_binary_chunk(self):
        data = positions(CORNERS)
        scene = perimeter.load_scene(self.write("mesh.glb", glb(document(data, uri=None), data)))
        self.assert_points(next(scene.triangles()), CORNERS)

    def test_data_uri_buffer(self):
        data = positions(CORNERS)
        uri = "data:application/octet-stream;base64," + base64.b64encode(data).decode()
        self.assert_points(next(self.scene(document(data, uri=uri)).triangles()), CORNERS)

    def test_missing_buffer_is_named(self):
        with self.assertRaisesRegex(perimeter.GltfError, "missing companion buffers: mesh.bin"):
            self.scene(document(positions(CORNERS)))

    def test_short_buffer(self):
        self.refuses("byteLength says", document(positions(CORNERS)), b"\0" * 8)

    def test_remote_and_escaping_buffers(self):
        for uri in ("https://example.invalid/m.bin", "file:///etc/hosts", "/etc/hosts",
                    "../mesh.bin", "%2e%2e/mesh.bin"):
            with self.subTest(uri=uri):
                self.refuses("local|relative|outside", document(positions(CORNERS), uri=uri))

    def test_malformed_files(self):
        data = positions(CORNERS)
        for name, content in (("a.gltf", b"{not json"), ("b.gltf", b"[]"),
                              ("c.gltf", b'{"asset": {"version": "1.0"}}'),
                              ("d.glb", b"junk"),
                              ("e.glb", glb(document(data, uri=None), data, length=4000)),
                              ("f.zip", b"junk"), ("g.obj", b"v 0 0 0")):
            with self.subTest(name=name):
                with self.assertRaises(perimeter.GltfError):
                    perimeter.load_scene(self.write(name, content))
        with self.assertRaisesRegex(perimeter.GltfError, "no such file"):
            perimeter.load_scene(os.path.join(self.root, "absent.glb"))

    def test_folder_must_hold_one_model(self):
        self.write("a.gltf", b"{}")
        self.write("b.glb", b"")
        with self.assertRaisesRegex(perimeter.GltfError, "expected one"):
            perimeter.load_scene(self.root)

    def test_zip_members_may_not_escape(self):
        for member in ("../evil.bin", "/evil.bin", "a/../../evil.bin", "a\\..\\evil.bin",
                       "C:/evil.bin"):
            with self.subTest(member=member):
                path = os.path.join(self.root, "export.zip")
                with zipfile.ZipFile(path, "w") as archive:
                    archive.writestr("mesh.gltf", json.dumps(document(positions(CORNERS))))
                    archive.writestr("mesh.bin", positions(CORNERS))
                    info = zipfile.ZipInfo("placeholder")
                    info.filename = member
                    archive.writestr(info, b"x")
                with self.assertRaisesRegex(perimeter.GltfError, "escape"):
                    perimeter.load_scene(path)

    def test_required_extensions(self):
        data = positions(CORNERS)
        self.refuses("KHR_draco_mesh_compression",
                     document(data, extensionsRequired=["KHR_draco_mesh_compression"]))
        self.scene(document(data, extensionsRequired=["KHR_materials_unlit"]), data)

    def test_geometry_that_would_be_misplaced_is_refused(self):
        data = positions(CORNERS)
        quantised = [{"bufferView": 0, "componentType": 5122, "count": 3, "type": "VEC3"}]
        morphed = [{"primitives": [{"attributes": {"POSITION": 0}}], "weights": [0.5]}]
        instanced = {"mesh": 0, "extensions": {"EXT_mesh_gpu_instancing": {"attributes": {}}}}
        for pattern, changes in (
                ("component type", {"accessors": quantised}),
                ("KHR_mesh_quantization", {"extensionsRequired": ["KHR_mesh_quantization"]}),
                ("skinned or morphed", {"nodes": [{"mesh": 0, "skin": 0}]}),
                ("skinned or morphed", {"meshes": morphed}),
                ("skinned or morphed", {"nodes": [{"mesh": 0, "weights": [1]}]}),
                ("GPU instancing", {"nodes": [instanced]})):
            with self.subTest(changes=changes):
                self.refuses(pattern, document(data, **changes))

    def test_no_usable_triangles(self):
        data = positions(CORNERS)
        self.refuses("no usable triangles", document(data, meshes=[
            {"primitives": [{"attributes": {"POSITION": 0}, "mode": 1}]}]))
        self.refuses("no usable triangles", document(data, nodes=[{}]))

    def test_bad_geometry(self):
        data = positions(CORNERS)
        self.refuses("past the end", document(data, count=4))
        self.refuses("not finite", document(data),
                     positions([(math.nan, 0, 0)] + CORNERS[1:]))
        self.refuses("sparse", document(data, accessors=[
            {"componentType": 5126, "count": 3, "type": "VEC3"}]))
        self.refuses("does not exist", document(data, nodes=[{"mesh": 3}]))


class Geometry(Folder):
    def test_nested_scale_rotation_and_matrix(self):
        half = math.sqrt(0.5)
        # Parent: translate then, as a column-major matrix. Child: scale by 2,
        # turn 90 degrees about +Y, translate.
        doc = document(positions(CORNERS), nodes=[
            {"matrix": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 10, 0, 0, 1], "children": [1]},
            {"mesh": 0, "translation": [0, 5, 0], "rotation": [0, half, 0, half],
             "scale": [2, 2, 2]}])
        self.assert_points(self.triangle(doc), [(10, 5, 0), (10, 5, -2), (8, 5, 0)])

    def test_a_mirrored_node_keeps_its_front_faces(self):
        """The winding is reversed under a negative determinant, so the
        triangle still looks the same way relative to the solid."""
        def normal(points):
            (ax, ay, az), (bx, by, bz), (cx, cy, cz) = points
            return ((by - ay) * (cz - az) - (bz - az) * (cy - ay),
                    (bz - az) * (cx - ax) - (bx - ax) * (cz - az),
                    (bx - ax) * (cy - ay) - (by - ay) * (cx - ax))

        plain = self.triangle(document(positions(CORNERS)))
        mirrored = self.triangle(document(positions(CORNERS), nodes=[
            {"mesh": 0, "scale": [-1, 1, 1]}]))
        n, m = normal(plain), normal(mirrored)
        # A surface normal under a mirror in x changes only its x sign; without
        # the reversed winding the whole vector would be turned about.
        self.assertEqual((m[0] + 0.0, m[1] + 0.0, m[2] + 0.0), (-n[0] + 0.0, n[1], n[2]))

    def test_malformed_transforms(self):
        data = positions(CORNERS)
        identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        for node in ({"translation": [1, 2]}, {"translation": [1, 2, "3"]},
                     {"rotation": [0, 0, 0, 2]}, {"scale": [1, 0, 1]},
                     {"matrix": identity, "scale": [1, 1, 1]},
                     {"matrix": identity[:3] + [1] + identity[4:]},
                     {"children": [0]}):
            with self.subTest(node=node):
                self.refuses("nodes", document(data, nodes=[dict(node, mesh=0)]))

    def test_indices_interleaved_stride_primitives_and_instances(self):
        quad = [(0, 0, 0), (1, 0, 0), (0, 0, -1), (1, 0, -1)]
        interleaved = b"".join(positions([p]) + b"\xff" * 4 for p in quad)
        data = interleaved + struct.pack("<6H", 0, 1, 2, 2, 1, 3)
        doc = document(
            data, nodes=[{"mesh": 0}, {"mesh": 0, "translation": [5, 0, 0]}],
            scenes=[{"nodes": [0, 1]}],
            bufferViews=[{"buffer": 0, "byteLength": 64, "byteStride": 16},
                         {"buffer": 0, "byteOffset": 64, "byteLength": 12}],
            accessors=[{"bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3"},
                       {"bufferView": 1, "componentType": 5123, "count": 6, "type": "SCALAR"}],
            meshes=[{"primitives": [
                {"attributes": {"POSITION": 0}, "indices": 1},
                {"attributes": {"POSITION": 0}, "mode": 5}]}])
        scene = self.scene(doc, data)
        self.assertEqual([len(p.triangles) for p in scene.parts], [4, 4])
        self.assert_points(scene.parts[1].triangles[1], [(5, 0, -1), (6, 0, 0), (6, 0, -1)])

    def test_selected_scene(self):
        data = positions(CORNERS)
        doc = document(data, nodes=[{"mesh": 0}, {"mesh": 0, "translation": [3, 0, 0]}],
                       scenes=[{"nodes": [0]}, {"nodes": [1]}])
        self.write("mesh.bin", data)
        path = self.write("mesh.gltf", json.dumps(doc).encode())
        self.assertEqual(next(perimeter.load_scene(path, scene=1).triangles())[0], (3, 0, 0))


if __name__ == "__main__":
    unittest.main()
