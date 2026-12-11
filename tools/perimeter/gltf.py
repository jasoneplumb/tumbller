"""Read static triangle geometry from a local glTF 2.0 package.

`load(path)` takes a folder holding one `.gltf` or `.glb`, such a file, or a
ZIP of the package, and returns a `Scene`: the selected scene's triangles in
glTF world coordinates (metres, +Y up), node transforms applied.

Only geometry is read. Materials, textures, cameras and lights are ignored.
Anything that could leave geometry out or put it in the wrong place raises
`GltfError` before a `Scene` exists. Nothing is fetched from a network.
"""

import base64
import binascii
import hashlib
import json
import math
import os
import posixpath
import stat
import struct
import urllib.parse
import zipfile
import zlib
from dataclasses import dataclass, field

MAX_FILE_BYTES = 1 << 30
MODEL_SUFFIXES = (".gltf", ".glb")
# Required extensions that change no vertex position, so ignoring them is safe.
IGNORABLE_EXTENSIONS = ("KHR_materials_", "KHR_texture_", "EXT_texture_",
                        "KHR_lights_punctual", "KHR_xmp")
INDEX_FORMATS = {5121: "B", 5123: "H", 5125: "I"}
FLOAT = 5126
TRIANGLES, TRIANGLE_STRIP, TRIANGLE_FAN = 4, 5, 6
IDENTITY = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0),
            (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


class GltfError(Exception):
    """An input the importer will not build a map from."""


@dataclass
class Part:
    """One mesh instance: the node's name and its triangles, each three
    (x, y, z) points in glTF world coordinates."""
    name: str
    triangles: list


@dataclass
class Scene:
    parts: list
    sha256: str  # over the model file and every geometry buffer it names
    warnings: list = field(default_factory=list)

    def triangles(self):
        for part in self.parts:
            yield from part.triangles


# --- Packages ---------------------------------------------------------------

def _is_model(name):
    base = posixpath.basename(name.replace(os.sep, "/"))
    return base.lower().endswith(MODEL_SUFFIXES) and not base.startswith("._")


def _only_model(names, where):
    models = sorted(name for name in names if _is_model(name))
    if len(models) != 1:
        raise GltfError("%s: expected one .gltf or .glb, found %s"
                        % (where, ", ".join(models) or "none"))
    return models[0]


class _Folder:
    """A model file and the directory its dependencies may not leave."""

    def __init__(self, root, model):
        self.root = os.path.realpath(root)
        self.model = model  # relative to root, "/" separated

    def read(self, name):
        path = os.path.realpath(os.path.join(self.root, *name.split("/")))
        if os.path.commonpath([self.root, path]) != self.root:
            raise GltfError("%s: points outside the package" % name)
        if not os.path.isfile(path):
            raise FileNotFoundError(name)
        if os.path.getsize(path) > MAX_FILE_BYTES:
            raise GltfError("%s: larger than %d bytes" % (name, MAX_FILE_BYTES))
        with open(path, "rb") as handle:
            return handle.read()


class _Zip:
    def __init__(self, archive, path):
        self.archive = archive
        self.members = {}
        for info in archive.infolist():
            name = info.filename
            parts = name.split("/")
            if (name.startswith("/") or "\\" in name or ".." in parts
                    or (len(parts[0]) == 2 and parts[0][1] == ":")
                    or stat.S_ISLNK(info.external_attr >> 16)):
                raise GltfError("%s: member %r would escape the package" % (path, name))
            if info.is_dir() or parts[0] == "__MACOSX":
                continue
            if name in self.members:
                raise GltfError("%s: member %r appears twice" % (path, name))
            self.members[name] = info
        self.model = _only_model(self.members, path)

    def read(self, name):
        info = self.members.get(name)
        if info is None:
            raise FileNotFoundError(name)
        if info.file_size > MAX_FILE_BYTES:
            raise GltfError("%s: larger than %d bytes" % (name, MAX_FILE_BYTES))
        return self.archive.read(info)


def _resolve(model, uri):
    """The package member a relative buffer URI names."""
    parsed = urllib.parse.urlsplit(uri)
    if parsed.scheme or parsed.netloc or parsed.query or parsed.fragment:
        raise GltfError("buffer %r: only local relative files are read" % uri)
    path = urllib.parse.unquote(parsed.path)
    if not path or path.startswith("/") or "\\" in path or "\0" in path:
        raise GltfError("buffer %r: not a relative path" % uri)
    name = posixpath.normpath(posixpath.join(posixpath.dirname(model), path))
    if name == ".." or name.startswith("../"):
        raise GltfError("buffer %r: points outside the package" % uri)
    return name


# --- Document ---------------------------------------------------------------

def _reject_constant(text):
    raise ValueError("%s is not valid JSON" % text)


def _parse_json(data):
    try:
        document = json.loads(data.decode("utf-8-sig"), parse_constant=_reject_constant)
    except (UnicodeDecodeError, ValueError, RecursionError) as error:
        raise GltfError("not a glTF JSON document: %s" % error)
    if not isinstance(document, dict):
        raise GltfError("not a glTF JSON document: the top level is not an object")
    return document


def _split_glb(data):
    """(JSON bytes, BIN chunk or None) of a binary glTF."""
    if len(data) < 20 or data[:4] != b"glTF":
        raise GltfError("not a GLB file")
    version, length = struct.unpack_from("<II", data, 4)
    if version != 2:
        raise GltfError("GLB version %d; only 2 is read" % version)
    if length != len(data):
        raise GltfError("GLB length says %d bytes, the file has %d" % (length, len(data)))
    chunks = []
    offset = 12
    while offset < length:
        if offset + 8 > length:
            raise GltfError("GLB chunk header is cut short")
        size, kind = struct.unpack_from("<I4s", data, offset)
        offset += 8
        if offset + size > length:
            raise GltfError("GLB chunk runs past the end of the file")
        chunks.append((kind, data[offset:offset + size]))
        offset += size
    if not chunks or chunks[0][0] != b"JSON":
        raise GltfError("GLB does not start with a JSON chunk")
    binary = chunks[1][1] if len(chunks) > 1 and chunks[1][0] == b"BIN\0" else None
    return chunks[0][1], binary


def _object(value, what):
    if not isinstance(value, dict):
        raise GltfError("%s is not an object" % what)
    return value


def _array(value, what):
    if not isinstance(value, list):
        raise GltfError("%s is not an array" % what)
    return value


def _item(document, key, index):
    """document[key][index] as an object, with a readable failure."""
    items = _array(document.get(key, []), key)
    if not _is_int(index) or not 0 <= index < len(items):
        raise GltfError("%s[%r] does not exist" % (key, index))
    return _object(items[index], "%s[%d]" % (key, index))


def _is_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def _count(value, what, minimum=0):
    if not _is_int(value) or value < minimum:
        raise GltfError("%s must be an integer of at least %d, not %r" % (what, minimum, value))
    return value


def _numbers(value, length, what):
    if (not isinstance(value, list) or len(value) != length
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                       and abs(v) < 1e12 for v in value)):
        raise GltfError("%s must be %d finite numbers, not %r" % (what, length, value))
    return [float(v) for v in value]


def _check_header(document):
    asset = _object(document.get("asset"), "asset")
    if not str(asset.get("version", "")).startswith("2."):
        raise GltfError("glTF version %r; only 2.x is read" % asset.get("version"))
    required = _array(document.get("extensionsRequired", []), "extensionsRequired")
    unsupported = [name for name in required
                   if not str(name).startswith(IGNORABLE_EXTENSIONS)]
    if unsupported:
        raise GltfError("unsupported required extensions: %s"
                        % ", ".join(map(str, unsupported)))


def _read_buffers(document, package, binary):
    buffers = []
    missing = []
    for index in range(len(_array(document.get("buffers", []), "buffers"))):
        spec = _item(document, "buffers", index)
        length = _count(spec.get("byteLength"), "buffers[%d].byteLength" % index, 1)
        uri = spec.get("uri")
        if uri is None:
            if index != 0 or binary is None:
                raise GltfError("buffers[%d] has no uri and no GLB binary chunk" % index)
            data = binary
        elif not isinstance(uri, str):
            raise GltfError("buffers[%d].uri is not a string" % index)
        elif uri.startswith("data:"):
            header, comma, payload = uri.partition(",")
            if not comma or not header.endswith(";base64"):
                raise GltfError("buffers[%d]: data URI is not base64" % index)
            try:
                data = base64.b64decode(payload, validate=True)
            except binascii.Error as error:
                raise GltfError("buffers[%d]: bad base64: %s" % (index, error))
        else:
            try:
                data = package.read(_resolve(package.model, uri))
            except FileNotFoundError:
                missing.append(uri)
                continue
        if len(data) < length:
            raise GltfError("buffers[%d] has %d bytes, byteLength says %d"
                            % (index, len(data), length))
        buffers.append(data[:length])
    if missing:
        raise GltfError("missing companion buffers: %s" % ", ".join(missing))
    return buffers


# --- Accessors --------------------------------------------------------------

def _read_accessor(document, buffers, index, kind, formats):
    """The accessor's elements as tuples. `formats` maps the allowed component
    types to struct codes."""
    accessor = _item(document, "accessors", index)
    what = "accessors[%d]" % index
    if "sparse" in accessor or "bufferView" not in accessor:
        raise GltfError("%s: sparse or buffer-less accessors are not supported" % what)
    component = accessor.get("componentType")
    if accessor.get("type") != kind or not _is_int(component) or component not in formats:
        raise GltfError("%s: expected %s of component type %s, got %r of %r"
                        % (what, kind, "/".join(map(str, sorted(formats))),
                           accessor.get("type"), component))
    element = struct.Struct("<" + formats[component] * (3 if kind == "VEC3" else 1))
    count = _count(accessor.get("count"), what + ".count", 1)
    offset = _count(accessor.get("byteOffset", 0), what + ".byteOffset")

    view_index = accessor["bufferView"]
    view = _item(document, "bufferViews", view_index)
    where = "bufferViews[%d]" % view_index
    buffer_index = view.get("buffer")
    if not _is_int(buffer_index) or not 0 <= buffer_index < len(buffers):
        raise GltfError("%s: buffer %r does not exist" % (where, buffer_index))
    start = _count(view.get("byteOffset", 0), where + ".byteOffset")
    length = _count(view.get("byteLength"), where + ".byteLength", 1)
    stride = _count(view.get("byteStride", element.size), where + ".byteStride", element.size)
    if start + length > len(buffers[buffer_index]):
        raise GltfError("%s runs past the end of its buffer" % where)
    if offset + stride * (count - 1) + element.size > length:
        raise GltfError("%s runs past the end of %s" % (what, where))
    data = buffers[buffer_index]
    first = start + offset
    return [element.unpack_from(data, first + i * stride) for i in range(count)]


def _primitive_triangles(document, buffers, primitive, what, warnings):
    """The primitive's triangles in mesh coordinates."""
    mode = primitive.get("mode", TRIANGLES)
    if mode not in (TRIANGLES, TRIANGLE_STRIP, TRIANGLE_FAN):
        warnings.append("%s: skipped, mode %r holds no triangles" % (what, mode))
        return []
    attributes = _object(primitive.get("attributes"), what + ".attributes")
    if "POSITION" not in attributes:
        raise GltfError("%s has no POSITION" % what)
    points = _read_accessor(document, buffers, attributes["POSITION"], "VEC3", {FLOAT: "f"})
    if not all(math.isfinite(v) for point in points for v in point):
        raise GltfError("%s: a position is not finite" % what)
    if "indices" in primitive:
        order = [value for value, in _read_accessor(
            document, buffers, primitive["indices"], "SCALAR", INDEX_FORMATS)]
        if max(order) >= len(points):
            raise GltfError("%s: an index is past the last vertex" % what)
    else:
        order = range(len(points))
    if mode == TRIANGLES:
        if len(order) % 3:
            raise GltfError("%s: %d vertices do not make whole triangles" % (what, len(order)))
        corners = [order[i:i + 3] for i in range(0, len(order), 3)]
    elif mode == TRIANGLE_STRIP:
        corners = [(order[i], order[i + 1 + i % 2], order[i + 2 - i % 2])
                   for i in range(len(order) - 2)]
    else:
        corners = [(order[i + 1], order[i + 2], order[0]) for i in range(len(order) - 2)]
    return [tuple(points[i] for i in triple) for triple in corners]


# --- Nodes ------------------------------------------------------------------

def _multiply(a, b):
    return tuple(tuple(sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4))
                 for r in range(4))


def _determinant(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def _local_matrix(node, what):
    """The node's own transform as a row-major 4x4."""
    trs = [key for key in ("translation", "rotation", "scale") if key in node]
    if "matrix" in node:
        if trs:
            raise GltfError("%s has both a matrix and %s" % (what, ", ".join(trs)))
        values = _numbers(node["matrix"], 16, what + ".matrix")  # column major
        matrix = tuple(tuple(values[c * 4 + r] for c in range(4)) for r in range(4))
        if any(abs(a - b) > 1e-6 for a, b in zip(matrix[3], IDENTITY[3])):
            raise GltfError("%s.matrix is not an affine transform" % what)
    else:
        tx, ty, tz = _numbers(node.get("translation", [0, 0, 0]), 3, what + ".translation")
        x, y, z, w = _numbers(node.get("rotation", [0, 0, 0, 1]), 4, what + ".rotation")
        sx, sy, sz = _numbers(node.get("scale", [1, 1, 1]), 3, what + ".scale")
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if abs(norm - 1) > 1e-3:
            raise GltfError("%s.rotation is not a unit quaternion (length %g)" % (what, norm))
        x, y, z, w = x / norm, y / norm, z / norm, w / norm
        matrix = (
            ((1 - 2 * (y * y + z * z)) * sx, 2 * (x * y - z * w) * sy,
             2 * (x * z + y * w) * sz, tx),
            (2 * (x * y + z * w) * sx, (1 - 2 * (x * x + z * z)) * sy,
             2 * (y * z - x * w) * sz, ty),
            (2 * (x * z - y * w) * sx, 2 * (y * z + x * w) * sy,
             (1 - 2 * (x * x + y * y)) * sz, tz),
            IDENTITY[3])
    if abs(_determinant(matrix)) < 1e-12:
        raise GltfError("%s has a transform that flattens its geometry" % what)
    return matrix


def _transform(matrix, point):
    x, y, z = point
    return tuple(row[0] * x + row[1] * y + row[2] * z + row[3] for row in matrix[:3])


def _scene_roots(document, scene):
    scenes = _array(document.get("scenes", []), "scenes")
    if scene is None:
        scene = document.get("scene")
    if scene is None:
        if len(scenes) != 1:
            raise GltfError("%d scenes and no default; choose one" % len(scenes))
        scene = 0
    return _array(_item(document, "scenes", scene).get("nodes", []), "scene nodes")


def _walk(document, buffers, scene, warnings):
    """A Part for every mesh instance in the scene."""
    parts = []
    meshes = {}
    seen = set()
    stack = [(index, IDENTITY) for index in reversed(_scene_roots(document, scene))]
    while stack:
        index, parent = stack.pop()
        node = _item(document, "nodes", index)
        what = "nodes[%d]" % index
        if index in seen:
            raise GltfError("%s is reached twice; the node graph is not a tree" % what)
        seen.add(index)
        if "EXT_mesh_gpu_instancing" in _object(node.get("extensions", {}),
                                                what + ".extensions"):
            raise GltfError("%s: GPU instancing is not supported" % what)
        matrix = _multiply(parent, _local_matrix(node, what))
        children = _array(node.get("children", []), what + ".children")
        stack.extend((child, matrix) for child in reversed(children))
        if "mesh" not in node:
            continue
        mesh_index = node["mesh"]
        mesh = _item(document, "meshes", mesh_index)
        weights = _array(node.get("weights", mesh.get("weights", [])), what + ".weights")
        if "skin" in node or any(weights):
            raise GltfError("%s: skinned or morphed meshes are not supported" % what)
        if mesh_index not in meshes:
            triangles = []
            primitives = _array(mesh.get("primitives"), "meshes[%d].primitives" % mesh_index)
            for number, primitive in enumerate(primitives):
                name = "meshes[%d].primitives[%d]" % (mesh_index, number)
                triangles.extend(_primitive_triangles(
                    document, buffers, _object(primitive, name), name, warnings))
            meshes[mesh_index] = triangles
        placed = [tuple(_transform(matrix, point) for point in triangle)
                  for triangle in meshes[mesh_index]]
        if _determinant(matrix) < 0:
            # A mirrored node: its front faces are the reverse winding (glTF 3.7.4).
            placed = [(a, c, b) for a, b, c in placed]
        parts.append(Part(str(node.get("name") or mesh.get("name") or what), placed))
    return parts


# --- Entry point ------------------------------------------------------------

def _load_package(package, scene):
    try:
        data = package.read(package.model)
    except FileNotFoundError:
        raise GltfError("%s: no such file" % package.model)
    binary = None
    text = data
    if package.model.lower().endswith(".glb"):
        text, binary = _split_glb(data)
    document = _parse_json(text)
    _check_header(document)
    buffers = _read_buffers(document, package, binary)
    digest = hashlib.sha256()
    for blob in [data] + buffers:
        digest.update(struct.pack("<Q", len(blob)))
        digest.update(blob)
    warnings = []
    parts = _walk(document, buffers, scene, warnings)
    if not any(part.triangles for part in parts):
        raise GltfError("no usable triangles in the scene")
    return Scene(parts, digest.hexdigest(), warnings)


def load(path, scene=None):
    """The `Scene` at `path`: a folder, a `.gltf`, a `.glb` or a ZIP. `scene`
    selects one by index; the default is the file's own."""
    path = os.fspath(path)
    if os.path.isdir(path):
        names = [os.path.relpath(os.path.join(directory, name), path).replace(os.sep, "/")
                 for directory, _, files in os.walk(path) for name in files]
        return _load_package(_Folder(path, _only_model(names, path)), scene)
    if not os.path.isfile(path):
        raise GltfError("%s: no such file or folder" % path)
    if path.lower().endswith(".zip"):
        try:
            with zipfile.ZipFile(path) as archive:
                return _load_package(_Zip(archive, path), scene)
        except (zipfile.BadZipFile, zlib.error, EOFError, RuntimeError,
                NotImplementedError) as error:
            raise GltfError("%s: %s" % (path, error))
    if not _is_model(path):
        raise GltfError("%s: not a .gltf, .glb or .zip" % path)
    return _load_package(_Folder(os.path.dirname(path) or ".", os.path.basename(path)), scene)
