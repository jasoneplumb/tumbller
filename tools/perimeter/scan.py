"""What a scene says about a room, in the map frame (metres, +Z up, yaw
counterclockwise from +X): floor planes, wall evidence, the floor's outline and
the footprints of geometry in the robot's height band. These are proposals for
the operator to review (map.py), not an approved map."""

import math
from bisect import bisect_left, bisect_right
from collections import defaultdict
from dataclasses import dataclass

from . import geometry

CELL_M = 0.05  # floor support and outline grid
FLOOR_TILT_DEG = 10.0  # a support surface is this close to level
WALL_TILT_DEG = 10.0  # a wall face is this close to vertical
FLOOR_TOLERANCE_M = 0.03  # triangles of one level
FLOOR_MIN_SHARE = 0.25  # of the largest level's area, to be chosen as the floor
FLOOR_SPREAD_SIGMAS = 3.0  # the support tolerance, in standard deviations of the floor's height
FLOOR_TOLERANCE_MAX_M = 0.08  # the most the support tolerance may grow to
FLOOR_PLANE_TILT_MAX_DEG = 3.0  # a fitted floor plane tilts no more than this
FLOOR_FIT_ROUNDS = 8
WALL_HEIGHTS_M = (0.3, 1.0, 1.8)
HEIGHT_BAND_M = (0.02, 0.6)  # above the floor; the robot is not yet measured
WALL_MARGIN_M = 0.05  # geometry this close to the shell is the wall itself
OPENING_GAP_CELLS = 4 # cut edges this close (in cells) are one opening
OPENING_MIN_M = 0.3  # a shorter opening is scan noise, not a doorway
MAX_EXTENT_M = 100.0
THIN_M = 0.005  # half width given to a footprint with no area
OVERLAP_M = 1e-4  # how far geometry must reach into a cell to occupy it

# Rotations from the asset's axes to the map's. "+y" is standard glTF; the
# others correct an asset exported with a different up axis.
UP_AXES = {
    "+y": ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
    "-y": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
    "+z": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "-z": ((1, 0, 0), (0, -1, 0), (0, 0, -1)),
}


class SurveyError(Exception):
    """Geometry that cannot be read as a room."""


@dataclass(frozen=True)
class Frame:
    """The transform from glTF world coordinates to the map: rotate the up
    axis onto +Z, scale, then move the local origin to `origin_xy`."""
    up_axis: str = "+y"
    scale: float = 1.0
    origin_xy: tuple = (0.0, 0.0)

    def matrix(self):
        """Row-major 4x4 applied to a glTF point."""
        if self.up_axis not in UP_AXES:
            raise SurveyError("up axis %r; one of %s" % (self.up_axis, ", ".join(UP_AXES)))
        if not 0 < self.scale < float("inf"):
            raise SurveyError("scale %r must be positive" % self.scale)
        offset = (-self.origin_xy[0], -self.origin_xy[1], 0.0)
        rows = [[self.scale * v + 0.0 for v in row] + [offset[i] + 0.0]
                for i, row in enumerate(UP_AXES[self.up_axis])]
        return rows + [[0.0, 0.0, 0.0, 1.0]]

    def apply(self, triangles):
        rows = self.matrix()[:3]
        return [tuple(tuple(r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + r[3] for r in rows)
                      for p in triangle) for triangle in triangles]


@dataclass(frozen=True)
class Level:
    """A horizontal surface: its area-weighted height and its area."""
    elevation: float
    area: float


@dataclass
class Survey:
    frame: Frame
    triangles: list  # in the map frame
    levels: list  # every horizontal level, lowest first
    floor_elevation: float
    floor: list  # the floor's triangles, projected to XY
    walls: list  # (height above floor, (x, y), (x, y)) cross-sections
    floor_spread: float = 0.0  # standard deviation of the floor's height about its plane, m
    floor_tilt_deg: float = 0.0  # of the fitted plane; 0 when the floor was named or the fit is refused
    floor_tolerance: float = FLOOR_TOLERANCE_M  # the support tolerance used
    tolerance_limited: bool = False  # the spread asked for more than FLOOR_TOLERANCE_MAX_M
    floor_fitted: bool = True  # False when a named level was taken as level
    floor_levels: tuple = ()  # indices into `levels` of those holding part of the floor
    floor_members: frozenset = frozenset()  # the floor's triangles (3D); never obstacles


def _tilt(triangle):
    """(cosine of the angle between the face and level, area)."""
    a, b, c = triangle
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    normal = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    length = math.hypot(*normal)
    if length < 1e-12:
        return None, 0.0
    return abs(normal[2]) / length, length / 2


def _levels(flat):
    """Group (height, area, triangle) into levels, each spanning at most
    FLOOR_TOLERANCE_M from its lowest triangle, so a slope cannot chain into
    one level. Also the lowest height of each, to place a triangle in its level."""
    groups = []  # [lowest height, area-weighted height sum, area]
    for height, area, *_ in sorted(flat, key=lambda item: item[0]):
        if not groups or height - groups[-1][0] > FLOOR_TOLERANCE_M:
            groups.append([height, 0.0, 0.0])
        groups[-1][1] += height * area
        groups[-1][2] += area
    return ([Level(total / area, area) for _, total, area in groups],
            [lowest for lowest, _, _ in groups])


def _section(triangle, z):
    """The segment where the triangle meets height z, or None."""
    found = []
    for a, b in zip(triangle, triangle[1:] + triangle[:1]):
        if (a[2] - z) * (b[2] - z) < 0 or a[2] == z != b[2]:
            t = (z - a[2]) / (b[2] - a[2])
            found.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return (found[0], found[1]) if len(found) == 2 else None


def _residual(plane, item):
    """Height of a flat triangle above the plane (a, b, c): z = a x + b y + c."""
    return item[0] - (plane[0] * item[3][0] + plane[1] * item[3][1] + plane[2])


def _fit_plane(items):
    """Area-weighted least-squares plane through the triangle centroids, or the
    level one when they do not span a plane or it tilts too much."""
    weight = sum(item[1] for item in items)
    if weight <= 0:
        raise SurveyError("the floor plane fits no horizontal surface")
    mx, my, mz = (sum(item[1] * v for item, v in zip(items, column)) / weight
                  for column in ([i[3][0] for i in items], [i[3][1] for i in items],
                                 [i[0] for i in items]))
    sxx = sum(i[1] * (i[3][0] - mx) ** 2 for i in items)
    syy = sum(i[1] * (i[3][1] - my) ** 2 for i in items)
    sxy = sum(i[1] * (i[3][0] - mx) * (i[3][1] - my) for i in items)
    sxz = sum(i[1] * (i[3][0] - mx) * (i[0] - mz) for i in items)
    syz = sum(i[1] * (i[3][1] - my) * (i[0] - mz) for i in items)
    det = sxx * syy - sxy * sxy
    if det > 1e-9 * max(sxx * syy, 1e-12):
        a, b = (sxz * syy - syz * sxy) / det, (syz * sxx - sxz * sxy) / det
        if math.hypot(a, b) <= math.tan(math.radians(FLOOR_PLANE_TILT_MAX_DEG)):
            return (a, b, mz - a * mx - b * my)
    return (0.0, 0.0, mz)


def _tolerance(plane, items):
    """(support tolerance, whether the limit capped it) for the spread about
    `plane` of `items`, which the caller takes from within FLOOR_TOLERANCE_MAX_M
    of it: measuring only what the current tolerance keeps would shrink the
    spread it asks for."""
    weight = sum(item[1] for item in items)
    if weight <= 0:
        raise SurveyError("the floor plane fits no horizontal surface")
    sigma = math.sqrt(sum(item[1] * _residual(plane, item) ** 2 for item in items) / weight)
    wanted = max(FLOOR_TOLERANCE_M, FLOOR_SPREAD_SIGMAS * sigma)
    return min(wanted, FLOOR_TOLERANCE_MAX_M), wanted > FLOOR_TOLERANCE_MAX_M


def _connected(items):
    """The items on the largest connected stretch of floor (on the outline's
    grid), so a flat surface elsewhere at about the floor's height is not
    taken as floor."""
    cells = [floor_cells([tuple((p[0], p[1]) for p in item[2])]) for item in items]
    regions = list(_regions(set().union(*cells)))
    if not regions:
        return items
    largest = max(regions, key=lambda region: (len(region), min(region)))
    return [item for item, own in zip(items, cells) if own & largest]


def _seed(ordered):
    """The height to start the floor fit from: the window with the most area
    among the lowest ones with at least FLOOR_MIN_SHARE of the best support."""
    heights = [item[0] for item in ordered]
    total = [0.0]
    for item in ordered:
        total.append(total[-1] + item[1])
    support = [total[bisect_right(heights, h + FLOOR_TOLERANCE_M)]
               - total[bisect_left(heights, h - FLOOR_TOLERANCE_M)] for h in heights]
    wanted = FLOOR_MIN_SHARE * max(support)
    candidates = [i for i, value in enumerate(support) if value >= wanted]
    cluster = [candidates[0]]
    for i in candidates[1:]:
        if heights[i] - heights[cluster[-1]] > 2 * FLOOR_TOLERANCE_M:
            break
        cluster.append(i)
    return heights[max(cluster, key=lambda i: (support[i], -i))]


def _fit_floor(flat, seed=None):
    """(plane, tolerance, limited, members) of the dominant horizontal surface that is
    lowest and has at least FLOOR_MIN_SHARE of the best support, or of the
    surface at `seed` when a height is named. The seed is otherwise the
    height window with the most area, so a noisy floor is found at its middle,
    not at its lower edge; a plane fitted to what it supports then follows a
    slight tilt, and the tolerance follows the spread about it. A named height
    gets the same fit, so a floor found once is found again from its own
    recorded elevation."""
    ordered = sorted(flat, key=lambda item: item[0])
    peak = _seed(ordered) if seed is None else seed
    members = [item for item in ordered if abs(item[0] - peak) <= FLOOR_TOLERANCE_M]
    if not members:
        raise SurveyError("no horizontal surface at %g m" % peak)
    plane, tolerance, limited = (0.0, 0.0, peak), FLOOR_TOLERANCE_M, False
    for _ in range(FLOOR_FIT_ROUNDS):
        plane = _fit_plane(members)
        tolerance, limited = _tolerance(plane, _connected(
            [item for item in ordered if abs(_residual(plane, item)) <= FLOOR_TOLERANCE_MAX_M]))
        update = _connected([item for item in ordered if abs(_residual(plane, item)) <= tolerance])
        if [id(item) for item in update] == [id(item) for item in members]:
            break
        members = update
    return plane, tolerance, limited, members


def survey(scene, frame=Frame(), floor_elevation=None, fitted=False):
    """The `Survey` of a `gltf.Scene`. The floor is the lowest dominant
    horizontal surface (see `_fit_floor`). `floor_elevation` names a level
    instead, which is taken as level with FLOOR_TOLERANCE_M; with `fitted` it
    is the elevation of a floor found before, and seeds the same fit, so the
    same floor is found again."""
    triangles = frame.apply(scene.triangles())
    coordinates = [p for triangle in triangles for p in triangle]
    for axis in range(3):
        values = [p[axis] for p in coordinates]
        if max(values) - min(values) > MAX_EXTENT_M:
            raise SurveyError("the scene spans over %g m; check the scale" % MAX_EXTENT_M)
    level_cos = math.cos(math.radians(FLOOR_TILT_DEG))
    wall_cos = math.sin(math.radians(WALL_TILT_DEG))
    flat, upright = [], []
    for triangle in triangles:
        tilt, area = _tilt(triangle)
        if tilt is None:
            continue
        if tilt >= level_cos:
            flat.append((sum(p[2] for p in triangle) / 3, area, triangle,
                         tuple(sum(p[i] for p in triangle) / 3 for i in (0, 1))))
        elif tilt <= wall_cos:
            upright.append(triangle)
    levels, lowest = _levels(flat)
    if not levels:
        raise SurveyError("no horizontal surface to take as the floor")
    if floor_elevation is None or fitted:
        plane, tolerance, limited, members = _fit_floor(flat, floor_elevation)
    else:
        chosen = min(levels, key=lambda level: abs(level.elevation - floor_elevation))
        if abs(chosen.elevation - floor_elevation) > FLOOR_TOLERANCE_M:
            raise SurveyError("no horizontal surface at %g m" % floor_elevation)
        plane, tolerance, limited = (0.0, 0.0, chosen.elevation), FLOOR_TOLERANCE_M, False
        members = [item for item in flat if abs(_residual(plane, item)) <= tolerance]
    # By distance from the plane, not by level: a noisy floor that straddles
    # several levels is still one floor.
    weight = sum(item[1] for item in members)
    spread = math.sqrt(sum(item[1] * _residual(plane, item) ** 2 for item in members) / weight)
    cx, cy = (sum(item[1] * item[3][i] for item in members) / weight for i in (0, 1))
    elevation = plane[0] * cx + plane[1] * cy + plane[2]
    floor = [tuple((p[0], p[1]) for p in item[2]) for item in members]
    walls = []
    for height in WALL_HEIGHTS_M:
        for triangle in upright:
            segment = _section(triangle, elevation + height)
            if segment:
                walls.append((height,) + segment)
    return Survey(frame, triangles, levels, elevation, floor, walls, spread,
                  math.degrees(math.atan(math.hypot(plane[0], plane[1]))), tolerance, limited,
                  floor_elevation is None or fitted,
                  tuple(sorted({bisect_right(lowest, item[0]) - 1 for item in members})),
                  frozenset(item[2] for item in _connected(members)))


# --- Floor support and outline ----------------------------------------------

def centre(cell):
    return ((cell[0] + 0.5) * CELL_M, (cell[1] + 0.5) * CELL_M)


def cell_span(low, high):
    """Indices of the cells whose centres lie from `low` to `high`."""
    return range(math.ceil(low / CELL_M - 0.5 - 1e-6), math.floor(high / CELL_M - 0.5 + 1e-6) + 1)


def floor_cells(floor):
    """The cells whose centre a floor triangle covers."""
    cells = set()
    for a, b, c in floor:
        sign = 1 if geometry.cross(a, b, c) >= 0 else -1
        for i in cell_span(min(a[0], b[0], c[0]), max(a[0], b[0], c[0])):
            for j in cell_span(min(a[1], b[1], c[1]), max(a[1], b[1], c[1])):
                p = centre((i, j))
                if all(sign * geometry.cross(u, v, p) >= -1e-6
                       for u, v in ((a, b), (b, c), (c, a))):
                    cells.add((i, j))
    return cells


def _neighbours(cell):
    i, j = cell
    return ((i + 1, j), (i, j + 1), (i - 1, j), (i, j - 1))


def _regions(cells):
    remaining = set(cells)
    while remaining:
        region = {remaining.pop()}
        queue = list(region)
        while queue:
            for near in _neighbours(queue.pop()):
                if near in remaining:
                    remaining.remove(near)
                    region.add(near)
                    queue.append(near)
        yield region


def _loops(region):
    """The region's boundary as loops of grid corners, interior on the left:
    the outline runs counterclockwise and holes clockwise."""
    ahead = defaultdict(list)
    for i, j in region:
        corners = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
        for side, near in enumerate(((i, j - 1), (i + 1, j), (i, j + 1), (i - 1, j))):
            if near not in region:
                ahead[corners[side]].append(corners[(side + 1) % 4])
    loops = []
    while ahead:
        start = here = min(ahead)
        previous = None
        loop = []
        while True:
            options = ahead[here]
            if len(options) > 1 and previous:
                # Two cells meet only at this corner: turn left, which keeps
                # each loop from crossing itself.
                dx, dy = here[0] - previous[0], here[1] - previous[1]
                step = (here[0] - dy, here[1] + dx)
                following = step if step in options else options[0]
            else:
                following = options[0]
            options.remove(following)
            if not options:
                del ahead[here]
            loop.append(here)
            previous, here = here, following
            if here == start:
                break
        loops.append(loop)
    return loops


def _room_region(floor, selection):
    """(floor cells, the largest connected region of them). With a
    `selection` polygon, only cells whose centre is inside it count, so the
    room is taken from the selection before anything is proposed."""
    cells = floor_cells(floor)
    if selection is not None:
        chosen = {cell for cell in cells if geometry.inside(centre(cell), selection)}
        if not chosen:
            raise SurveyError("the room selection covers no floor")
    else:
        chosen = cells
    regions = list(_regions(chosen))
    if not regions:
        raise SurveyError("the floor covers no grid cell")
    return cells, max(regions, key=lambda region: (len(region), min(region)))


def _clusters(edges):
    """Groups of cell edges with an end within OPENING_GAP_CELLS of an end of
    another in the group: one opening, however ragged its edge."""
    gap = OPENING_GAP_CELLS
    buckets = defaultdict(list)
    for index, edge in enumerate(edges):
        for x, y in edge:
            buckets[(x // gap, y // gap)].append((index, (x, y)))
    seen = set()
    for start in range(len(edges)):
        if start in seen:
            continue
        seen.add(start)
        group, queue = [], [start]
        while queue:
            here = queue.pop()
            group.append(here)
            for x, y in edges[here]:
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for other, end in buckets.get((x // gap + dx, y // gap + dy), ()):
                            if other not in seen and math.dist((x, y), end) <= gap:
                                seen.add(other)
                                queue.append(other)
        yield [edges[index] for index in group]


def openings(floor, selection, min_length=OPENING_MIN_M):
    """Segments (a, b) where the selected room's floor goes on beyond the
    selection: candidates for `closed_doorways_xy_m`. Cut edges that touch, or
    are separated by no more than OPENING_GAP_CELLS cells (a stair-stepped or
    ragged edge, noise in the floor beyond), are one opening, drawn as one
    straight segment between its two farthest corners. Openings shorter than
    `min_length` metres are dropped: a cell or two is noise, not a doorway."""
    cells, region = _room_region(floor, selection)
    cut = []  # (a, b) edge of a region cell whose neighbour is floor outside it
    for i, j in region:
        corners = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
        for side, near in enumerate(((i, j - 1), (i + 1, j), (i, j + 1), (i - 1, j))):
            if near in cells and near not in region:
                cut.append((corners[side], corners[(side + 1) % 4]))
    found = []
    for group in _clusters(sorted(cut)):
        corners = sorted({corner for edge in group for corner in edge})
        # Two sweeps find the farthest pair of a stretch that is nearly straight.
        a = max(corners, key=lambda p: (math.dist(p, corners[0]), p))
        b = max(corners, key=lambda p: (math.dist(p, a), p))
        a, b = min(a, b), max(a, b)
        if math.dist(a, b) * CELL_M >= min_length - 1e-9:
            found.append([geometry.point((a[0] * CELL_M, a[1] * CELL_M)),
                          geometry.point((b[0] * CELL_M, b[1] * CELL_M))])
    return sorted(found)


def outline(floor, selection=None):
    """(outline, holes) of the largest connected floor region, to CELL_M,
    within the `selection` polygon if one is given."""
    largest = _room_region(floor, selection)[1]
    polygons = [geometry.drop_collinear([(i * CELL_M, j * CELL_M) for i, j in loop])
                for loop in _loops(largest)]
    outer = max(polygons, key=geometry.signed_area)
    holes = [geometry.normalise(p) for p in polygons if p is not outer]
    return geometry.normalise(outer), sorted(holes)


# --- Obstacle footprints ----------------------------------------------------

def _clip(polygon, z, keep_above):
    """The part of a 3D polygon on one side of height z."""
    result = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        a_in = a[2] >= z if keep_above else a[2] <= z
        b_in = b[2] >= z if keep_above else b[2] <= z
        if a_in:
            result.append(a)
        if a_in != b_in:
            t = (z - a[2]) / (b[2] - a[2])
            result.append(tuple(a[i] + t * (b[i] - a[i]) for i in range(3)))
    return result


def _reaches_into(points, shell, margin):
    """Whether the outline of `points` goes farther than `margin` inside."""
    samples = [(sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))]
    for a, b in geometry.edges(points):
        steps = max(1, math.ceil(math.dist(a, b) / max(margin, CELL_M)))
        samples.extend((a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps)
                       for i in range(steps))
    return any(geometry.inside(p, shell) and geometry.boundary_distance(p, shell) > margin
               for p in samples)


def _covers(polygon, cell):
    """Whether a convex polygon overlaps the grid cell by more than
    OVERLAP_M (separating-axis test)."""
    x, y = cell[0] * CELL_M, cell[1] * CELL_M
    xs, ys = [p[0] for p in polygon], [p[1] for p in polygon]
    if (max(xs) <= x + OVERLAP_M or min(xs) >= x + CELL_M - OVERLAP_M
            or max(ys) <= y + OVERLAP_M or min(ys) >= y + CELL_M - OVERLAP_M):
        return False
    corners = ((x, y), (x + CELL_M, y), (x + CELL_M, y + CELL_M), (x, y + CELL_M))
    for a, b in geometry.edges(polygon):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        nx, ny = (a[1] - b[1]) / length, (b[0] - a[0]) / length
        own = [nx * p[0] + ny * p[1] for p in polygon]
        theirs = [nx * p[0] + ny * p[1] for p in corners]
        if max(own) <= min(theirs) + OVERLAP_M or max(theirs) <= min(own) + OVERLAP_M:
            return False
    return True


def _occupied(polygon):
    """(the grid cells a convex polygon overlaps, or None and the polygon's
    end points when it has no area, such as a wall face seen edge on)."""
    hull = geometry.convex_hull(polygon)
    if len(hull) < 3 or geometry.signed_area(hull) < THIN_M * THIN_M:
        ends = hull or polygon
        return None, (ends[0], ends[-1])
    xs, ys = [p[0] for p in hull], [p[1] for p in hull]
    half = CELL_M / 2
    return {(i, j) for i in cell_span(min(xs) - half, max(xs) + half)
            for j in cell_span(min(ys) - half, max(ys) + half) if _covers(hull, (i, j))}, None


def _touched(segment):
    """The cells within THIN_M of a face seen edge on."""
    (ax, ay), (bx, by) = segment
    half = CELL_M / 2
    return {(i, j)
            for i in cell_span(min(ax, bx) - THIN_M - half, max(ax, bx) + THIN_M + half)
            for j in cell_span(min(ay, by) - THIN_M - half, max(ay, by) + THIN_M + half)
            if _covers(geometry.convex_hull([(x + dx, y + dy) for x, y in segment
                                             for dx in (-THIN_M, THIN_M) for dy in (-THIN_M, THIN_M)]),
                       (i, j))}


def _pieces(segment):
    """The segment cut into runs of about one cell, so that a face that lies
    along a solid in part is only kept where it stands apart from it."""
    (ax, ay), (bx, by) = segment
    count = max(1, math.ceil(math.dist(segment[0], segment[1]) / CELL_M))
    points = [(ax + (bx - ax) * k / count, ay + (by - ay) * k / count) for k in range(count + 1)]
    return list(zip(points, points[1:]))


def _side(triangle, face):
    """+1 when the triangle's front (by winding) looks to the left of the
    segment `face` it shows edge on, -1 to the right, 0 when it looks along
    it or up or down."""
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = triangle
    nx = (by - ay) * (cz - az) - (bz - az) * (cy - ay)
    ny = (bz - az) * (cx - ax) - (bx - ax) * (cz - az)
    (px, py), (qx, qy) = face
    across = nx * (py - qy) + ny * (qx - px)
    return (across > 1e-12) - (across < -1e-12)


def _filled(faces):
    """Cells between the faces seen edge on, one connected object at a time (faces
    that meet within a grid cell), so that an open face elsewhere cannot spoil the
    pairing of a solid that happens to share a row with it. `faces` are
    (segment, side) pairs, `side` being which way the face looks (see _paired)."""
    parent = {}

    def root(key):
        while parent.setdefault(key, key) != key:
            parent[key] = parent[parent[key]]
            key = parent[key]
        return key

    owner = {}
    for index, (segment, _) in enumerate(faces):
        parent.setdefault(index, index)
        for point in [p for piece in _pieces(segment) for p in piece]:
            key = (math.floor(point[0] / CELL_M + 1e-6), math.floor(point[1] / CELL_M + 1e-6))
            parent[root(index)] = root(owner.setdefault(key, index))
    groups = defaultdict(list)
    for index, face in enumerate(faces):
        groups[root(index)].append(face)
    cells = set()
    for group in groups.values():
        cells |= _paired(group)
    return cells


def _paired(faces):
    """Cells inside one object's solids, from its faces seen edge on. A face
    looks away from the solid it bounds (`side` is +1 when that is to the left
    of the segment from its first to its second end, -1 to the right, 0 when
    the mesh does not say). Along each row (and column) of cell centres, a
    solid starts at a face that looks back along the line and ends at the next
    face that looks forward, so a wall that looks into a room, an unmatched
    face, or a solid that is not closed along the line fills nothing. A cell
    is filled only when both its row and its column say so."""
    result = None
    for axis in (0, 1):
        lines = defaultdict(set)
        for (a, b), side in faces:
            low, high = sorted((a[axis ^ 1], b[axis ^ 1]))
            if high - low < 1e-9 or not side:
                continue
            # Which way the face looks along the line: the left normal of a->b
            # is (-dy, dx).
            looks = -side * (b[1] - a[1]) if axis == 0 else side * (b[0] - a[0])
            for k in cell_span(low, high):
                at = (k + 0.5) * CELL_M
                if low - 1e-9 <= at < high - 1e-9:
                    t = (at - a[axis ^ 1]) / (b[axis ^ 1] - a[axis ^ 1])
                    lines[k].add((round(a[axis] + t * (b[axis] - a[axis]), 6), looks > 0))
        cells = set()
        for k, crossings in lines.items():
            depth, start = 0, None
            for position in sorted({at for at, _ in crossings}):
                # Faces that end a solid come before those that start one, so
                # that a face lying on another solid's does not undo it.
                for forward in (True, False):
                    if (position, forward) not in crossings:
                        continue
                    if forward and depth:
                        depth -= 1
                        if not depth:
                            cells |= {(m, k) if axis == 0 else (k, m)
                                      for m in cell_span(start - 1e-6, position + 1e-6)}
                    elif not forward:
                        if not depth:
                            start = position
                        depth += 1
        result = cells if result is None else result & cells
    return result


def _solid(region):
    """The region as polygons with no holes: one that encloses floor is cut at
    the column where the enclosed floor starts, so that no polygon covers it."""
    loops = _loops(region)
    holes = [loop for loop in loops if geometry.signed_area(loop) < 0]
    if not holes:
        return loops
    cut = min(corner[0] for corner in holes[0])
    polygons = []
    for part in ({c for c in region if c[0] < cut}, {c for c in region if c[0] >= cut}):
        for piece in _regions(part):
            polygons += _solid(piece)
    return polygons


def default_band(room):
    """The height band used when none is given: from the larger of the fixed
    lower edge and the floor's support tolerance, since rough floor just outside
    the fit would otherwise show up as many strips of obstacle. A floor at the
    minimum tolerance (FLOOR_TOLERANCE_M: a clean scan, or a named level) is
    not rough, so it keeps the fixed edge."""
    if room.floor_tolerance <= FLOOR_TOLERANCE_M:
        return HEIGHT_BAND_M
    return (max(HEIGHT_BAND_M[0], room.floor_tolerance), HEIGHT_BAND_M[1])


def footprints(room, shell, band=None, wall_margin=WALL_MARGIN_M):
    """Footprints of the geometry that stands in the height band inside the
    shell, to the CELL_M grid: the connected occupied regions, traced as they
    are, so an L-shaped wall run stays an L. Geometry within `wall_margin` of
    the shell is the wall. A region round a patch of floor is cut so that the
    polygons have no holes; they may then share an edge. A triangle that is
    part of the fitted floor is never an obstacle, whatever its height: the
    support tolerance can exceed the band's lower edge, and a near-level
    surface in between is floor (it supports the outline), not something to
    avoid. Membership is used rather than raising the band by the tolerance,
    which would also hide real low obstacles."""
    band = band or default_band(room)
    low, high = room.floor_elevation + band[0], room.floor_elevation + band[1]
    cells, faces = set(), []
    for triangle in room.triangles:
        heights = [p[2] for p in triangle]
        if max(heights) < low or min(heights) > high or triangle in room.floor_members:
            continue
        clipped = _clip(_clip(list(triangle), low, True), high, False)
        points = [(p[0], p[1]) for p in clipped]
        if points and _reaches_into(points, shell, wall_margin):
            covered, face = _occupied(points)
            if face:
                faces.append((face, _side(triangle, face)))
            else:
                cells |= covered
    cells |= _filled(faces)
    # A face the pairing did not reach (an open surface, or a post thinner
    # than the grid) still has to show up as something to avoid.
    for face, _ in faces:
        for piece in _pieces(face):
            near = _touched(piece)
            if not near & cells:
                cells |= near
    result = []
    for region in _regions(cells):
        for loop in _solid(region):
            result.append(geometry.normalise(
                geometry.drop_collinear([(i * CELL_M, j * CELL_M) for i, j in loop])))
    return sorted(result)
