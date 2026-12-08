"""The boundary of the space left for the axle centre: inside every area, and at
least a given offset from every wall and obstacle edge.

The excluded zone of each edge is a rectangle of half-width `offset`; the gap
at each vertex is filled by a polygon drawn around the arc, with one mitre
point per quarter turn or less. So the zone holds every point closer than
`offset` to an edge, square corners stay square, and the loops returned are
never closer than `offset`.
"""

import math

from . import geometry

_SNAP = 1e-6  # points closer than this are one node
_SIDE = 1e-7  # how far off a piece of boundary its two sides are sampled
_ON_EDGE = 1e-9


def _unit(a, b):
    length = math.dist(a, b)
    return ((b[0] - a[0]) / length, (b[1] - a[1]) / length)


def _zone(ring, offset):
    """Convex counterclockwise polygons covering everything within `offset` of
    the ring's edges. A ring of two points is an open wall segment."""
    pieces = []
    for index, here in enumerate(ring):
        before, after = ring[index - 1], ring[(index + 1) % len(ring)]
        ux, uy = _unit(here, after)
        nx, ny = -uy * offset, ux * offset
        pieces.append([(here[0] - nx, here[1] - ny), (after[0] - nx, after[1] - ny),
                       (after[0] + nx, after[1] + ny), (here[0] + nx, here[1] + ny)])
        vx, vy = _unit(before, here)
        turn = math.atan2(vx * uy - vy * ux, vx * ux + vy * uy)
        if abs(turn) <= _ON_EDGE:
            continue
        # The gap is on the outer side of the turn.
        side = -math.pi / 2 if turn > 0 else math.pi / 2
        first = math.atan2(vy, vx) + side
        steps = math.ceil(abs(turn) / (math.pi / 2) - 1e-6)
        step = turn / steps
        arc = [(offset, first)]
        arc += [(offset / math.cos(step / 2), first + step * (k + 0.5)) for k in range(steps)]
        arc.append((offset, first + turn))
        fan = [here] + [(here[0] + r * math.cos(a), here[1] + r * math.sin(a)) for r, a in arc]
        if turn < 0:
            fan.reverse()
        pieces.append(fan)
    return pieces


def _box(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return (min(xs) - _SNAP, min(ys) - _SNAP, max(xs) + _SNAP, max(ys) + _SNAP)


def _boxes_meet(a, b):
    return a[0] <= b[2] and b[0] <= a[2] and a[1] <= b[3] and b[1] <= a[3]


class _Space:
    def __init__(self, areas, holes, walls, offset):
        self.areas = areas
        self.holes = holes
        self.pieces = []
        for ring in list(areas) + list(holes) + [list(wall) for wall in walls]:
            for piece in _zone(ring, offset):
                sides = [(a, b) for a, b in geometry.edges(piece) if math.dist(a, b) > _SNAP]
                self.pieces.append((_box(piece), sides))

    def free(self, p):
        for (left, bottom, right, top), sides in self.pieces:
            if (left <= p[0] <= right and bottom <= p[1] <= top
                    and all(geometry.cross(a, b, p) > _ON_EDGE * math.dist(a, b)
                            for a, b in sides)):
                return False
        return (all(geometry.inside(p, area) for area in self.areas)
                and not any(geometry.inside(p, hole) for hole in self.holes))


def _cuts(a, b, c, d):
    """Parameters along a-b at which c-d meets it."""
    rx, ry = b[0] - a[0], b[1] - a[1]
    sx, sy = d[0] - c[0], d[1] - c[1]
    length = math.hypot(rx, ry)
    denominator = rx * sy - ry * sx
    slack = _SNAP / length
    if abs(denominator) <= _ON_EDGE * length * math.hypot(sx, sy):
        if abs(geometry.cross(a, b, c)) > _SNAP * length:
            return []
        found = [((p[0] - a[0]) * rx + (p[1] - a[1]) * ry) / (length * length) for p in (c, d)]
    else:
        t = ((c[0] - a[0]) * sy - (c[1] - a[1]) * sx) / denominator
        u = ((c[0] - a[0]) * ry - (c[1] - a[1]) * rx) / denominator
        reach = _SNAP / math.hypot(sx, sy)
        found = [t] if -reach <= u <= 1 + reach else []
    return [t for t in found if slack < t < 1 - slack]


class _Nodes:
    def __init__(self):
        self.points = []
        self.cells = {}

    def at(self, p):
        i, j = math.floor(p[0] / _SNAP), math.floor(p[1] / _SNAP)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for node in self.cells.get((i + di, j + dj), ()):
                    if math.dist(self.points[node], p) <= _SNAP:
                        return node
        self.points.append(p)
        self.cells.setdefault((i, j), []).append(len(self.points) - 1)
        return len(self.points) - 1


def _boundary(space):
    """The directed pieces of the zones' sides that have free space on one side,
    each with that space on its left. Returns (node points, {from: [to]})."""
    sides = [(_box((a, b)), a, b) for _, piece in space.pieces for a, b in piece]
    sides.sort(key=lambda side: side[0][0])
    cuts = [[0.0, 1.0] for _ in sides]
    for i, (box, a, b) in enumerate(sides):
        for j in range(i + 1, len(sides)):
            other, c, d = sides[j]
            if other[0] > box[2]:
                break
            if _boxes_meet(box, other):
                cuts[i] += _cuts(a, b, c, d)
                cuts[j] += _cuts(c, d, a, b)

    nodes = _Nodes()
    seen = set()
    out = {}
    for (_, a, b), where in zip(sides, cuts):
        ends = [nodes.at((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
                for t in sorted(where)]
        for start, end in zip(ends, ends[1:]):
            key = (min(start, end), max(start, end))
            if start == end or key in seen:
                continue
            seen.add(key)
            p, q = nodes.points[start], nodes.points[end]
            ux, uy = _unit(p, q)
            mx, my = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
            left = space.free((mx - uy * _SIDE, my + ux * _SIDE))
            right = space.free((mx + uy * _SIDE, my - ux * _SIDE))
            if left == right:
                continue
            if right:
                start, end = end, start
            out.setdefault(start, []).append(end)
    return nodes.points, out


def free_loops(areas, holes, walls, offset):
    """The closed boundaries of the free space: counterclockwise around a free
    region, clockwise around an obstruction within one. `areas` are polygons the
    point must be inside, `holes` polygons it must be outside, and `walls`
    extra two-point segments to keep away from."""
    points, out = _boundary(_Space(areas, holes, walls, offset))

    def direction(a, b):
        return math.atan2(points[b][1] - points[a][1], points[b][0] - points[a][0])

    def clockwise_from(back, a, b):
        angle = (back - direction(a, b)) % (2 * math.pi)
        return angle if angle > 1e-9 else 2 * math.pi

    used = set()
    loops = []
    for first in sorted(out):
        for second in out[first]:
            if (first, second) in used:
                continue
            a, b = first, second
            loop = []
            while (a, b) not in used:
                used.add((a, b))
                loop.append(points[a])
                back = direction(b, a)
                if not out.get(b):
                    raise ValueError("the free space boundary does not close")
                a, b = b, min(out[b], key=lambda c: clockwise_from(back, b, c))
            if (a, b) != (first, second):
                raise ValueError("the free space boundary does not close")
            loop = geometry.drop_collinear(loop)
            if len(loop) > 2 and abs(geometry.signed_area(loop)) > _SNAP:
                loops.append(loop)
    return loops
