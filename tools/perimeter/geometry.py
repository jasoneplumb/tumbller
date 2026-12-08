"""Plane geometry in the map frame. Points are (x, y) in metres; a polygon is a
list of points, not closed by repeating the first."""

import math

DECIMALS = 4  # map coordinates are kept to 0.1 mm
TOUCH = 1e-6


def point(p):
    """The point rounded to map precision, without negative zeros."""
    return (round(p[0], DECIMALS) + 0.0, round(p[1], DECIMALS) + 0.0)


def edges(polygon):
    return zip(polygon, polygon[1:] + polygon[:1])


def signed_area(polygon):
    """Positive when the vertices run counterclockwise."""
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in edges(polygon)) / 2


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def closest_on_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx
                                                     + (p[1] - a[1]) * dy) / length2))
    return (a[0] + t * dx, a[1] + t * dy)


def segment_distance(p, a, b):
    return math.dist(p, closest_on_segment(p, a, b))


def boundary_distance(p, polygon):
    return min(segment_distance(p, a, b) for a, b in edges(polygon))


def inside(p, polygon):
    """Even-odd test; a point on the boundary may go either way."""
    result = False
    for (ax, ay), (bx, by) in edges(polygon):
        if (ay > p[1]) != (by > p[1]) and p[0] < ax + (p[1] - ay) * (bx - ax) / (by - ay):
            result = not result
    return result


def contains(polygon, p, tolerance=TOUCH):
    """Inside the polygon or within `tolerance` of its boundary."""
    return inside(p, polygon) or boundary_distance(p, polygon) <= tolerance


def segments_cross(a, b, c, d):
    """True when the two segments cross at a point inside both."""
    d1, d2 = cross(c, d, a), cross(c, d, b)
    d3, d4 = cross(a, b, c), cross(a, b, d)
    return (min(d1, d2) < -TOUCH and max(d1, d2) > TOUCH
            and min(d3, d4) < -TOUCH and max(d3, d4) > TOUCH)


def segment_gap(a, b, c, d):
    """Distance between two segments."""
    if segments_cross(a, b, c, d):
        return 0.0
    return min(segment_distance(a, c, d), segment_distance(b, c, d),
               segment_distance(c, a, b), segment_distance(d, a, b))


def midpoint(a, b):
    return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)


def is_simple(polygon):
    """At least three distinct vertices, some area, no self-intersection."""
    if len(polygon) < 3 or abs(signed_area(polygon)) <= TOUCH:
        return False
    sides = list(edges(polygon))
    count = len(sides)
    for i, (a, b) in enumerate(sides):
        for j in range(i + 1, count):
            c, d = sides[j]
            if j == i + 1 or (i == 0 and j == count - 1):
                continue
            if segment_gap(a, b, c, d) <= TOUCH:
                return False
    return True


def within(inner, outer, tolerance=TOUCH):
    """Every part of `inner`'s boundary is inside or on `outer`."""
    for a, b in edges(inner):
        middle = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        if not (contains(outer, a, tolerance) and contains(outer, middle, tolerance)):
            return False
        if any(segments_cross(a, b, c, d) for c, d in edges(outer)):
            return False
    return True


def drop_collinear(polygon):
    """Without repeated vertices and vertices on a straight run."""
    result = list(polygon)
    index = 0
    while len(result) > 2 and index < len(result):
        before, here, after = result[index - 1], result[index], result[(index + 1) % len(result)]
        if segment_distance(here, before, after) <= TOUCH or math.dist(before, here) <= TOUCH:
            del result[index]
            index = max(index - 1, 0)
        else:
            index += 1
    return result


def normalise(polygon):
    """Map precision, counterclockwise, starting at the lowest (then leftmost)
    vertex, so equal outlines compare equal."""
    result = [point(p) for p in polygon]
    result = [p for i, p in enumerate(result) if p != result[i - 1]]
    if signed_area(result) < 0:
        result.reverse()
    if not result:
        return result
    first = min(range(len(result)), key=lambda i: (result[i][1], result[i][0]))
    return result[first:] + result[:first]


def convex_hull(points):
    """Counterclockwise hull; fewer than three points when they are collinear."""
    ordered = sorted(set(points))
    if len(ordered) < 3:
        return ordered

    def half(sequence):
        chain = []
        for p in sequence:
            while len(chain) > 1 and cross(chain[-2], chain[-1], p) <= 0:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return half(ordered) + half(reversed(ordered))


def _insert_on_boundary(polygon, p, tolerance):
    """(polygon with a vertex at p's place on the boundary, that vertex), or
    None when p is farther than `tolerance` from the boundary."""
    for vertex in polygon:
        if math.dist(vertex, p) <= tolerance:
            return polygon, vertex
    index, (a, b) = min(enumerate(edges(polygon)),
                        key=lambda item: segment_distance(p, *item[1]))
    if segment_distance(p, a, b) > tolerance:
        return None
    vertex = closest_on_segment(p, a, b)
    return polygon[:index + 1] + [vertex] + polygon[index + 1:], vertex


def split_by_chord(polygon, a, b, tolerance):
    """Cut the polygon along the segment a-b, whose ends lie on its boundary.
    Returns [polygon] when the segment already runs along the boundary, the two
    pieces when it runs across the inside, and None when it does neither."""
    middle = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    first = _insert_on_boundary(polygon, a, tolerance)
    if first is None:
        return None
    second = _insert_on_boundary(first[0], b, tolerance)
    if second is None:
        return None
    ring, start, end = second[0], first[1], second[1]
    if all(boundary_distance(p, polygon) <= tolerance
           for p in (middle, ((a[0] + middle[0]) / 2, (a[1] + middle[1]) / 2),
                     ((b[0] + middle[0]) / 2, (b[1] + middle[1]) / 2))):
        return [polygon]
    if not inside(middle, polygon) or any(segments_cross(start, end, c, d)
                                          for c, d in edges(ring)):
        return None
    i, j = sorted((ring.index(start), ring.index(end)))
    return [ring[i:j + 1], ring[j:] + ring[:i + 1]]
