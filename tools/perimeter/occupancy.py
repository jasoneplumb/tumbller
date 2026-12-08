"""The live occupancy grid and a simulated forward depth sensor
(docs/perimeter/map-and-route.md, "Detour around a new obstruction").

A cell is occupied, observed free, or unknown. An observation older than the age
limit is unknown again. Nothing but a positive observation, or the robot
standing on it, makes a cell free.

The sensor is two-dimensional: whatever a ray hits hides all that is behind it.
Its range, field of view and age limit are made-up values, not measurements of
the phone.
"""

import math
from dataclasses import dataclass

from . import geometry

CELL_M = 0.05  # the design's candidate size, to be validated on real returns
HALF_DIAGONAL_M = CELL_M * math.sqrt(2) / 2
UNKNOWN, FREE, OCCUPIED = 0, 1, 2


@dataclass(frozen=True)
class Sensor:
    range_m: float = 4.0
    fov_rad: float = math.radians(90)
    ray_step_rad: float = math.radians(0.5)

    def rays(self, position, yaw, surfaces):
        """[distance to the first surface, or inf] for rays across the field of
        view, from its right edge to its left."""
        count = int(round(self.fov_rad / self.ray_step_rad))
        px, py = position
        near = [(c, d) for c, d in surfaces
                if geometry.segment_distance(position, c, d) <= self.range_m]
        depths = []
        for k in range(count + 1):
            angle = yaw - self.fov_rad / 2 + k * self.fov_rad / count
            dx, dy = math.cos(angle), math.sin(angle)
            depth = math.inf
            for (ax, ay), (bx, by) in near:
                ex, ey = bx - ax, by - ay
                denominator = dx * ey - dy * ex
                if abs(denominator) < 1e-12:
                    continue
                t = ((ax - px) * ey - (ay - py) * ex) / denominator
                u = ((ax - px) * dy - (ay - py) * dx) / denominator
                if 0 <= t < depth and -1e-9 <= u <= 1 + 1e-9:
                    depth = t
            depths.append(depth if depth <= self.range_m else math.inf)
        return depths


class Grid:
    def __init__(self, polygon, age_limit_s):
        margin = 2 * CELL_M
        self.x0 = min(p[0] for p in polygon) - margin
        self.y0 = min(p[1] for p in polygon) - margin
        self.nx = int(math.ceil((max(p[0] for p in polygon) + margin - self.x0) / CELL_M))
        self.ny = int(math.ceil((max(p[1] for p in polygon) + margin - self.y0) / CELL_M))
        self.age_limit_s = age_limit_s
        self._state = bytearray(self.nx * self.ny)
        self._seen = [0.0] * (self.nx * self.ny)

    def cell(self, p):
        """(i, j) of the cell holding p; it may be outside the grid."""
        return (int(math.floor((p[0] - self.x0) / CELL_M)),
                int(math.floor((p[1] - self.y0) / CELL_M)))

    def centre(self, i, j):
        return (self.x0 + (i + 0.5) * CELL_M, self.y0 + (j + 0.5) * CELL_M)

    def state(self, i, j, now):
        if not (0 <= i < self.nx and 0 <= j < self.ny):
            return UNKNOWN
        index = j * self.nx + i
        if now - self._seen[index] > self.age_limit_s:
            return UNKNOWN
        return self._state[index]

    def _set(self, i, j, state, now):
        if 0 <= i < self.nx and 0 <= j < self.ny:
            self._state[j * self.nx + i] = state
            self._seen[j * self.nx + i] = now

    def _window(self, position, radius):
        i0, j0 = self.cell((position[0] - radius, position[1] - radius))
        i1, j1 = self.cell((position[0] + radius, position[1] + radius))
        for j in range(max(j0, 0), min(j1 + 1, self.ny)):
            for i in range(max(i0, 0), min(i1 + 1, self.nx)):
                yield i, j

    def stand_on(self, position, radius, now):
        """The floor under the robot is free: it is standing on it."""
        for i, j in self._window(position, radius):
            if math.dist(self.centre(i, j), position) <= radius:
                self._set(i, j, FREE, now)

    def observe(self, sensor, position, yaw, surfaces, now, unseen=()):
        """One depth frame. Cells inside `unseen` polygons give no usable return
        and are left as they were."""
        def usable(p):
            return not any(geometry.inside(p, polygon) for polygon in unseen)

        depths = sensor.rays(position, yaw, surfaces)
        step = sensor.fov_rad / (len(depths) - 1)
        right = yaw - sensor.fov_rad / 2
        hits = set()
        for k, depth in enumerate(depths):
            if depth != math.inf:
                angle = right + k * step
                beyond = depth + 1e-6  # the cell on the far side of the surface
                hit = (position[0] + beyond * math.cos(angle),
                       position[1] + beyond * math.sin(angle))
                if usable(hit):
                    hits.add(self.cell(hit))
        # The box round the sector, so cells behind the sensor are not visited.
        angles = [right, right + sensor.fov_rad] + [
            a for a in (k * math.pi / 2 for k in range(4))
            if (a - right) % (2 * math.pi) <= sensor.fov_rad]
        corners = [position] + [(position[0] + sensor.range_m * math.cos(a),
                                 position[1] + sensor.range_m * math.sin(a)) for a in angles]
        i0, j0 = self.cell((min(p[0] for p in corners), min(p[1] for p in corners)))
        i1, j1 = self.cell((max(p[0] for p in corners), max(p[1] for p in corners)))
        half_fov, last = sensor.fov_rad / 2, len(depths) - 1
        for j in range(max(j0, 0), min(j1 + 1, self.ny)):
            y = self.y0 + (j + 0.5) * CELL_M
            dy = y - position[1]
            for i in range(max(i0, 0), min(i1 + 1, self.nx)):
                x = self.x0 + (i + 0.5) * CELL_M
                dx = x - position[0]
                distance = math.hypot(dx, dy)
                if distance > sensor.range_m:
                    continue
                at = (math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi) + half_fov) / step
                if not 0 <= at <= last or (i, j) in hits:
                    continue
                depth = min(depths[int(at)], depths[int(math.ceil(at))])
                if distance >= depth:
                    continue
                # An occupied cell is cleared only by seeing well past its centre.
                if (distance >= depth - HALF_DIAGONAL_M
                        and self.state(i, j, now) == OCCUPIED):
                    continue
                if usable((x, y)):
                    self._set(i, j, FREE, now)
        for i, j in hits:
            self._set(i, j, OCCUPIED, now)

    def inflated(self, radius, now, blocks):
        """A function of a point: True when no cell whose state satisfies
        `blocks` can be within `radius` of it. It is conservative by up to one
        cell diagonal, and a snapshot of the grid at `now`."""
        reach = radius + 2 * HALF_DIAGONAL_M
        span = int(math.ceil(reach / CELL_M))
        disc = [(di, dj) for di in range(-span, span + 1) for dj in range(-span, span + 1)
                if math.hypot(di, dj) * CELL_M < reach]
        pad = span + 1
        width = self.nx + 2 * pad
        solid = bytearray(width * (self.ny + 2 * pad))
        for j in range(-pad, self.ny + pad):
            for i in range(-pad, self.nx + pad):
                if blocks(self.state(i, j, now)):
                    solid[(j + pad) * width + i + pad] = 1
        # Only blocking cells beside a passable one need their disc stamped.
        sides = (-1, 1, -width, width)
        edge = {index + side
                for j in range(self.ny)
                for index in range((j + pad) * width + pad, (j + pad) * width + pad + self.nx)
                if not solid[index]
                for side in sides if solid[index + side]}
        # Such a cell is at most one past the grid and `pad` is one more than
        # the disc's span, so no offset leaves the array or wraps a row.
        offsets = [dj * width + di for di, dj in disc]
        taken = bytearray(solid)
        for index in edge:
            for offset in offsets:
                taken[index + offset] = 1

        def clear(p):
            i, j = self.cell(p)
            return (0 <= i < self.nx and 0 <= j < self.ny
                    and not taken[(j + pad) * width + i + pad])

        return clear
