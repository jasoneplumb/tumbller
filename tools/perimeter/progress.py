"""Ordered progress along a route, by arc length from its start.

Only the loop from the progress already made to a short way ahead is searched,
so the start, a parallel wall or a later segment cannot take the lap forward.
Progress never goes back. The one larger step is `rejoin`, at the end of a
verified detour, which records the arc it passed over.
"""

import math

from . import geometry

AHEAD_M = 0.3  # the most one update can advance
CROSS_TRACK_M = 0.15  # farther from the loop than this advances nothing
FINISH_POSITION_M = 0.15
FINISH_HEADING_DEG = 15.0


class Progress:
    def __init__(self, route, ahead_m=AHEAD_M, cross_track_m=CROSS_TRACK_M,
                 finish_position_m=FINISH_POSITION_M,
                 finish_heading_rad=math.radians(FINISH_HEADING_DEG)):
        self.route = route
        self.length_m = route.length_m
        self.ahead_m = ahead_m
        self.cross_track_m = cross_track_m
        self.finish_position_m = finish_position_m
        self.finish_heading_rad = finish_heading_rad
        self.arc_m = 0.0
        self.on_route = True
        self.complete = False
        self.bypassed = []  # [(from arc, to arc)] passed over by detours

    def pose_at(self, arc):
        """((x, y), yaw) of the loop at this arc length; at a corner, with the
        heading that leaves it. The end of the loop is the start pose."""
        if arc >= self.length_m - 1e-9:
            return self.route.points[0], self.route.headings[0]
        along = 0.0
        for (a, b), yaw in zip(self.route.segments, self.route.headings):
            length = math.dist(a, b)
            if arc < along + length - 1e-9:
                t = max(arc - along, 0.0) / length
                return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), yaw
            along += length
        return self.route.points[0], self.route.headings[0]

    def rejoin(self, arc, position, yaw):
        """Take the lap forward to `arc` after a detour. Raises ValueError, and
        changes nothing, unless `arc` is ahead on this lap and the axle is at
        that point of the loop heading along it."""
        if not self.arc_m < arc <= self.length_m + 1e-9:
            raise ValueError("a rejoin must be ahead on the current lap")
        point, heading = self.pose_at(arc)
        if (math.dist(position, point) > self.cross_track_m
                or abs(math.remainder(yaw - heading, 2 * math.pi)) > self.finish_heading_rad):
            raise ValueError("the pose does not match the loop at the rejoin point")
        self.bypassed.append((self.arc_m, min(arc, self.length_m)))
        self.arc_m = min(arc, self.length_m)
        self.on_route = True

    def update(self, position, yaw=None):
        """The arc length reached with the axle at `position`. `complete` is set
        once the whole loop is behind and the pose is back at the start, which
        needs `yaw`."""
        best, best_gap, along = None, self.cross_track_m, 0.0
        for a, b in self.route.segments:
            length = math.dist(a, b)
            low = max(self.arc_m - along, 0.0)
            high = min(self.arc_m + self.ahead_m - along, length)
            if low <= high:
                q = geometry.closest_on_segment(position, a, b)
                t = min(max(math.dist(a, q), low), high)
                point = (a[0] + (b[0] - a[0]) * t / length, a[1] + (b[1] - a[1]) * t / length)
                gap = math.dist(position, point)
                if gap <= best_gap:
                    best, best_gap = along + t, gap
            along += length
        self.on_route = best is not None
        if self.on_route:
            self.arc_m = max(self.arc_m, best)
        if (self.on_route and yaw is not None
                and self.length_m - self.arc_m <= self.finish_position_m
                and math.dist(position, self.route.points[0]) <= self.finish_position_m
                and abs(math.remainder(yaw - self.route.headings[0], 2 * math.pi))
                <= self.finish_heading_rad):
            self.complete = True
        return self.arc_m
