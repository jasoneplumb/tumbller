"""Ordered progress along a route, by arc length from its start.

Only the loop from the progress already made to a short way ahead is searched,
so the start, a parallel wall or a later segment cannot take the lap forward.
Progress never goes back.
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
