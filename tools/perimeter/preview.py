"""Top-down SVG previews: a survey with the outline under review over it, and a
planned route on its map. +X is to the right and +Y up the page, so a mirrored
room looks mirrored."""

import math

PIXELS_PER_M = 120
MARGIN_M = 0.3


class _Canvas:
    def __init__(self, points):
        self.left = min(p[0] for p in points) - MARGIN_M
        self.top = max(p[1] for p in points) + MARGIN_M
        width = max(p[0] for p in points) + MARGIN_M - self.left
        height = self.top - (min(p[1] for p in points) - MARGIN_M)
        self.lines = ['<svg xmlns="http://www.w3.org/2000/svg" width="%.0f" height="%.0f">'
                      % (width * PIXELS_PER_M, height * PIXELS_PER_M)]

    def at(self, p):
        return "%.1f,%.1f" % ((p[0] - self.left) * PIXELS_PER_M,
                              (self.top - p[1]) * PIXELS_PER_M)

    def polygon(self, corners, style):
        self.lines.append('<polygon points="%s" %s/>' % (" ".join(map(self.at, corners)), style))

    def line(self, points, style):
        self.lines.append('<polyline points="%s" fill="none" %s/>'
                          % (" ".join(map(self.at, points)), style))

    def dot(self, p, style):
        self.lines.append('<circle cx="%s" cy="%s" r="6" %s/>'
                          % (tuple(self.at(p).split(",")) + (style,)))

    def arrow(self, a, b, colour):
        """A head halfway along a-b, pointing to b."""
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        self.polygon([(mid[0] + r * math.cos(yaw + turn), mid[1] + r * math.sin(yaw + turn))
                      for r, turn in ((0.08, 0), (0.06, 2.5), (0.06, -2.5))],
                     'fill="%s"' % colour)

    def obstructions(self, obstacles, exclusions, doorways):
        for p in obstacles:
            self.polygon(p, 'fill="#b9c7c0" stroke="#5c7368"')
        for p in exclusions:
            self.polygon(p, 'fill="#e8b4b4" fill-opacity="0.7" stroke="#a33"')
        for door in doorways:
            self.line(door, 'stroke="#95511c" stroke-width="4" stroke-dasharray="8 5"')

    def text(self, row, words):
        self.lines.append('<text x="8" y="%d" font-family="sans-serif" font-size="12">'
                          '%s</text>' % (16 * row, words))

    def svg(self):
        return "\n".join(self.lines + ["</svg>"]) + "\n"


def svg(room, shell, obstacles=(), exclusions=(), doorways=(), start=None, yaw=None,
        selection=None, openings=()):
    """The SVG text. `room` is a `survey.Survey`; `start` and `yaw` draw the
    start pose. `selection` (dotted) is the room taken from the whole scan and
    `openings` (green) are where it cuts through floor."""
    canvas = _Canvas([p for triangle in room.floor for p in triangle] + list(shell)
                     + list(selection or ()))
    for triangle in room.floor:
        canvas.polygon(triangle, 'fill="#e9eeeb"')
    for _, a, b in room.walls:
        canvas.line((a, b), 'stroke="#8aa0a8" stroke-width="1"')
    canvas.polygon(shell, 'fill="none" stroke="#135f8c" stroke-width="2"')
    canvas.obstructions(obstacles, exclusions, doorways)
    if selection:
        canvas.polygon(selection, 'fill="none" stroke="#7b4ea3" stroke-width="2" '
                                  'stroke-dasharray="2 5"')
    for opening in openings:
        canvas.line(opening, 'stroke="#1f7a4d" stroke-width="5"')
    if start is not None:
        tip = (start[0] + 0.25 * math.cos(yaw), start[1] + 0.25 * math.sin(yaw))
        canvas.dot(start, 'fill="#1f3439"')
        canvas.line((start, tip), 'stroke="#1f3439" stroke-width="3"')
    levels = ", ".join("%.2f m (%.1f m2)" % (level.elevation, level.area)
                       for level in room.levels)
    canvas.text(1, "floor %.2f m; horizontal levels: %s" % (room.floor_elevation, levels))
    if selection:
        canvas.text(2, "room selection (dotted); %d openings through floor (green)"
                    % len(openings))
    return canvas.svg()


def replay_svg(room_map, route, result, obstacles=(), unseen=()):
    """The map and loop (dotted), what the map does not have (orange), areas
    with no depth return (grey), the path driven, and where it ended."""
    canvas = _Canvas(room_map.shell)
    canvas.polygon(room_map.floor, 'fill="#e9eeeb"')
    for area in unseen:
        canvas.polygon(area, 'fill="#999" fill-opacity="0.35"')
    canvas.polygon(room_map.shell, 'fill="none" stroke="#263c42" stroke-width="4"')
    canvas.obstructions(room_map.obstacles, room_map.exclusions, room_map.doorways)
    for p in obstacles:
        canvas.polygon(p, 'fill="#e9a35b" stroke="#95511c"')
    canvas.polygon(route.points, 'fill="none" stroke="#135f8c" stroke-dasharray="3 6"')
    for a, b in route.segments:
        if math.dist(a, b) >= 0.4:
            canvas.arrow(a, b, "#135f8c")
    canvas.line([(x, y) for _, x, y, _, _, _ in result.trace],
                'stroke="#1f7a4d" stroke-width="3"')
    canvas.dot(route.points[0], 'fill="#fff" stroke="#135f8c" stroke-width="3"')
    end = result.trace[-1]
    canvas.dot((end[1], end[2]), 'fill="%s"' % ("#1f7a4d" if result.cause is None
                                                else "#c0392b"))
    canvas.text(1, "%s %s: %s" % (result.direction, result.outcome,
                                  result.cause or "one lap"))
    canvas.text(2, "progress %.2f of %.2f m, %.2f m bypassed; wall %.2f of %.2f m"
                % (result.arc_m, result.length_m, result.bypassed_m,
                   result.wall_covered_m, result.wall_m))
    return canvas.svg()


def route_svg(room_map, route):
    """The map with the loop (arrows show `route.direction`), the footprint at
    the start, the line a bypass leaves (dashed) and unreached wall (red)."""
    canvas = _Canvas(room_map.shell)
    canvas.polygon(room_map.floor, 'fill="#e9eeeb"')
    canvas.polygon(room_map.shell, 'fill="none" stroke="#263c42" stroke-width="4"')
    canvas.obstructions(room_map.obstacles, room_map.exclusions, room_map.doorways)
    for gap in route.uncovered:
        canvas.line(gap.wall, 'stroke="#c0392b" stroke-width="6"')
    for bypass in route.bypasses:
        canvas.line(bypass.skipped, 'stroke="#135f8c" stroke-width="3" stroke-dasharray="5 6"')
    canvas.polygon(route.points, 'fill="none" stroke="#135f8c" stroke-width="3"')
    for a, b in route.segments:
        if math.dist(a, b) >= 0.4:
            canvas.arrow(a, b, "#135f8c")
    canvas.lines.append('<circle cx="%s" cy="%s" r="%.1f" fill="none" stroke="#95511c"/>'
                        % (tuple(canvas.at(route.points[0]).split(","))
                           + (route.clearance.footprint_radius_m * PIXELS_PER_M,)))
    canvas.dot(route.points[0], 'fill="#fff" stroke="#135f8c" stroke-width="3"')
    canvas.text(1, "%s, %.2f m; the other direction is the same loop reversed"
                % (route.direction, route.length_m))
    canvas.text(2, "axle to wall: requested %.2f m, effective %.2f m"
                % (route.clearance.offset_m, route.min_wall_m))
    if route.needs_review:
        canvas.text(3, "REVIEW: %.2f m skipped by bypasses, %.2f m of wall not covered"
                    % (sum(b.skipped_m for b in route.bypasses),
                       sum(u.length_m for u in route.uncovered)))
    return canvas.svg()
