"""A top-down SVG of a survey with the outline under review over it. +X is to
the right and +Y up the page, so a mirrored room looks mirrored."""

import math

PIXELS_PER_M = 120
MARGIN_M = 0.3


def svg(room, shell, obstacles=(), exclusions=(), doorways=(), start=None, yaw=None):
    """The SVG text. `room` is a `survey.Survey`; `start` and `yaw` draw the
    start pose."""
    points = [p for triangle in room.floor for p in triangle] + list(shell)
    left = min(p[0] for p in points) - MARGIN_M
    right = max(p[0] for p in points) + MARGIN_M
    bottom = min(p[1] for p in points) - MARGIN_M
    top = max(p[1] for p in points) + MARGIN_M

    def at(p):
        return "%.1f,%.1f" % ((p[0] - left) * PIXELS_PER_M, (top - p[1]) * PIXELS_PER_M)

    def polygon(corners, style):
        return '<polygon points="%s" %s/>' % (" ".join(map(at, corners)), style)

    def line(a, b, style):
        return '<polyline points="%s %s" fill="none" %s/>' % (at(a), at(b), style)

    lines = ['<svg xmlns="http://www.w3.org/2000/svg" width="%.0f" height="%.0f">'
             % ((right - left) * PIXELS_PER_M, (top - bottom) * PIXELS_PER_M)]
    lines += [polygon(t, 'fill="#e9eeeb"') for t in room.floor]
    lines += [line(a, b, 'stroke="#8aa0a8" stroke-width="1"') for _, a, b in room.walls]
    lines.append(polygon(shell, 'fill="none" stroke="#135f8c" stroke-width="2"'))
    lines += [polygon(p, 'fill="#b9c7c0" stroke="#5c7368"') for p in obstacles]
    lines += [polygon(p, 'fill="#e8b4b4" fill-opacity="0.7" stroke="#a33"') for p in exclusions]
    lines += [line(a, b, 'stroke="#95511c" stroke-width="4" stroke-dasharray="8 5"')
              for a, b in doorways]
    if start is not None:
        tip = (start[0] + 0.25 * math.cos(yaw), start[1] + 0.25 * math.sin(yaw))
        lines.append('<circle cx="%s" cy="%s" r="6" fill="#1f3439"/>' % tuple(at(start).split(",")))
        lines.append(line(start, tip, 'stroke="#1f3439" stroke-width="3"'))
    levels = ", ".join("%.2f m (%.1f m2)" % (level.elevation, level.area)
                       for level in room.levels)
    lines.append('<text x="8" y="16" font-family="sans-serif" font-size="12">'
                 'floor %.2f m; horizontal levels: %s</text>' % (room.floor_elevation, levels))
    return "\n".join(lines + ["</svg>"]) + "\n"
