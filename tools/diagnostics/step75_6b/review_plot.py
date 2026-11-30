"""Standalone SVG of a recorded grid, the Nav2 raw costmap and the accepted path."""
from itertools import groupby
from math import degrees
from xml.sax.saxutils import escape


def render(path, grid, costs, planned, result, *, live=False, robot=None, goal=None, title=None):
    scale = min(450 / grid.width, 540 / grid.height)
    panel_w, panel_h = grid.width * scale, grid.height * scale
    width, height = max(560, (2 if costs is not None else 1) * panel_w + 68), panel_h + 110
    title = title or ("SIE 75.6c · Live global planning" if live else "SIE 75.6b · Offline recorded-map planning")
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        f'<rect width="{width}" height="{height}" fill="#fff"/>',
        '<text x="20" y="25" font-family="sans-serif" font-size="16">'
        + escape(title) + '</text>',
    ]

    def color(value, raw):
        if value == (-1 if not raw else 255):
            return "#bec8d0"
        if value == 0:
            return "#f6f6ed"
        if value == (254 if raw else 100):
            return "#20252b"
        return "#b65d43"

    def panel(values, xoff, label, raw):
        svg.append(f'<text x="{xoff}" y="48" font-family="sans-serif" font-size="13">{label}</text>')
        if values is None or len(values) != grid.width * grid.height:
            svg.append(f'<text x="{xoff}" y="74" font-family="sans-serif" font-size="12">Unavailable</text>')
            return
        svg.append(f'<g transform="translate({xoff} 58) scale({scale})" shape-rendering="crispEdges">')
        for row in range(grid.height):
            col = 0
            values_in_row = values[row * grid.width:(row + 1) * grid.width]
            for value, cells in groupby(values_in_row):
                count = sum(1 for _ in cells)
                svg.append(f'<rect x="{col}" y="{grid.height-row-1}" width="{count}" height="1" '
                           f'fill="{color(value, raw)}"/>')
                col += count
        if planned:
            points = [((x - grid.origin[0]) / grid.resolution,
                       grid.height - (y - grid.origin[1]) / grid.resolution) for x, y, _ in planned]
            coords = " ".join(f"{x:.4f},{y:.4f}" for x, y in points)
            svg.append(f'<polyline points="{coords}" fill="none" stroke="#006a72" '
                       'stroke-width="2.5" vector-effect="non-scaling-stroke" shape-rendering="auto"/>')
            for x, y in (points[0], points[-1]):
                svg.append(f'<circle cx="{x}" cy="{y}" r="{3/scale}" fill="#006a72"/>')
        if robot is not None:
            x, y, yaw = robot
            rx = (x - grid.origin[0]) / grid.resolution
            ry = grid.height - (y - grid.origin[1]) / grid.resolution
            svg.append(f'<polygon points="7,0 -4,4 -4,-4" fill="#823681" stroke="white" '
                       f'transform="translate({rx} {ry}) rotate({-degrees(yaw)}) scale({1/scale})"/>')
        if goal is not None:
            gx = (goal[0] - grid.origin[0]) / grid.resolution
            gy = grid.height - (goal[1] - grid.origin[1]) / grid.resolution
            svg.append('<polygon points="0,-6 6,0 0,6 -6,0" fill="#ac5100" stroke="white" '
                       f'transform="translate({gx} {gy}) scale({1/scale})"/>')
        svg.append('</g>')

    panel(grid.data, 20, "Live occupancy grid" if live else "Recorded occupancy grid", False)
    if costs is not None:
        panel(costs, panel_w + 48, "Nav2 raw global costmap", True)
    svg.append(f'<text x="20" y="{panel_h+83}" font-family="sans-serif" font-size="12">'
               'Pale: free · grey: unknown · dark: occupied · teal: validated path'
               + (' · purple: robot' if robot is not None else '')
               + (' · orange: goal' if goal is not None else '') + '</text>')
    svg.append(f'<text x="20" y="{panel_h+101}" font-family="sans-serif" font-size="12">'
               f'{escape(result)} · {grid.resolution:.4g} m/cell · + grid Y up</text></svg>')
    path.write_text("\n".join(svg) + "\n")
