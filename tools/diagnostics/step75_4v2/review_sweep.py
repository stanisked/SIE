"""Render raw LD19 scan endpoints on the laptop, without ROS or plotting dependencies."""
import argparse
import json
import math
from pathlib import Path


def scans(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def endpoints(scan):
    angle_min, increment, lower, upper = (float(scan[key]) for key in
                                          ("angle_min", "angle_increment", "range_min", "range_max"))
    if not all(map(math.isfinite, (angle_min, increment, lower, upper))):
        return
    for index, raw in enumerate(scan["ranges"]):
        radius = float(raw)
        if math.isfinite(radius) and lower <= radius <= upper:
            angle = angle_min + index * increment
            yield radius, radius * math.cos(angle), radius * math.sin(angle)


def render(source, destination):
    scan_count, beam_count, finite_count, outer = 0, 0, 0, 2.0
    for scan in scans(source):
        scan_count += 1
        beam_count += len(scan["ranges"])
        for radius, _, _ in endpoints(scan):
            finite_count += 1
            outer = max(outer, radius)

    colors = ("#3d52bd", "#2676cb", "#168580", "#3b873c", "#947700", "#ba541a", "#bd2756")
    with destination.open("x", encoding="utf-8") as out:
        out.write('<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="570" viewBox="0 0 1000 570">\n')
        out.write('<rect width="100%" height="100%" fill="#fff"/><g font-family="sans-serif" fill="#18212d">\n')
        out.write('<text x="30" y="32" font-size="22">LD19 raw return sweep</text>\n')
        out.write(f'<text x="30" y="54" font-size="13">{scan_count} scans · {finite_count} plotted endpoints · '
                  f'{beam_count - finite_count} invalid or missing beams remain unknown</text>\n')
        for cx, radius, label in ((255, outer, "Overview"), (745, 2.0, "Close view")):
            scale = 215 / radius
            out.write(f'<text x="{cx-215}" y="80" font-size="14">{label} · radius {radius:.2f} m</text>\n')
            out.write(f'<circle cx="{cx}" cy="308" r="215" fill="#f7f8fa" stroke="#c9ced6"/>\n')
            out.write(f'<path d="M{cx-215} 308h430 M{cx} 93v430" stroke="#c9ced6"/>\n')
            out.write(f'<text x="{cx+138}" y="301" font-size="12">+X forward</text>'
                      f'<text x="{cx+6}" y="106" font-size="12">+Y left</text>\n')
            for index, scan in enumerate(scans(source)):
                commands = [f"M{cx+x*scale:.2f},{308-y*scale:.2f}h.25"
                            for distance, x, y in endpoints(scan) if distance <= radius]
                if commands:
                    color = colors[min(len(colors)-1, index * len(colors) // scan_count)]
                    out.write(f'<path d="{"".join(commands)}" fill="none" stroke="{color}" '
                              'stroke-width="1.4" stroke-linecap="round" opacity=".48"/>\n')
        for index, color in enumerate(colors):
            out.write(f'<rect x="{30 + index*18}" y="540" width="17" height="10" fill="{color}"/>\n')
        out.write('<text x="165" y="549" font-size="13">Scan order, earlier to later · sensor origin at each crosshair</text>\n')
        out.write('</g></svg>\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    render(args.source, args.destination)


if __name__ == "__main__":
    main()
