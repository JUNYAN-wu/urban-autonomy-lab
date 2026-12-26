"""Render a recorded mission and its reference route as an SVG."""
import argparse
import csv
from pathlib import Path


def read_xy(path):
    with path.open(newline="", encoding="utf8") as file:
        return [(float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(file)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("route", type=Path)
    parser.add_argument("--output", type=Path, default=Path("mission.svg"))
    args = parser.parse_args()
    actual, route = read_xy(args.trajectory), read_xy(args.route)
    points = actual + route
    xmin, xmax = min(x for x,y in points)-5, max(x for x,y in points)+5
    ymin, ymax = min(y for x,y in points)-5, max(y for x,y in points)+5
    scale = min(700/(xmax-xmin), 440/(ymax-ymin))
    X = lambda x: 50+(x-xmin)*scale
    Y = lambda y: 500-(y-ymin)*scale
    poly = lambda pts: " ".join(f"{X(x):.1f},{Y(y):.1f}" for x,y in pts)
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="800" height="560" viewBox="0 0 800 560">',
             '<rect width="800" height="560" fill="#f1f5f9"/>',
             '<g font-family="Arial,sans-serif" fill="#334155">',
             '<text x="30" y="32" font-size="22">Urban mission trajectory</text>']
    for c in (-30,0,30):
        if xmin-4 <= c <= xmax+4:
            parts.append(f'<path d="M{X(c):.1f} 55 V500" stroke="#cbd5e1" stroke-width="{7*scale:.1f}"/>')
        if ymin-4 <= c <= ymax+4:
            parts.append(f'<path d="M50 {Y(c):.1f} H750" stroke="#cbd5e1" stroke-width="{7*scale:.1f}"/>')
    parts += [f'<polyline points="{poly(route)}" fill="none" stroke="#f59e0b" stroke-width="5"/>',
              f'<polyline points="{poly(actual)}" fill="none" stroke="#2563eb" stroke-width="2"/>']
    for (x,y),color in ((actual[0],"#16a34a"),(actual[-1],"#dc2626")):
        parts.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="5" fill="{color}"/>')
    parts += ['<text x="30" y="540">Orange: planned   Blue: odometry   Green: start   Red: end</text>',
              '</g></svg>']
    args.output.write_text("".join(parts), encoding="utf8")


if __name__ == "__main__":
    main()
