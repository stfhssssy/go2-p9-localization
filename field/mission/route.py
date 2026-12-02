"""Phase 2 marker-frame destinations and planar registration to P9."""
import csv
import math
from pathlib import Path

MARKER_START = (.250, .375, 0.)  # body x/y in metres, yaw in degrees


def finite(values):
    numbers = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in numbers):
        raise ValueError("coordinates must be finite")
    return numbers


def read_points(filename):
    points = []
    with Path(filename).open(encoding="utf-8-sig", newline="") as stream:
        for line, row in enumerate(csv.reader(stream, strict=True), 1):
            if not row or (len(row) == 1 and not row[0].strip()):
                continue
            try:
                if len(row) != 2:
                    raise ValueError("expected exactly x,y (metres, no header)")
                points.append(finite(row))
            except ValueError as error:
                raise ValueError(f"CSV line {line}: {error}") from error
    return points


def map_point(point, marker_start, p9_start):
    mx, my, heading_deg = marker_start
    px, py, yaw_rad = p9_start
    angle = yaw_rad - math.radians(heading_deg)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = point[0] - mx, point[1] - my
    return px + c*dx - s*dy, py + s*dx + c*dy


if __name__ == '__main__':
    import argparse
    import json
    p = argparse.ArgumentParser()
    p.add_argument('csv')
    p.add_argument('--start-pose', nargs=3, default=MARKER_START)
    args = p.parse_args()
    try:
        points = read_points(args.csv)
        print(json.dumps(dict(marker_start=finite(args.start_pose), points=points), allow_nan=False))
    except (OSError, ValueError, csv.Error) as err:
        p.exit(2, f'{err}\n')
