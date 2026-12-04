#!/usr/bin/env python3
"""
Makes src/main/deploy/pathplanner/navgrid.json for the 2025 Reefscape (AndyMark) field.

The file uses PathPlanner's navgrid format, so after this first run you can open the project in
the PathPlanner app and paint/erase obstacles by hand (Navigation Mesh editor). Only the file
format is shared: the robot code reads it with its own planner (frc.robot.pathfinding), not the
PathPlanner library.

    {"field_size": {"x": L, "y": W}, "nodeSizeMeters": s, "grid": [[bool, ...], ...]}
    grid[row][col]: row = y index, col = x index, true = robot center may NOT go there.

Like PathPlanner's own navgrids, obstacles are already grown by the robot's clearance, so the
planner only has to keep the robot's CENTER in free cells.

Geometry comes from WPILib's 2025-reefscape-andymark AprilTag layout:
  - reef: tags 17-22 (blue) / 6-11 (red) sit on the six faces, 0.8315 m from the reef center
  - barge: tags 14/15 (blue face, x 8.272) and 4/5 (red face, x 9.276), at y 1.91 and 6.133.
    Its exact ends are approximate (tag positions +- BARGE_END_EXTRA): check it in the
    PathPlanner app and adjust if needed.
  - coral stations: angled walls through tags 12/13 (blue) and 1/2 (red)

Run from the project root:  python3 tools/make_navgrid_2025.py
"""
import json
import math
import os

FIELD_X = 17.548
FIELD_Y = 8.042
NODE = 0.15  # meters per cell (PathPlanner's default is 0.3; finer gives tighter paths)

# Robot: modules at +-11.125 in (TunerConstants) -> ~27.5 in frame; + bumpers ~ 0.44 m half-width.
ROBOT_HALF_WIDTH = 0.44
MARGIN = 0.10
CLEARANCE = ROBOT_HALF_WIDTH + MARGIN

REEF_APOTHEM = 0.8315  # center to face (tag 18 at x 3.658, center x 4.4895)
REEF_CENTERS = [(4.4895, 4.021), (FIELD_X - 4.4895, 4.021)]

BARGE_X = (8.272, 9.276)
BARGE_Y = (1.91, 6.133)
BARGE_END_EXTRA = 0.30

# Coral station walls: (tag position, direction the tag faces). Field side is in front of the tag.
STATIONS = [
    ((0.861, 0.628), 54.0), ((0.861, 7.414), 306.0),      # blue (tags 12, 13)
    ((16.687, 0.628), 126.0), ((16.687, 7.414), 234.0),   # red (tags 1, 2)
]


def hexagon(cx, cy, apothem):
    """Reef hexagon: faces point at 0, 60, ... deg, so corners are at 30, 90, ... deg."""
    r = apothem / math.cos(math.radians(30))
    return [(cx + r * math.cos(math.radians(30 + 60 * i)), cy + r * math.sin(math.radians(30 + 60 * i)))
            for i in range(6)]


def point_in_polygon(px, py, poly):
    inside = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > py) != (y2 > py) and px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def dist_to_segment(px, py, a, b):
    (ax, ay), (bx, by) = a, b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dist_to_polygon(px, py, poly):
    if point_in_polygon(px, py, poly):
        return 0.0
    return min(dist_to_segment(px, py, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def blocked(x, y):
    # Field walls.
    if x < CLEARANCE or y < CLEARANCE or x > FIELD_X - CLEARANCE or y > FIELD_Y - CLEARANCE:
        return True
    # Coral station walls: blocked if closer than CLEARANCE to the field side of the wall.
    for (tx, ty), deg in STATIONS:
        nx, ny = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        if (x - tx) * nx + (y - ty) * ny < CLEARANCE:
            return True
    # Reefs.
    for cx, cy in REEF_CENTERS:
        if dist_to_polygon(x, y, hexagon(cx, cy, REEF_APOTHEM)) < CLEARANCE:
            return True
    # Barge.
    barge = [(BARGE_X[0], BARGE_Y[0] - BARGE_END_EXTRA), (BARGE_X[1], BARGE_Y[0] - BARGE_END_EXTRA),
             (BARGE_X[1], BARGE_Y[1] + BARGE_END_EXTRA), (BARGE_X[0], BARGE_Y[1] + BARGE_END_EXTRA)]
    if dist_to_polygon(x, y, barge) < CLEARANCE:
        return True
    return False


def main():
    cols = math.ceil(FIELD_X / NODE)
    rows = math.ceil(FIELD_Y / NODE)
    grid = [[blocked((c + 0.5) * NODE, (r + 0.5) * NODE) for c in range(cols)] for r in range(rows)]
    out = {"field_size": {"x": FIELD_X, "y": FIELD_Y}, "nodeSizeMeters": NODE, "grid": grid}
    path = os.path.join("src", "main", "deploy", "pathplanner", "navgrid.json")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(out, f, separators=(",", ":"))
    print(f"wrote {path}: {cols} x {rows} cells of {NODE} m, "
          f"{sum(map(sum, grid))} blocked")


if __name__ == "__main__":
    main()
