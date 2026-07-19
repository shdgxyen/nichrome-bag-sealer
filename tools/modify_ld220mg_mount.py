#!/usr/bin/env python3
"""Generate LD-220MG compatible long clamp STL variants.

Inputs are the two original binary STL meshes in the project root:
Desk_Mount.stl and Mount_Bolt2.stl.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial import Delaunay


ROOT = Path(__file__).resolve().parents[1]
DESK_IN = ROOT / "Desk_Mount.stl"
BOLT_IN = ROOT / "Mount_Bolt2.stl"
DESK_OUT = ROOT / "Desk_Mount_LD220MG_200mm_Hplus30.stl"
BOLT_OUT = ROOT / "Mount_Bolt2_LD220MG_200mm.stl"

# Original clamp inner opening is the gap between the frequent inner wall
# planes at Y=8 mm and Y=65 mm.
ORIGINAL_INNER_OPENING_MM = 57.0
TARGET_INNER_OPENING_MM = 200.0
Y_STRETCH = TARGET_INNER_OPENING_MM / ORIGINAL_INNER_OPENING_MM
OPENING_HEIGHT_INSERT_MM = 30.0
INNER_Y_MIN_MM = 8.0
INNER_Y_MAX_MM = 65.0
Y_INSERT_MM = TARGET_INNER_OPENING_MM - ORIGINAL_INNER_OPENING_MM
REAR_WALL_THICKNESS_MM = 10.0
FINAL_OUTER_LENGTH_Y_MM = INNER_Y_MIN_MM + TARGET_INNER_OPENING_MM + REAR_WALL_THICKNESS_MM
SERVO_CENTER_Y_MM = FINAL_OUTER_LENGTH_Y_MM / 2.0


@dataclass(frozen=True)
class Slot:
    cx: float
    cy: float
    radius: float
    length: float
    axis: str

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        r = self.radius + margin
        half = max(0.0, (self.length - 2.0 * self.radius) / 2.0)
        if self.axis == "x":
            dx = max(abs(x - self.cx) - half, 0.0)
            dy = y - self.cy
        else:
            dx = x - self.cx
            dy = max(abs(y - self.cy) - half, 0.0)
        return dx * dx + dy * dy <= r * r

    def boundary(self, samples: int = 28) -> list[tuple[float, float]]:
        half = max(0.0, (self.length - 2.0 * self.radius) / 2.0)
        pts: list[tuple[float, float]] = []
        if self.axis == "x":
            centers = [(self.cx + half, self.cy), (self.cx - half, self.cy)]
            ranges = [(-math.pi / 2.0, math.pi / 2.0), (math.pi / 2.0, 3.0 * math.pi / 2.0)]
        else:
            centers = [(self.cx, self.cy + half), (self.cx, self.cy - half)]
            ranges = [(0.0, math.pi), (math.pi, 2.0 * math.pi)]
        for (ccx, ccy), (a0, a1) in zip(centers, ranges):
            for i in range(samples + 1):
                a = a0 + (a1 - a0) * i / samples
                pts.append((ccx + self.radius * math.cos(a), ccy + self.radius * math.sin(a)))
        return pts


@dataclass(frozen=True)
class Circle:
    cx: float
    cy: float
    radius: float

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        r = self.radius + margin
        return (x - self.cx) ** 2 + (y - self.cy) ** 2 <= r * r

    def boundary(self, samples: int = 56) -> list[tuple[float, float]]:
        return [
            (
                self.cx + self.radius * math.cos(2.0 * math.pi * i / samples),
                self.cy + self.radius * math.sin(2.0 * math.pi * i / samples),
            )
            for i in range(samples)
        ]


def read_binary_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    tri_count = struct.unpack("<I", data[80:84])[0]
    expected = 84 + tri_count * 50
    if expected != len(data):
        raise ValueError(f"{path.name} is not a binary STL with a standard 80-byte header")
    dtype = np.dtype([("normal", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    return np.frombuffer(data, dtype=dtype, offset=84, count=tri_count)["v"].astype(np.float64)


def write_binary_stl(path: Path, triangles: np.ndarray, header_text: str) -> None:
    triangles = triangles.astype(np.float32, copy=False)
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    nz = lengths > 1.0e-12
    normals[nz] /= lengths[nz, None]
    normals[~nz] = 0.0

    header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b" ")
    with path.open("wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(triangles)))
        for normal, tri in zip(normals.astype("<f4"), triangles.astype("<f4")):
            f.write(struct.pack("<3f", *normal))
            for vertex in tri:
                f.write(struct.pack("<3f", *vertex))
            f.write(struct.pack("<H", 0))


def add_box(tris: list[list[tuple[float, float, float]]], xmin: float, xmax: float, ymin: float, ymax: float, zmin: float, zmax: float) -> None:
    v = {
        "000": (xmin, ymin, zmin),
        "100": (xmax, ymin, zmin),
        "110": (xmax, ymax, zmin),
        "010": (xmin, ymax, zmin),
        "001": (xmin, ymin, zmax),
        "101": (xmax, ymin, zmax),
        "111": (xmax, ymax, zmax),
        "011": (xmin, ymax, zmax),
    }
    quads = [
        ("000", "100", "110", "010"),
        ("001", "011", "111", "101"),
        ("000", "001", "101", "100"),
        ("100", "101", "111", "110"),
        ("110", "111", "011", "010"),
        ("010", "011", "001", "000"),
    ]
    for a, b, c, d in quads:
        tris.append([v[a], v[b], v[c]])
        tris.append([v[a], v[c], v[d]])


def point_in_hole(x: float, y: float, holes: list[Circle | Slot], margin: float = 0.0) -> bool:
    return any(h.contains(x, y, margin) for h in holes)


def make_plate_with_holes(
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    zmin: float,
    zmax: float,
    holes: list[Circle | Slot],
) -> np.ndarray:
    points: list[tuple[float, float]] = [
        (xmin, ymin),
        (xmax, ymin),
        (xmax, ymax),
        (xmin, ymax),
    ]

    # Dense boundary points keep the Delaunay surface from spanning across holes.
    for i in range(1, 50):
        t = i / 50.0
        points.extend(
            [
                (xmin + (xmax - xmin) * t, ymin),
                (xmin + (xmax - xmin) * t, ymax),
                (xmin, ymin + (ymax - ymin) * t),
                (xmax, ymin + (ymax - ymin) * t),
            ]
        )
    for hole in holes:
        points.extend(hole.boundary())

    grid_step = 4.0
    xs = np.arange(xmin + grid_step, xmax, grid_step)
    ys = np.arange(ymin + grid_step, ymax, grid_step)
    for x in xs:
        for y in ys:
            if not point_in_hole(float(x), float(y), holes, margin=0.8):
                points.append((float(x), float(y)))

    pts2 = np.array(points, dtype=np.float64)
    tri2 = Delaunay(pts2).simplices
    tris: list[list[tuple[float, float, float]]] = []

    def valid_triangle(p: np.ndarray) -> bool:
        test_points = [
            p.mean(axis=0),
            (p[0] + p[1]) * 0.5,
            (p[1] + p[2]) * 0.5,
            (p[2] + p[0]) * 0.5,
        ]
        return not any(point_in_hole(float(q[0]), float(q[1]), holes, margin=-0.05) for q in test_points)

    for ids in tri2:
        p = pts2[ids]
        if not (xmin - 1e-6 <= p[:, 0].min() and p[:, 0].max() <= xmax + 1e-6):
            continue
        if not (ymin - 1e-6 <= p[:, 1].min() and p[:, 1].max() <= ymax + 1e-6):
            continue
        if not valid_triangle(p):
            continue
        bottom = [(float(x), float(y), zmin) for x, y in p]
        top = [(float(x), float(y), zmax) for x, y in p]
        tris.append([bottom[0], bottom[2], bottom[1]])
        tris.append([top[0], top[1], top[2]])

    # Outer perimeter walls.
    outer = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
    for (x1, y1), (x2, y2) in zip(outer, outer[1:] + outer[:1]):
        tris.append([(x1, y1, zmin), (x2, y2, zmin), (x2, y2, zmax)])
        tris.append([(x1, y1, zmin), (x2, y2, zmax), (x1, y1, zmax)])

    # Hole side walls.
    for hole in holes:
        boundary = hole.boundary()
        for (x1, y1), (x2, y2) in zip(boundary, boundary[1:] + boundary[:1]):
            tris.append([(x1, y1, zmin), (x2, y2, zmax), (x2, y2, zmin)])
            tris.append([(x1, y1, zmin), (x1, y1, zmax), (x2, y2, zmax)])

    return np.array(tris, dtype=np.float64)


def make_ld220mg_adapter_plate() -> np.ndarray:
    x_center = 25.0
    y_center = SERVO_CENTER_Y_MM
    holes: list[Circle | Slot] = [
        # The LD-220MG STEP shows the output/horn boss around R6-R6.5.
        Circle(x_center, y_center, 6.6),
    ]

    # Four small horn holes visible in the LD-220MG STEP around a 7 mm radius.
    for dx, dy, axis in [(-7.0, 0.0, "x"), (7.0, 0.0, "x"), (0.0, -7.0, "y"), (0.0, 7.0, "y")]:
        holes.append(Slot(x_center + dx, y_center + dy, 1.35, 7.0, axis))

    # Four adjustable U-bracket/body slots based on the repeated +/-17.5 and
    # +/-7.5 mm circle centers in the LD-220MG STEP. These are M3-clearance
    # slots with about 10 mm of adjustment in the clamp's length direction.
    for dx in (-17.5, 17.5):
        for dy in (-7.5, 7.5):
            holes.append(Slot(x_center + dx, y_center + dy, 1.9, 13.8, "y"))

    plate = make_plate_with_holes(
        xmin=-5.0,
        xmax=55.0,
        ymin=y_center - 35.0,
        ymax=y_center + 35.0,
        zmin=-5.0,
        zmax=2.0,
        holes=holes,
    )
    connector: list[list[tuple[float, float, float]]] = []
    # Overlap both the adapter plate and the original clamp floor so slicers
    # treat the servo interface as a joined part instead of a separate island.
    add_box(connector, xmin=5.0, xmax=45.0, ymin=y_center - 22.0, ymax=y_center + 22.0, zmin=-5.0, zmax=8.0)
    return np.concatenate([plate, np.array(connector, dtype=np.float64)], axis=0)


def clip_polygon_by_z(poly: list[np.ndarray], plane_z: float, keep_greater: bool) -> list[np.ndarray]:
    if not poly:
        return []

    def inside(point: np.ndarray) -> bool:
        return point[2] >= plane_z - 1.0e-7 if keep_greater else point[2] <= plane_z + 1.0e-7

    out: list[np.ndarray] = []
    prev = poly[-1]
    prev_inside = inside(prev)
    for current in poly:
        current_inside = inside(current)
        if current_inside != prev_inside:
            dz = current[2] - prev[2]
            if abs(dz) > 1.0e-12:
                t = (plane_z - prev[2]) / dz
                out.append(prev + t * (current - prev))
        if current_inside:
            out.append(current)
        prev = current
        prev_inside = current_inside
    return out


def clip_triangles_to_z_slab(triangles: np.ndarray, zmin: float | None = None, zmax: float | None = None) -> np.ndarray:
    clipped: list[np.ndarray] = []
    for tri in triangles:
        poly = [tri[0], tri[1], tri[2]]
        if zmin is not None:
            poly = clip_polygon_by_z(poly, zmin, keep_greater=True)
        if zmax is not None:
            poly = clip_polygon_by_z(poly, zmax, keep_greater=False)
        if len(poly) < 3:
            continue
        for i in range(1, len(poly) - 1):
            clipped.append(np.array([poly[0], poly[i], poly[i + 1]], dtype=np.float64))
    return np.array(clipped, dtype=np.float64)


def make_thread_preserved_bolt(bolt: np.ndarray) -> np.ndarray:
    pitch = 12.0
    first_thread_end = 24.0
    source_pitch_start = 24.0
    source_pitch_end = 36.0
    source_cap_start = 60.0
    source_cap_end = 72.0

    # The original thread length is 60 mm for a roughly 57 mm clamp opening.
    # For the 200 mm opening, use 17 complete 12 mm pitch periods: 204 mm of
    # thread after the knob. This keeps pitch and tooth profile unchanged.
    final_thread_top = 12.0 + math.ceil((TARGET_INNER_OPENING_MM + 4.0) / pitch) * pitch
    final_cap_start = final_thread_top - pitch

    pieces: list[np.ndarray] = [clip_triangles_to_z_slab(bolt, zmax=first_thread_end)]
    pitch_piece = clip_triangles_to_z_slab(bolt, zmin=source_pitch_start, zmax=source_pitch_end)
    mid_repeats = int(round((final_cap_start - first_thread_end) / pitch))
    for i in range(mid_repeats):
        piece = pitch_piece.copy()
        piece[:, :, 2] += i * pitch
        pieces.append(piece)

    cap_piece = clip_triangles_to_z_slab(bolt, zmin=source_cap_start, zmax=source_cap_end)
    cap_piece[:, :, 2] += final_cap_start - source_cap_start
    pieces.append(cap_piece)
    return np.concatenate(pieces, axis=0)


def lengthen_clamp_without_scaling_jaws(desk: np.ndarray) -> np.ndarray:
    y = desk[:, :, 1]
    y_new = y.copy()
    middle = (y > INNER_Y_MIN_MM) & (y < INNER_Y_MAX_MM)
    far = y >= INNER_Y_MAX_MM
    y_new[middle] = INNER_Y_MIN_MM + (y[middle] - INNER_Y_MIN_MM) * Y_STRETCH
    y_new[far] = y[far] + Y_INSERT_MM
    desk[:, :, 1] = y_new
    return desk


def make_wall_height_extensions() -> np.ndarray:
    tris: list[list[tuple[float, float, float]]] = []
    # Add material on top of the two end jaws only. This preserves the original
    # side wall thickness and the existing side holes instead of stretching them.
    add_box(tris, xmin=0.0, xmax=50.0, ymin=0.0, ymax=INNER_Y_MIN_MM, zmin=50.0, zmax=50.0 + OPENING_HEIGHT_INSERT_MM)
    add_box(
        tris,
        xmin=0.0,
        xmax=50.0,
        ymin=INNER_Y_MIN_MM + TARGET_INNER_OPENING_MM,
        ymax=INNER_Y_MIN_MM + TARGET_INNER_OPENING_MM + 10.0,
        zmin=50.0,
        zmax=50.0 + OPENING_HEIGHT_INSERT_MM,
    )
    return np.array(tris, dtype=np.float64)


def main() -> None:
    desk = read_binary_stl(DESK_IN)
    desk = lengthen_clamp_without_scaling_jaws(desk)
    adapter = make_ld220mg_adapter_plate()
    wall_extensions = make_wall_height_extensions()
    desk_out = np.concatenate([desk, wall_extensions, adapter], axis=0)
    write_binary_stl(
        DESK_OUT,
        desk_out,
        (
            "Desk_Mount stretched to 200mm inner opening, "
            f"+{OPENING_HEIGHT_INSERT_MM:.0f}mm height, LD220MG adapter, scale {Y_STRETCH:.6f}"
        ),
    )

    bolt = read_binary_stl(BOLT_IN)
    bolt = make_thread_preserved_bolt(bolt)
    write_binary_stl(
        BOLT_OUT,
        bolt,
        "Mount_Bolt2 extended for 200mm clamp opening with original thread pitch preserved",
    )

    for path in [DESK_OUT, BOLT_OUT]:
        tris = read_binary_stl(path)
        verts = tris.reshape(-1, 3)
        mins = verts.min(axis=0)
        maxs = verts.max(axis=0)
        size = maxs - mins
        print(f"{path.name}: triangles={len(tris)} bbox_min={mins.round(3)} bbox_max={maxs.round(3)} size={size.round(3)}")
    print(
        f"stretch factor: {Y_STRETCH:.6f}; target inner opening: {TARGET_INNER_OPENING_MM:.1f} mm; "
        f"opening height insert: {OPENING_HEIGHT_INSERT_MM:.1f} mm"
    )


if __name__ == "__main__":
    main()
