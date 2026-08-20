#!/usr/bin/env python3
"""Generate the final single-piece deck STL.

Units are millimeters.  The deck coordinate system is:
  X = length, front to rear
  Y = width, centerline at Y=0
  Z = deck thickness, main deck from Z=0 to Z=5
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, field
from math import cos, pi, sin, sqrt
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile


ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "stl"
LABS_DIR = ROOT / "labs_projects"

SCREW_TAB_FRONT_X_POSITIONS = (60.0, 90.0)
SCREW_TAB_REAR_X_POSITIONS = (180.0, 280.0)
SCREW_TAB_FACE_SIZE = 10.0
SCREW_TAB_THICKNESS = 4.0
SCREW_HOLE_DIAMETER = 3.0

HULL_ASSEMBLY_CENTER_Y = 80.0

MOTOR_PLATFORM_FRONT_X = 150.0
MOTOR_PLATFORM_LENGTH = 128.0
MOTOR_PLATFORM_HOLE_DIAMETER = 3.0
MOTOR_PLATFORM_PAD_RADIUS = 5.5
MOTOR_PLATFORM_HOLES = (
    (9.0, -9.0), (9.0, 9.0),
    (25.0, -25.0), (25.0, 25.0),
    (62.0, -20.0), (62.0, 20.0),
    (102.0, -20.0), (102.0, 20.0),
)

ACCESSORY_HOLES = (
    (108.0, -24.0), (108.0, 24.0),
    (132.0, -24.0), (132.0, 24.0),
)
ACCESSORY_PAD_RADIUS = 5.0
NODE_CONNECTOR_WIDTH = 4.0

DECK_X_MIN = 53.0
DECK_X_MAX = 287.0
DECK_Y_MIN = -74.0
DECK_Y_MAX = 74.0
DECK_Z0 = 0.0
DECK_Z1 = 5.0
DECK_FRAME_WIDTH = 6.0
DECK_RIB_WIDTH = 5.0
HULL_CONNECTOR_Z0 = -10.0

HULL_LENGTH = 320.0
HULL_SPLIT_X = 110.0
HULL_TOP_Z = 64.0
HULL_WALL = 2.0
HULL_TOP_RIM = 2.6
HULL_KEEL_THICKNESS = 2.8
SLEEVE_LENGTH = 40.0
SLEEVE_V2_LENGTH = 40.0
SLEEVE_CLEARANCE = 0.3
SLEEVE_WALL = 2.0
SLEEVE_V2_WALL = HULL_KEEL_THICKNESS
SLEEVE_INTERNAL_WEB_THICKNESS = 1.6


@dataclass
class Mesh:
    name: str
    vertices: list[tuple[float, float, float]] = field(default_factory=list)
    faces: list[tuple[int, int, int]] = field(default_factory=list)
    skip_degenerate_faces: bool = True

    def v(self, p: tuple[float, float, float]) -> int:
        self.vertices.append((float(p[0]), float(p[1]), float(p[2])))
        return len(self.vertices) - 1

    def tri(self, a: int, b: int, c: int) -> None:
        if a != b and b != c and c != a:
            p1, p2, p3 = self.vertices[a], self.vertices[b], self.vertices[c]
            ux, uy, uz = (p2[i] - p1[i] for i in range(3))
            vx, vy, vz = (p3[i] - p1[i] for i in range(3))
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            if self.skip_degenerate_faces and nx * nx + ny * ny + nz * nz < 1e-12:
                return
            self.faces.append((a, b, c))

    def quad(self, a: int, b: int, c: int, d: int) -> None:
        self.tri(a, b, c)
        self.tri(a, c, d)

    def bounds(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        xs = [p[0] for p in self.vertices]
        ys = [p[1] for p in self.vertices]
        zs = [p[2] for p in self.vertices]
        return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))

    def write_stl(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="ascii") as f:
            f.write(f"solid {self.name}\n")
            for a, b, c in self.faces:
                p1, p2, p3 = self.vertices[a], self.vertices[b], self.vertices[c]
                n = normal(p1, p2, p3)
                f.write(f"  facet normal {n[0]:.6g} {n[1]:.6g} {n[2]:.6g}\n")
                f.write("    outer loop\n")
                for p in (p1, p2, p3):
                    f.write(f"      vertex {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n")
                f.write("    endloop\n")
                f.write("  endfacet\n")
            f.write(f"endsolid {self.name}\n")


def normal(
    p1: tuple[float, float, float],
    p2: tuple[float, float, float],
    p3: tuple[float, float, float],
) -> tuple[float, float, float]:
    ux, uy, uz = (p2[i] - p1[i] for i in range(3))
    vx, vy, vz = (p3[i] - p1[i] for i in range(3))
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    length = sqrt(nx * nx + ny * ny + nz * nz)
    if length == 0:
        return (0.0, 0.0, 0.0)
    return (nx / length, ny / length, nz / length)


def mesh_from_3mf(
    project_path: Path,
    object_path: str,
    name: str,
    target_min_x: float | None = None,
    target_min_z: float | None = None,
    skip_degenerate_faces: bool = False,
) -> Mesh:
    with zipfile.ZipFile(project_path) as archive:
        root = ET.fromstring(archive.read(object_path))
    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    source_vertices = [
        (float(v.attrib["x"]), float(v.attrib["y"]), float(v.attrib["z"]))
        for v in root.findall(".//m:vertex", ns)
    ]
    dx = 0.0 if target_min_x is None else target_min_x - min(p[0] for p in source_vertices)
    dz = 0.0 if target_min_z is None else target_min_z - min(p[2] for p in source_vertices)

    mesh = Mesh(name, skip_degenerate_faces=skip_degenerate_faces)
    for x, y, z in source_vertices:
        mesh.v((x + dx, y, z + dz))
    for tri in root.findall(".//m:triangle", ns):
        mesh.tri(int(tri.attrib["v1"]), int(tri.attrib["v2"]), int(tri.attrib["v3"]))
    return mesh


def load_3mf_vertices_and_tris(
    project_path: Path,
    object_path: str,
    target_min_x: float | None = None,
    target_min_z: float | None = None,
) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]:
    with zipfile.ZipFile(project_path) as archive:
        root = ET.fromstring(archive.read(object_path))
    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    vertices = [
        (float(v.attrib["x"]), float(v.attrib["y"]), float(v.attrib["z"]))
        for v in root.findall(".//m:vertex", ns)
    ]
    dx = 0.0 if target_min_x is None else target_min_x - min(p[0] for p in vertices)
    dz = 0.0 if target_min_z is None else target_min_z - min(p[2] for p in vertices)
    vertices = [(x + dx, y, z + dz) for x, y, z in vertices]
    triangles = [
        (int(t.attrib["v1"]), int(t.attrib["v2"]), int(t.attrib["v3"]))
        for t in root.findall(".//m:triangle", ns)
    ]
    return vertices, triangles


def split_inner_socket_profile_from_3mf() -> list[tuple[float, float]]:
    """Return the actual inner split loop from the tuned front hull mesh."""
    vertices, triangles = load_3mf_vertices_and_tris(
        LABS_DIR / "front_hull.3mf",
        "3D/Objects/object_45.model",
        target_min_x=0.0,
        target_min_z=0.0,
    )
    plane_vertices = {i for i, p in enumerate(vertices) if abs(p[0] - HULL_SPLIT_X) < 1e-5}
    plane_triangles = [tri for tri in triangles if all(i in plane_vertices for i in tri)]

    edge_counts: Counter[tuple[int, int]] = Counter()
    for a, b, c in plane_triangles:
        for u, v in ((a, b), (b, c), (c, a)):
            edge_counts[tuple(sorted((u, v)))] += 1

    adjacency: defaultdict[int, list[int]] = defaultdict(list)
    for (a, b), count in edge_counts.items():
        if count == 1:
            adjacency[a].append(b)
            adjacency[b].append(a)

    loops: list[list[int]] = []
    seen: set[int] = set()
    for start in list(adjacency):
        if start in seen:
            continue
        loop: list[int] = []
        previous = None
        current = start
        while True:
            loop.append(current)
            seen.add(current)
            next_vertices = [n for n in adjacency[current] if n != previous]
            if not next_vertices:
                break
            nxt = next_vertices[0]
            if nxt == start:
                break
            previous, current = current, nxt
            if current in loop:
                break
        if len(loop) >= 8:
            loops.append(loop)

    if len(loops) < 2:
        raise RuntimeError("Could not recover inner socket loop from front_hull.3mf")

    def bbox_area(loop: list[int]) -> float:
        ys = [vertices[i][1] for i in loop]
        zs = [vertices[i][2] for i in loop]
        return (max(ys) - min(ys)) * (max(zs) - min(zs))

    inner_loop = min(loops, key=bbox_area)
    return [(vertices[i][1], vertices[i][2]) for i in inner_loop]


def split_inner_socket_profile_from_mesh(mesh: Mesh, split_x: float) -> list[tuple[float, float]]:
    plane_vertices = {i for i, p in enumerate(mesh.vertices) if abs(p[0] - split_x) < 1e-5}
    plane_triangles = [tri for tri in mesh.faces if all(i in plane_vertices for i in tri)]

    edge_counts: Counter[tuple[int, int]] = Counter()
    for a, b, c in plane_triangles:
        for u, v in ((a, b), (b, c), (c, a)):
            edge_counts[tuple(sorted((u, v)))] += 1

    adjacency: defaultdict[int, list[int]] = defaultdict(list)
    for (a, b), count in edge_counts.items():
        if count == 1:
            adjacency[a].append(b)
            adjacency[b].append(a)

    loops: list[list[int]] = []
    seen: set[int] = set()
    for start in list(adjacency):
        if start in seen:
            continue
        loop: list[int] = []
        previous = None
        current = start
        while True:
            loop.append(current)
            seen.add(current)
            next_vertices = [n for n in adjacency[current] if n != previous]
            if not next_vertices:
                break
            nxt = next_vertices[0]
            if nxt == start:
                break
            previous, current = current, nxt
            if current in loop:
                break
        if len(loop) >= 8:
            loops.append(loop)

    if len(loops) < 2:
        raise RuntimeError(f"Could not recover inner socket loop from {mesh.name}")

    def bbox_area(loop: list[int]) -> float:
        ys = [mesh.vertices[i][1] for i in loop]
        zs = [mesh.vertices[i][2] for i in loop]
        return (max(ys) - min(ys)) * (max(zs) - min(zs))

    inner_loop = min(loops, key=bbox_area)
    return [(mesh.vertices[i][1], mesh.vertices[i][2]) for i in inner_loop]


def add_box(m: Mesh, x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> None:
    if x1 <= x0 or y1 <= y0 or z1 <= z0:
        return
    v = [m.v(p) for p in (
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    )]
    m.quad(v[0], v[3], v[2], v[1])
    m.quad(v[4], v[5], v[6], v[7])
    m.quad(v[0], v[4], v[7], v[3])
    m.quad(v[1], v[2], v[6], v[5])
    m.quad(v[0], v[1], v[5], v[4])
    m.quad(v[3], v[7], v[6], v[2])


def add_rect_union(
    m: Mesh,
    rects: list[tuple[float, float, float, float, float, float]],
) -> None:
    xs = sorted({round(r[0], 6) for r in rects} | {round(r[1], 6) for r in rects})
    ys = sorted({round(r[2], 6) for r in rects} | {round(r[3], 6) for r in rects})
    zs = sorted({round(r[4], 6) for r in rects} | {round(r[5], 6) for r in rects})
    filled: set[tuple[int, int, int]] = set()

    for ix in range(len(xs) - 1):
        cx = (xs[ix] + xs[ix + 1]) / 2.0
        for iy in range(len(ys) - 1):
            cy = (ys[iy] + ys[iy + 1]) / 2.0
            for iz in range(len(zs) - 1):
                cz = (zs[iz] + zs[iz + 1]) / 2.0
                if any(x0 <= cx <= x1 and y0 <= cy <= y1 and z0 <= cz <= z1 for x0, x1, y0, y1, z0, z1 in rects):
                    filled.add((ix, iy, iz))

    vertex_cache: dict[tuple[float, float, float], int] = {}

    def v(x: float, y: float, z: float) -> int:
        key = (round(x, 6), round(y, 6), round(z, 6))
        if key not in vertex_cache:
            vertex_cache[key] = m.v(key)
        return vertex_cache[key]

    for ix, iy, iz in sorted(filled):
        x0, x1 = xs[ix], xs[ix + 1]
        y0, y1 = ys[iy], ys[iy + 1]
        z0, z1 = zs[iz], zs[iz + 1]
        if (ix, iy, iz - 1) not in filled:
            m.quad(v(x0, y0, z0), v(x0, y1, z0), v(x1, y1, z0), v(x1, y0, z0))
        if (ix, iy, iz + 1) not in filled:
            m.quad(v(x0, y0, z1), v(x1, y0, z1), v(x1, y1, z1), v(x0, y1, z1))
        if (ix - 1, iy, iz) not in filled:
            m.quad(v(x0, y0, z0), v(x0, y0, z1), v(x0, y1, z1), v(x0, y1, z0))
        if (ix + 1, iy, iz) not in filled:
            m.quad(v(x1, y0, z0), v(x1, y1, z0), v(x1, y1, z1), v(x1, y0, z1))
        if (ix, iy - 1, iz) not in filled:
            m.quad(v(x0, y0, z0), v(x1, y0, z0), v(x1, y0, z1), v(x0, y0, z1))
        if (ix, iy + 1, iz) not in filled:
            m.quad(v(x0, y1, z0), v(x0, y1, z1), v(x1, y1, z1), v(x1, y1, z0))


def add_tube_z(
    m: Mesh,
    cx: float,
    cy: float,
    z0: float,
    z1: float,
    outer_radius: float,
    inner_radius: float,
    segments: int = 36,
) -> None:
    outer_bottom, outer_top, inner_bottom, inner_top = [], [], [], []
    for i in range(segments):
        theta = 2.0 * pi * i / segments
        c, s = cos(theta), sin(theta)
        outer_bottom.append(m.v((cx + outer_radius * c, cy + outer_radius * s, z0)))
        outer_top.append(m.v((cx + outer_radius * c, cy + outer_radius * s, z1)))
        inner_bottom.append(m.v((cx + inner_radius * c, cy + inner_radius * s, z0)))
        inner_top.append(m.v((cx + inner_radius * c, cy + inner_radius * s, z1)))
    for i in range(segments):
        j = (i + 1) % segments
        m.quad(outer_bottom[i], outer_bottom[j], outer_top[j], outer_top[i])
        m.quad(inner_bottom[j], inner_bottom[i], inner_top[i], inner_top[j])
        m.quad(outer_top[i], outer_top[j], inner_top[j], inner_top[i])
        m.quad(outer_bottom[j], outer_bottom[i], inner_bottom[i], inner_bottom[j])


def add_vertical_screw_tab(
    m: Mesh,
    cx: float,
    cy: float,
    z0: float,
    z1: float,
    hole_center_z: float,
    x_width: float = SCREW_TAB_FACE_SIZE,
    y_thickness: float = SCREW_TAB_THICKNESS,
    hole_diameter: float = SCREW_HOLE_DIAMETER,
) -> None:
    half_x = x_width / 2.0
    half_y = y_thickness / 2.0
    radius = hole_diameter / 2.0
    x_min = cx - half_x
    x_max = cx + half_x
    y0 = cy - half_y
    y1 = cy + half_y
    segments = 32

    outer0, outer1, inner0, inner1 = [], [], [], []
    for i in range(segments):
        theta = 2.0 * pi * (i + 0.5) / segments
        dx, dz = cos(theta), sin(theta)
        candidates = []
        if dx > 1e-9:
            candidates.append((x_max - cx) / dx)
        elif dx < -1e-9:
            candidates.append((x_min - cx) / dx)
        if dz > 1e-9:
            candidates.append((z1 - hole_center_z) / dz)
        elif dz < -1e-9:
            candidates.append((z0 - hole_center_z) / dz)
        scale = min(c for c in candidates if c > 0.0)
        outer0.append(m.v((cx + dx * scale, y0, hole_center_z + dz * scale)))
        outer1.append(m.v((cx + dx * scale, y1, hole_center_z + dz * scale)))
        inner0.append(m.v((cx + dx * radius, y0, hole_center_z + dz * radius)))
        inner1.append(m.v((cx + dx * radius, y1, hole_center_z + dz * radius)))

    for i in range(segments):
        j = (i + 1) % segments
        m.quad(outer0[i], outer0[j], inner0[j], inner0[i])
        m.quad(outer1[j], outer1[i], inner1[i], inner1[j])
        m.quad(outer0[j], outer0[i], outer1[i], outer1[j])
        m.quad(inner0[i], inner0[j], inner1[j], inner1[i])


def add_deck_rect(
    rects: list[tuple[float, float, float, float, float, float]],
    x0: float,
    x1: float,
    y0: float,
    y1: float,
) -> None:
    x0 = max(x0, DECK_X_MIN)
    x1 = min(x1, DECK_X_MAX)
    y0 = max(y0, -78.0)
    y1 = min(y1, 78.0)
    if x1 > x0 and y1 > y0:
        rects.append((x0, x1, y0, y1, DECK_Z0, DECK_Z1))


def add_node_x_rib(
    rects: list[tuple[float, float, float, float, float, float]],
    cx: float,
    cy: float,
    target_x: float,
    pad_radius: float,
) -> None:
    x0, x1 = sorted((cx, target_x))
    if target_x < cx:
        x1 -= pad_radius - 0.5
    else:
        x0 += pad_radius - 0.5
    add_deck_rect(rects, x0, x1, cy - NODE_CONNECTOR_WIDTH / 2.0, cy + NODE_CONNECTOR_WIDTH / 2.0)


def add_node_y_rib(
    rects: list[tuple[float, float, float, float, float, float]],
    cx: float,
    cy: float,
    target_y: float,
    pad_radius: float,
) -> None:
    y0, y1 = sorted((cy, target_y))
    if target_y < cy:
        y1 -= pad_radius - 0.5
    else:
        y0 += pad_radius - 0.5
    add_deck_rect(rects, cx - NODE_CONNECTOR_WIDTH / 2.0, cx + NODE_CONNECTOR_WIDTH / 2.0, y0, y1)


def add_node_connectors(
    rects: list[tuple[float, float, float, float, float, float]],
    cx: float,
    cy: float,
    pad_radius: float,
) -> None:
    x_grid = (72.0, 96.0, 120.0, 144.0, 192.0, 236.0, 270.0)
    y_grid = (-48.0, 0.0, 48.0)
    left = max((x for x in x_grid if x < cx), default=DECK_X_MIN + DECK_FRAME_WIDTH)
    right = min((x for x in x_grid if x > cx), default=DECK_X_MAX - DECK_FRAME_WIDTH)
    lower = max((y for y in y_grid if y < cy), default=DECK_Y_MIN + DECK_FRAME_WIDTH)
    upper = min((y for y in y_grid if y > cy), default=DECK_Y_MAX - DECK_FRAME_WIDTH)
    add_node_x_rib(rects, cx, cy, left, pad_radius)
    add_node_x_rib(rects, cx, cy, right, pad_radius)
    add_node_y_rib(rects, cx, cy, lower, pad_radius)
    add_node_y_rib(rects, cx, cy, upper, pad_radius)


def motor_hole_centers() -> list[tuple[float, float]]:
    return [(MOTOR_PLATFORM_FRONT_X + dx, dy) for dx, dy in MOTOR_PLATFORM_HOLES]


def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def interp_profile(x: float, points: tuple[tuple[float, float], ...]) -> float:
    if x <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            t = smoothstep((x - x0) / (x1 - x0))
            return y0 + (y1 - y0) * t
    return points[-1][1]


def hull_half_width(x: float) -> float:
    return interp_profile(x, (
        (0.0, 2.5), (20.0, 14.0), (50.0, 26.0), (80.0, 31.0),
        (110.0, 32.0), (220.0, 32.0), (275.0, 28.0),
        (310.0, 20.0), (320.0, 17.0),
    ))


def hull_top_z(x: float) -> float:
    return interp_profile(x, ((0.0, 60.0), (40.0, 63.0), (110.0, 64.0), (320.0, 64.0)))


def hull_keel_z(x: float) -> float:
    return interp_profile(x, (
        (0.0, 39.0), (20.0, 27.0), (50.0, 13.0), (90.0, 3.0),
        (120.0, 0.0), (230.0, 0.0), (270.0, 3.0), (320.0, 10.0),
    ))


def hull_outer_profile(x: float) -> list[tuple[float, float]]:
    half_width = hull_half_width(x)
    top = hull_top_z(x)
    keel = hull_keel_z(x)
    depth = max(8.0, top - keel)
    scale_y = half_width / 32.0

    # Full section template: near-vertical upper sides, rounded-ish chines,
    # moderate V-bottom, and a small keel flat.
    template = (
        (-32.0, 64.0), (-31.5, 61.0), (-30.5, 48.0), (-27.0, 30.0),
        (-18.0, 18.0), (-8.0, 5.5), (-3.0, 0.0), (3.0, 0.0),
        (8.0, 5.5), (18.0, 18.0), (27.0, 30.0), (30.5, 48.0),
        (31.5, 61.0), (32.0, 64.0),
    )
    return [(y * scale_y, keel + (z / 64.0) * depth) for y, z in template]


def hull_inner_profile(x: float, clearance: float = 0.0) -> list[tuple[float, float]]:
    outer = hull_outer_profile(x)
    inner = []
    for y, z in outer:
        if y > 0:
            y = max(0.25, y - HULL_WALL - clearance)
        elif y < 0:
            y = min(-0.25, y + HULL_WALL + clearance)

        top = hull_top_z(x)
        keel = hull_keel_z(x)
        if z > top - 4.0:
            z -= HULL_TOP_RIM + clearance
        elif z < keel + 8.0:
            z += HULL_KEEL_THICKNESS + clearance
        else:
            z += HULL_WALL * 0.35
        inner.append((y, z))
    return inner


def add_hull_shell(m: Mesh, xs: list[float]) -> None:
    outer_rings = [[m.v((x, y, z)) for y, z in hull_outer_profile(x)] for x in xs]
    inner_rings = [[m.v((x, y, z)) for y, z in hull_inner_profile(x)] for x in xs]
    n = len(outer_rings[0])
    for i in range(len(xs) - 1):
        for j in range(n):
            k = (j + 1) % n
            m.quad(outer_rings[i][j], outer_rings[i + 1][j], outer_rings[i + 1][k], outer_rings[i][k])
            m.quad(inner_rings[i][k], inner_rings[i + 1][k], inner_rings[i + 1][j], inner_rings[i][j])

    # Flat annular faces at the bow/stern/split ends keep the part printable
    # while leaving the internal cavity open for bonding and the sleeve.
    for ring_index, reverse in ((0, False), (-1, True)):
        for j in range(n):
            k = (j + 1) % n
            if reverse:
                m.quad(outer_rings[ring_index][k], outer_rings[ring_index][j], inner_rings[ring_index][j], inner_rings[ring_index][k])
            else:
                m.quad(outer_rings[ring_index][j], outer_rings[ring_index][k], inner_rings[ring_index][k], inner_rings[ring_index][j])


def hull_x_values(start: float, end: float) -> list[float]:
    values = {start, end}
    step = 5.0
    x = start
    while x <= end:
        values.add(round(x, 5))
        x += step
    for x in (0, 10, 20, 30, 40, 50, 70, 90, 110, 120, 160, 180, 220, 270, 300, 310, 320):
        if start <= x <= end:
            values.add(float(x))
    return sorted(values)


def add_hull_screw_tabs(m: Mesh, front: bool) -> None:
    x_positions = SCREW_TAB_FRONT_X_POSITIONS if front else SCREW_TAB_REAR_X_POSITIONS
    for x in x_positions:
        z0 = hull_top_z(x)
        add_vertical_screw_tab(m, x, 0.0, z0, z0 + SCREW_TAB_FACE_SIZE, z0 + SCREW_TAB_FACE_SIZE / 2.0)


def make_parametric_front_hull() -> Mesh:
    m = Mesh("front_hull_section")
    add_hull_shell(m, hull_x_values(0.0, HULL_SPLIT_X))
    add_hull_screw_tabs(m, front=True)
    return m


def make_parametric_rear_hull() -> Mesh:
    m = Mesh("rear_hull_section")
    add_hull_shell(m, hull_x_values(HULL_SPLIT_X, HULL_LENGTH))
    add_hull_screw_tabs(m, front=False)
    return m


def inset_polyline(points: list[tuple[float, float]], amount: float) -> list[tuple[float, float]]:
    out = []
    for y, z in points:
        if y > 0:
            y = max(0.25, y - amount)
        elif y < 0:
            y = min(-0.25, y + amount)
        if z > 35:
            z -= amount
        else:
            z += amount
        out.append((y, z))
    return out


def make_sleeve() -> Mesh:
    m = Mesh("internal_hull_sleeve")
    x0 = HULL_SPLIT_X - SLEEVE_LENGTH / 2.0
    x1 = HULL_SPLIT_X + SLEEVE_LENGTH / 2.0
    xs = (x0, x0 + 1.0, x1 - 1.0, x1)
    socket_profile = split_inner_socket_profile_from_3mf()
    outer_rings = []
    inner_rings = []
    for x in xs:
        chamfer = 1.0 if x in (x0, x1) else 0.0
        outer = inset_polyline(socket_profile, SLEEVE_CLEARANCE + chamfer)
        inner = inset_polyline(outer, SLEEVE_WALL)
        outer_rings.append([m.v((x, y, z)) for y, z in outer])
        inner_rings.append([m.v((x, y, z)) for y, z in inner])

    n = len(outer_rings[0])
    for i in range(len(xs) - 1):
        for j in range(n):
            k = (j + 1) % n
            m.quad(outer_rings[i][j], outer_rings[i + 1][j], outer_rings[i + 1][k], outer_rings[i][k])
            m.quad(inner_rings[i][k], inner_rings[i + 1][k], inner_rings[i + 1][j], inner_rings[i][j])
    for ring_index in (0, -1):
        for j in range(n):
            k = (j + 1) % n
            m.quad(outer_rings[ring_index][j], outer_rings[ring_index][k], inner_rings[ring_index][k], inner_rings[ring_index][j])

    # Internal reinforcing webs.  These do not change the sleeve outer fit, but
    # they make the upper rectangular socket region and lower V/keel region print
    # and act as one stronger sealed insert.
    web_x0 = x0 + 1.0
    web_x1 = x1 - 1.0
    half_web = SLEEVE_INTERNAL_WEB_THICKNESS / 2.0
    add_box(m, web_x0, web_x1, -half_web, half_web, 5.0, 59.1)
    add_rect_union(m, [
        (web_x0, web_x1, -18.4, -16.8, 33.0, 58.8),
        (web_x0, web_x1, 16.8, 18.4, 33.0, 58.8),
        (web_x0, web_x1, -18.4, 18.4, 33.0, 34.6),
    ])
    return m


def profile_bounds(profile: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    ys = [p[0] for p in profile]
    zs = [p[1] for p in profile]
    return min(ys), max(ys), min(zs), max(zs)


def sleeve_v2_inner_profile(profile: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Inset the sleeve socket without crossing the chine transition."""
    if len(profile) != 16:
        return inset_polyline(profile, SLEEVE_V2_WALL)

    inner = []
    for i, (y, z) in enumerate(profile):
        if y > 0:
            y = max(0.25, y - SLEEVE_V2_WALL)
        elif y < 0:
            y = min(-0.25, y + SLEEVE_V2_WALL)

        if i in (0, 1, 2, 3, 14, 15):
            z -= SLEEVE_V2_WALL
        elif i in (4, 13):
            z += SLEEVE_V2_WALL * 0.50
        elif i in (5, 12):
            z += SLEEVE_V2_WALL * 0.55
        elif i in (6, 11):
            z += SLEEVE_V2_WALL * 0.65
        else:
            z += SLEEVE_V2_WALL

        inner.append((y, z))
    return inner


def make_final_sleeve(front_hull: Mesh, rear_hull: Mesh) -> Mesh:
    front_profile = split_inner_socket_profile_from_mesh(front_hull, HULL_SPLIT_X)
    rear_profile = split_inner_socket_profile_from_mesh(rear_hull, HULL_SPLIT_X)
    front_bounds = profile_bounds(front_profile)
    rear_bounds = profile_bounds(rear_profile)
    if any(abs(a - b) > 0.05 for a, b in zip(front_bounds, rear_bounds)):
        raise RuntimeError("Front and rear socket profiles do not match closely enough for sleeve v2")

    m = Mesh("internal_hull_sleeve")
    x0 = HULL_SPLIT_X - SLEEVE_V2_LENGTH / 2.0
    x1 = HULL_SPLIT_X + SLEEVE_V2_LENGTH / 2.0
    profile = inset_polyline(front_profile, SLEEVE_CLEARANCE)
    inner_profile = sleeve_v2_inner_profile(profile)
    outer_rings = [
        [m.v((x0, y, z)) for y, z in profile],
        [m.v((x1, y, z)) for y, z in profile],
    ]
    inner_rings = [
        [m.v((x0, y, z)) for y, z in inner_profile],
        [m.v((x1, y, z)) for y, z in inner_profile],
    ]
    n = len(profile)

    for i in range(len(outer_rings) - 1):
        for j in range(n):
            k = (j + 1) % n
            m.quad(outer_rings[i][j], outer_rings[i + 1][j], outer_rings[i + 1][k], outer_rings[i][k])
            m.quad(inner_rings[i][k], inner_rings[i + 1][k], inner_rings[i + 1][j], inner_rings[i][j])
    for ring_index in (0, -1):
        for j in range(n):
            k = (j + 1) % n
            m.quad(
                outer_rings[ring_index][j],
                outer_rings[ring_index][k],
                inner_rings[ring_index][k],
                inner_rings[ring_index][j],
            )
    return m


def make_front_hull() -> Mesh:
    """Restore the latest tuned front hull from the slicer project baseline."""
    return mesh_from_3mf(
        LABS_DIR / "front_hull.3mf",
        "3D/Objects/object_45.model",
        "front_hull_section",
        target_min_x=0.0,
        target_min_z=0.0,
    )


def make_rear_hull() -> Mesh:
    """Restore the latest tuned rear hull from the slicer project baseline."""
    return mesh_from_3mf(
        LABS_DIR / "rear_hull.3mf",
        "3D/Objects/object_46.model",
        "rear_hull_section",
        target_min_x=110.0,
        target_min_z=0.0,
    )


def make_deck() -> Mesh:
    m = Mesh("deck")
    rects: list[tuple[float, float, float, float, float, float]] = []

    add_deck_rect(rects, DECK_X_MIN, DECK_X_MAX, DECK_Y_MIN, DECK_Y_MIN + DECK_FRAME_WIDTH)
    add_deck_rect(rects, DECK_X_MIN, DECK_X_MAX, DECK_Y_MAX - DECK_FRAME_WIDTH, DECK_Y_MAX)
    add_deck_rect(rects, DECK_X_MIN, DECK_X_MIN + DECK_FRAME_WIDTH, DECK_Y_MIN, DECK_Y_MAX)
    add_deck_rect(rects, DECK_X_MAX - DECK_FRAME_WIDTH, DECK_X_MAX, DECK_Y_MIN, DECK_Y_MAX)

    for y in (-48.0, 0.0, 48.0):
        add_deck_rect(rects, DECK_X_MIN + DECK_FRAME_WIDTH, DECK_X_MAX - DECK_FRAME_WIDTH, y - DECK_RIB_WIDTH / 2.0, y + DECK_RIB_WIDTH / 2.0)
    for x in (72.0, 96.0, 120.0, 144.0, 192.0, 236.0, 270.0):
        add_deck_rect(rects, x - DECK_RIB_WIDTH / 2.0, x + DECK_RIB_WIDTH / 2.0, DECK_Y_MIN + DECK_FRAME_WIDTH, DECK_Y_MAX - DECK_FRAME_WIDTH)

    motor_x0 = MOTOR_PLATFORM_FRONT_X - 4.0
    motor_x1 = MOTOR_PLATFORM_FRONT_X + MOTOR_PLATFORM_LENGTH + 4.0
    add_deck_rect(rects, motor_x0, motor_x1, -36.0, -31.0)
    add_deck_rect(rects, motor_x0, motor_x1, 31.0, 36.0)
    add_deck_rect(rects, motor_x0, motor_x0 + 6.0, -34.0, 34.0)
    add_deck_rect(rects, motor_x1 - 6.0, motor_x1, -34.0, 34.0)

    for cx, cy in motor_hole_centers():
        add_tube_z(m, cx, cy, DECK_Z0, DECK_Z1, MOTOR_PLATFORM_PAD_RADIUS, MOTOR_PLATFORM_HOLE_DIAMETER / 2.0)
        add_node_connectors(rects, cx, cy, MOTOR_PLATFORM_PAD_RADIUS)

    for cx, cy in ACCESSORY_HOLES:
        add_tube_z(m, cx, cy, DECK_Z0, DECK_Z1, ACCESSORY_PAD_RADIUS, MOTOR_PLATFORM_HOLE_DIAMETER / 2.0)
        add_node_connectors(rects, cx, cy, ACCESSORY_PAD_RADIUS)

    rects.append((53.0, DECK_X_MAX, -78.0, -74.0, DECK_Z0, DECK_Z1))
    rects.append((53.0, DECK_X_MAX, 74.0, 78.0, DECK_Z0, DECK_Z1))

    for x in SCREW_TAB_FRONT_X_POSITIONS + SCREW_TAB_REAR_X_POSITIONS:
        for side in (-1.0, 1.0):
            cy = side * (HULL_ASSEMBLY_CENTER_Y - SCREW_TAB_THICKNESS)
            add_vertical_screw_tab(
                m,
                x,
                cy,
                HULL_CONNECTOR_Z0,
                DECK_Z0,
                HULL_CONNECTOR_Z0 + SCREW_TAB_FACE_SIZE / 2.0,
            )
            y0, y1 = sorted((side * (DECK_Y_MAX - 14.0), side * DECK_Y_MAX))
            x0, x1 = x - 7.0, x + 7.0
            if x == SCREW_TAB_FRONT_X_POSITIONS[0]:
                x0 = DECK_X_MIN
            add_deck_rect(rects, x0, x1, y0, y1)

    add_rect_union(m, rects)
    return m


def make_fan_stand() -> Mesh:
    return mesh_from_3mf(
        LABS_DIR / "fan_stand.3mf",
        "3D/Objects/object_1.model",
        "fan_stand",
    )


def clean_stl_dir() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for path in OUT_DIR.glob("*.stl"):
        path.unlink()


def main() -> None:
    clean_stl_dir()
    front_hull = make_front_hull()
    rear_hull = make_rear_hull()
    parts = [
        make_deck(),
        front_hull,
        rear_hull,
        make_final_sleeve(front_hull, rear_hull),
        make_fan_stand(),
    ]
    for part in parts:
        out_path = OUT_DIR / f"{part.name}.stl"
        part.write_stl(out_path)
        lo, hi = part.bounds()
        print(
            f"{part.name} faces={len(part.faces)} "
            f"bounds=({lo[0]:.1f},{lo[1]:.1f},{lo[2]:.1f}).."
            f"({hi[0]:.1f},{hi[1]:.1f},{hi[2]:.1f})"
        )


if __name__ == "__main__":
    main()
