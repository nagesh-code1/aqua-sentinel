"""Tunnel network layout: rasterise rooms/tunnels to a grid, extract walls, build meshes, analyse routes.

Coordinates: metres, X east, Y north, floor at z = 0. Tunnels are axis-aligned polylines.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy import ndimage

HAUNCH = 0.30          # chamfer between wall and ceiling in tunnels (gives an arched look)
HAUNCH_MAX_H = 2.7     # only tunnels/low rooms get the haunch
WALL_TEX_M = 3.2       # wall texture covers 3.2 m x 3.2 m
FLOOR_TEX_M = 4.0


@dataclass
class Region:
    kind: str                  # 'room' | 'tunnel'
    name: str
    height: float
    rects: List[Tuple[float, float, float, float]]   # xmin, ymin, xmax, ymax
    ends: List[Tuple[float, float]] = field(default_factory=list)  # tunnel endpoints
    width: float = 0.0


def regions_from_spec(spec: dict) -> List[Region]:
    default_h = float(spec.get('default_height', 2.2))
    out = []
    for r in spec['regions']:
        h = float(r.get('height', default_h))
        if r['type'] == 'room':
            (x0, y0), (x1, y1) = r['min'], r['max']
            out.append(Region('room', r['name'], h, [(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))]))
        elif r['type'] == 'tunnel':
            w = float(r['width'])
            pts = [tuple(map(float, p)) for p in r['points']]
            rects = []
            for (ax, ay), (bx, by) in zip(pts, pts[1:]):
                if ax != bx and ay != by:
                    raise ValueError(f"tunnel {r['name']}: segment {ax,ay}->{bx,by} is not axis-aligned")
                # extend by w/2 at both ends so corners are filled
                rects.append((min(ax, bx) - w / 2, min(ay, by) - w / 2, max(ax, bx) + w / 2, max(ay, by) + w / 2))
            out.append(Region('tunnel', r['name'], h, rects, ends=[pts[0], pts[-1]], width=w))
        else:
            raise ValueError(f"unknown region type {r['type']}")
    return out


class Grid:
    def __init__(self, regions: List[Region], cell: float, margin: float = 1.0):
        xs = [v for rg in regions for r in rg.rects for v in (r[0], r[2])]
        ys = [v for rg in regions for r in rg.rects for v in (r[1], r[3])]
        self.cell = cell
        self.x0 = math.floor((min(xs) - margin) / cell) * cell
        self.y0 = math.floor((min(ys) - margin) / cell) * cell
        self.nx = int(math.ceil((max(xs) + margin - self.x0) / cell))
        self.ny = int(math.ceil((max(ys) + margin - self.y0) / cell))
        self.free = np.zeros((self.nx, self.ny), bool)
        self.ceil = np.zeros((self.nx, self.ny), float)
        self.owner = np.full((self.nx, self.ny), -1, int)
        for idx, rg in enumerate(regions):
            for (a, b, c, d) in rg.rects:
                i0, j0 = self.index(a + 1e-6, b + 1e-6)
                i1, j1 = self.index(c - 1e-6, d - 1e-6)
                sl = (slice(i0, i1 + 1), slice(j0, j1 + 1))
                self.free[sl] = True
                self.ceil[sl] = np.maximum(self.ceil[sl], rg.height)
                self.owner[sl] = np.where(self.owner[sl] < 0, idx, self.owner[sl])

    def index(self, x, y):
        return int((x - self.x0) // self.cell), int((y - self.y0) // self.cell)

    def centre(self, i, j):
        return self.x0 + (i + 0.5) * self.cell, self.y0 + (j + 0.5) * self.cell

    def is_free(self, x, y) -> bool:
        i, j = self.index(x, y)
        return 0 <= i < self.nx and 0 <= j < self.ny and bool(self.free[i, j])


# ---------------------------------------------------------------- walls
@dataclass
class WallRun:
    axis: str        # 'x' => wall plane x = const (runs along y); 'y' => plane y = const
    coord: float     # plane position
    a: float         # start along the run
    b: float         # end along the run
    z0: float
    z1: float
    normal: int      # +1/-1 along the plane's axis, pointing into free space


def extract_walls(g: Grid) -> List[WallRun]:
    runs: List[WallRun] = []
    c = g.cell
    free, ceil = g.free, g.ceil
    pad_free = np.pad(free, 1, constant_values=False)
    pad_ceil = np.pad(ceil, 1, constant_values=0.0)

    def emit(axis, coord, segs, normal):
        # segs: list of (k, z0, z1) contiguous along k; merge equal (z0, z1)
        segs.sort()
        start = None
        for k, z0, z1 in segs + [(None, None, None)]:
            if start is not None and (k != prev_k + 1 or (z0, z1) != (sz0, sz1)):
                lo = (g.y0 if axis == 'x' else g.x0) + start * c
                hi = (g.y0 if axis == 'x' else g.x0) + (prev_k + 1) * c
                runs.append(WallRun(axis, coord, lo, hi, sz0, sz1, normal))
                start = None
            if k is None:
                break
            if start is None:
                start, sz0, sz1 = k, z0, z1
            prev_k = k

    # walls between cell (i,j) and (i+1,j): plane x = x0 + (i+1) c
    for i in range(-1, g.nx):
        a_free, b_free = pad_free[i + 1, 1:-1], pad_free[i + 2, 1:-1]
        a_h, b_h = pad_ceil[i + 1, 1:-1], pad_ceil[i + 2, 1:-1]
        x = g.x0 + (i + 1) * c
        for normal, mask, lo, hi in (
                (-1, a_free & ~b_free, 0 * a_h, a_h),                 # free on -x side, face points -x
                (+1, b_free & ~a_free, 0 * b_h, b_h),
                (-1, a_free & b_free & (b_h > a_h + 1e-6), a_h, b_h),  # step: lower on -x side
                (+1, a_free & b_free & (a_h > b_h + 1e-6), b_h, a_h)):
            js = np.nonzero(mask)[0]
            if len(js):
                emit('x', x, [(int(j), float(lo[j]), float(hi[j])) for j in js], normal)
    for j in range(-1, g.ny):
        a_free, b_free = pad_free[1:-1, j + 1], pad_free[1:-1, j + 2]
        a_h, b_h = pad_ceil[1:-1, j + 1], pad_ceil[1:-1, j + 2]
        y = g.y0 + (j + 1) * c
        for normal, mask, lo, hi in (
                (-1, a_free & ~b_free, 0 * a_h, a_h),
                (+1, b_free & ~a_free, 0 * b_h, b_h),
                (-1, a_free & b_free & (b_h > a_h + 1e-6), a_h, b_h),
                (+1, a_free & b_free & (a_h > b_h + 1e-6), b_h, a_h)):
            ids = np.nonzero(mask)[0]
            if len(ids):
                emit('y', y, [(int(i), float(lo[i]), float(hi[i])) for i in ids], normal)
    return runs


def greedy_rects(mask: np.ndarray) -> List[Tuple[int, int, int, int]]:
    """Cover a boolean mask with axis-aligned rectangles (i0, j0, i1, j1) inclusive-exclusive."""
    used = np.zeros_like(mask, bool)
    out = []
    nx, ny = mask.shape
    for i in range(nx):
        j = 0
        while j < ny:
            if not mask[i, j] or used[i, j]:
                j += 1
                continue
            j1 = j
            while j1 < ny and mask[i, j1] and not used[i, j1]:
                j1 += 1
            i1 = i + 1
            while i1 < nx and mask[i1, j:j1].all() and not used[i1, j:j1].any():
                i1 += 1
            used[i:i1, j:j1] = True
            out.append((i, j, i1, j1))
            j = j1
    return out


# ---------------------------------------------------------------- meshes
class Mesh:
    def __init__(self):
        self.v, self.vt, self.vn, self.f = [], [], [], []

    def quad(self, p, uv, n):
        """p: 4 corners counter-clockwise seen from the normal side."""
        base_v, base_t = len(self.v) + 1, len(self.vt) + 1
        self.v.extend(p)
        self.vt.extend(uv)
        self.vn.append(n)
        ni = len(self.vn)
        self.f.append([(base_v + k, base_t + k, ni) for k in (0, 1, 2)])
        self.f.append([(base_v + k, base_t + k, ni) for k in (0, 2, 3)])

    def write_obj(self, path, name):
        with open(path, 'w', encoding='ascii') as fh:
            fh.write(f'# AQUA-SENTINEL generated mesh: {name}\no {name}\n')
            fh.writelines(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in self.v)
            fh.writelines(f'vt {u:.4f} {v:.4f}\n' for u, v in self.vt)
            fh.writelines(f'vn {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in self.vn)
            for tri in self.f:
                fh.write('f ' + ' '.join(f'{a}/{b}/{c}' for a, b, c in tri) + '\n')

    @property
    def triangles(self):
        return len(self.f)


def wall_mesh(runs: List[WallRun]) -> Mesh:
    m = Mesh()
    for w in runs:
        z0, z1 = w.z0, w.z1
        if w.axis == 'x':
            x = w.coord
            if w.normal < 0:   # face points -x: CCW from -x side means y decreasing
                p = [(x, w.b, z0), (x, w.a, z0), (x, w.a, z1), (x, w.b, z1)]
                u = [w.b, w.a]
            else:
                p = [(x, w.a, z0), (x, w.b, z0), (x, w.b, z1), (x, w.a, z1)]
                u = [w.a, w.b]
            n = (float(w.normal), 0.0, 0.0)
        else:
            y = w.coord
            if w.normal < 0:   # face points -y: CCW seen from -y => x increasing
                p = [(w.a, y, z0), (w.b, y, z0), (w.b, y, z1), (w.a, y, z1)]
                u = [w.a, w.b]
            else:
                p = [(w.b, y, z0), (w.a, y, z0), (w.a, y, z1), (w.b, y, z1)]
                u = [w.b, w.a]
            n = (0.0, float(w.normal), 0.0)
        uv = [(u[0] / WALL_TEX_M, z0 / WALL_TEX_M), (u[1] / WALL_TEX_M, z0 / WALL_TEX_M),
              (u[1] / WALL_TEX_M, z1 / WALL_TEX_M), (u[0] / WALL_TEX_M, z1 / WALL_TEX_M)]
        m.quad(p, uv, n)
    return m


def haunch_mesh(runs: List[WallRun]) -> Mesh:
    """45-degree chamfer strip where tunnel walls meet the ceiling (full-height walls only)."""
    m = Mesh()
    for w in runs:
        if w.z0 > 1e-6 or w.z1 > HAUNCH_MAX_H:
            continue
        z1, zb = w.z1, w.z1 - HAUNCH
        if w.axis == 'x':
            x, xi = w.coord, w.coord + w.normal * HAUNCH
            lo, hi = (w.b, w.a) if w.normal < 0 else (w.a, w.b)
            p = [(x, lo, zb), (x, hi, zb), (xi, hi, z1), (xi, lo, z1)]
            n = (w.normal * 0.7071, 0.0, -0.7071)
        else:
            y, yi = w.coord, w.coord + w.normal * HAUNCH
            lo, hi = (w.a, w.b) if w.normal < 0 else (w.b, w.a)
            p = [(lo, y, zb), (hi, y, zb), (hi, yi, z1), (lo, yi, z1)]
            n = (0.0, w.normal * 0.7071, -0.7071)
        uv = [(lo / WALL_TEX_M, zb / WALL_TEX_M), (hi / WALL_TEX_M, zb / WALL_TEX_M),
              (hi / WALL_TEX_M, (zb + 0.42) / WALL_TEX_M), (lo / WALL_TEX_M, (zb + 0.42) / WALL_TEX_M)]
        m.quad(p, uv, n)
    return m


def flat_mesh(g: Grid, up: bool) -> Mesh:
    m = Mesh()
    c = g.cell
    heights = [0.0] if up else sorted(set(np.round(g.ceil[g.free], 3)))
    for h in heights:
        mask = g.free if up else (g.free & (np.abs(g.ceil - h) < 1e-3))
        for i0, j0, i1, j1 in greedy_rects(mask):
            xa, ya = g.x0 + i0 * c, g.y0 + j0 * c
            xb, yb = g.x0 + i1 * c, g.y0 + j1 * c
            uv = lambda x, y: (x / FLOOR_TEX_M, y / FLOOR_TEX_M)  # noqa: E731
            if up:
                p = [(xa, ya, 0.0), (xb, ya, 0.0), (xb, yb, 0.0), (xa, yb, 0.0)]
                n = (0.0, 0.0, 1.0)
            else:
                p = [(xa, ya, h), (xa, yb, h), (xb, yb, h), (xb, ya, h)]
                n = (0.0, 0.0, -1.0)
            m.quad(p, [uv(x, y) for x, y, _ in p], n)
    return m


def wall_collision_boxes(runs: List[WallRun], thickness: float = 0.2):
    """Boxes (cx, cy, cz, sx, sy, sz) behind each floor-level wall run."""
    boxes = []
    for w in runs:
        if w.z0 > 1e-6:
            continue
        L, H = w.b - w.a, w.z1
        off = -w.normal * thickness / 2
        if w.axis == 'x':
            boxes.append((w.coord + off, (w.a + w.b) / 2, H / 2, thickness, L, H))
        else:
            boxes.append(((w.a + w.b) / 2, w.coord + off, H / 2, L, thickness, H))
    return boxes


# ---------------------------------------------------------------- analysis
ROBOT_HALF_WIDTH = 0.42   # wheel outer edge 0.405 m + 1.5 cm


def traversable(g: Grid, blocked: Optional[np.ndarray] = None, clearance: float = ROBOT_HALF_WIDTH) -> np.ndarray:
    free = g.free.copy()
    if blocked is not None:
        free &= ~blocked
    dist = ndimage.distance_transform_edt(free) * g.cell
    return dist >= clearance


def reachable(trav: np.ndarray, start_ij) -> np.ndarray:
    lab, _ = ndimage.label(trav)
    s = lab[start_ij]
    return lab == s if s > 0 else np.zeros_like(trav)


def loop_count(mask: np.ndarray) -> int:
    """Independent loops in a 2D free region = enclosed solid components (holes)."""
    solid = ~mask
    lab, n = ndimage.label(solid)
    border = set(np.unique(np.concatenate([lab[0, :], lab[-1, :], lab[:, 0], lab[:, -1]]))) - {0}
    return n - len(border)


def bottleneck_width(g: Grid, a_ij, b_ij, blocked=None) -> float:
    """Widest robot (2 x clearance) that can still travel from a to b."""
    free = g.free.copy()
    if blocked is not None:
        free &= ~blocked
    dist = ndimage.distance_transform_edt(free) * g.cell
    lo, hi = 0.0, float(dist.max())
    for _ in range(20):
        mid = (lo + hi) / 2
        lab, _ = ndimage.label(dist >= mid)
        if lab[a_ij] > 0 and lab[a_ij] == lab[b_ij]:
            lo = mid
        else:
            hi = mid
    return 2 * lo


def dead_ends(regions: List[Region]) -> List[Tuple[str, Tuple[float, float]]]:
    """Tunnel endpoints that do not open into another region."""
    out = []
    for idx, rg in enumerate(regions):
        for (ex, ey) in rg.ends:
            inside_other = any(
                r[0] - 1e-6 <= ex <= r[2] + 1e-6 and r[1] - 1e-6 <= ey <= r[3] + 1e-6
                for k, other in enumerate(regions) if k != idx for r in other.rects)
            if not inside_other:
                out.append((rg.name, (ex, ey)))
    return out


def rasterise_boxes(g: Grid, boxes) -> np.ndarray:
    """Mark grid cells covered by axis-aligned boxes (xmin, ymin, xmax, ymax)."""
    m = np.zeros_like(g.free)
    for (a, b, c, d) in boxes:
        i0, j0 = g.index(a, b)
        i1, j1 = g.index(c, d)
        m[max(0, i0):min(g.nx, i1 + 1), max(0, j0):min(g.ny, j1 + 1)] = True
    return m
