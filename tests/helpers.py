"""Shared helpers for the test-suite (Python standard library only)."""
import math
import os
import sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

import dxf_polyline_optimizer as dpo  # noqa: E402

EXAMPLES = os.path.join(ROOT, "examples")


def example(name):
    return os.path.join(EXAMPLES, name)


def load(name, plane="auto", precision=None):
    doc = dpo.read_dxf(example(name))
    return doc, dpo.extract_geometry(doc, plane, precision)


def geometry(pieces):
    """A Geometry made of (layer, points, closed) pieces."""
    g = dpo.Geometry()
    g.pieces = pieces
    g.bbox = dpo.bbox_of([p for _, pts, _ in pieces for p in pts])
    return g


def item_dense_points(it, step):
    """Points every ~step along a result item, arcs evaluated exactly."""
    xs, ys, bs = it["x"], it["y"], it["b"]
    n = len(xs)
    out = [(xs[0], ys[0])]
    for k in range(n if it["closed"] else n - 1):
        k2 = (k + 1) % n
        x1, y1, x2, y2 = xs[k], ys[k], xs[k2], ys[k2]
        if bs[k] == 0.0:
            m = max(1, int(math.hypot(x2 - x1, y2 - y1) / step))
            out += [(x1 + (x2 - x1) * j / m, y1 + (y2 - y1) * j / m) for j in range(1, m + 1)]
        else:
            cx, cy, r, th = dpo.bulge_center(x1, y1, x2, y2, bs[k])
            a0 = math.atan2(y1 - cy, x1 - cx)
            m = max(2, int(abs(th) * r / step))
            out += [(cx + r * math.cos(a0 + th * j / m), cy + r * math.sin(a0 + th * j / m))
                    for j in range(1, m + 1)]
    return out


class SegmentIndex:
    """Gridded point-to-polyline distance, deliberately independent from the
    code under test."""

    def __init__(self, polylines, cell):
        self.cell = cell
        self.grid = defaultdict(list)
        for P in polylines:
            for a, b in zip(P, P[1:]):
                n = max(1, int(math.ceil(math.dist(a, b) / cell)))
                for q in range(n):
                    pa = (a[0] + (b[0] - a[0]) * q / n, a[1] + (b[1] - a[1]) * q / n)
                    pb = (a[0] + (b[0] - a[0]) * (q + 1) / n, a[1] + (b[1] - a[1]) * (q + 1) / n)
                    for i in range(math.floor(min(pa[0], pb[0]) / cell), math.floor(max(pa[0], pb[0]) / cell) + 1):
                        for j in range(math.floor(min(pa[1], pb[1]) / cell), math.floor(max(pa[1], pb[1]) / cell) + 1):
                            self.grid[(i, j)].append((pa, pb))

    def dist(self, p, reach):
        best = math.inf
        k = int(math.ceil(reach / self.cell))
        gi, gj = math.floor(p[0] / self.cell), math.floor(p[1] / self.cell)
        for i in range(gi - k, gi + k + 1):
            for j in range(gj - k, gj + k + 1):
                for a, b in self.grid.get((i, j), ()):
                    dx, dy = b[0] - a[0], b[1] - a[1]
                    L2 = dx * dx + dy * dy
                    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
                    best = min(best, math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1]))
        return best


def hausdorff(chains, items, limit):
    """Two-sided distance between the joined original and the result (sampled)."""
    x0, y0, x1, y1 = dpo.bbox_of([p for _, pts, _ in chains for p in pts])
    diag = math.hypot(x1 - x0, y1 - y0)
    cell = max(limit * 2.0, diag / 1500.0, 1e-9)
    step = max(limit, 1e-9)
    orig = [pts + ([pts[0]] if closed else []) for _, pts, closed in chains]
    res = []
    for it in items:
        P = item_dense_points(it, step)
        res.append(P + ([P[0]] if it["closed"] else []))
    io = SegmentIndex(orig, cell)
    ir = SegmentIndex(res, cell)
    worst = 0.0
    for P in res:
        for p in P:
            worst = max(worst, io.dist(p, limit * 1.5))
    for P in orig:
        for a, b in zip(P, P[1:]):
            for t in (0.0, 0.5):
                worst = max(worst, ir.dist((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), limit * 1.5))
    return worst


def c_shape():
    """One closed 'C' outline whose two walls are only 0.1 apart: simplifying it
    with a loose tolerance makes the walls cross."""
    ang = [math.radians(5 + 350 * k / 1499) for k in range(1500)]
    outer = [(10.3 * math.cos(t), 10.3 * math.sin(t)) for t in ang]
    inner = [((10 + 0.2 * math.sin(9 * t)) * math.cos(t), (10 + 0.2 * math.sin(9 * t)) * math.sin(t))
             for t in ang][::-1]
    return outer + inner


def dxf_entities_text(entities):
    """A minimal ASCII DXF with only an ENTITIES section. entities: list of
    (type, [(code, value), ...])."""
    out = ["0\nSECTION\n2\nENTITIES\n"]
    for typ, tags in entities:
        out.append(f"0\n{typ}\n")
        out.extend(f"{c}\n{v}\n" for c, v in tags)
    out.append("0\nENDSEC\n0\nEOF\n")
    return "".join(out)
