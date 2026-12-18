#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DXF Polyline Optimizer
======================

A free DXF editor written in Python, for everyone. It turns the fragmented
outlines that 3D, CAM and scanning software export to DXF (thousands of tiny
LINEs, arcs, splines, polylines or plain POINTs) into a few clean, light
polylines ready for any CAD:

  1. JOIN      pieces whose endpoints are closer than a gap x;
  2. SIMPLIFY  inside a tolerance band (Douglas-Peucker / Visvalingam-Whyatt,
               sharp-corner protection, short-segment merging, true arcs);
  3. CHECK     every element against the original with an exact Hausdorff test,
               optionally capped by a form tolerance; crossings created by the
               simplification are fixed, outer outlines and holes are recognised,
               and a report card scores the result from 0 to 100;
  4. WRITE     a generic DXF R12 file (polylines with arcs, or separate lines
               and arcs) that virtually every CAD/CAM program can read, or
               DXF R2010 with light polylines (optional, needs the open-source
               ezdxf library).

Only the Python standard library is required (GUI in Tkinter).

Usage
-----
    python dxf_polyline_optimizer.py                  # GUI
    python dxf_polyline_optimizer.py drawing.dxf      # GUI, opens the file
    python dxf_polyline_optimizer.py in.dxf -o out.dxf --tol 0.02
    python dxf_polyline_optimizer.py in.dxf -o out.dxf --limit 0.1 --format r12lines
    python dxf_polyline_optimizer.py --help

License: MIT
"""
from __future__ import annotations

import argparse
import bisect
import codecs
import heapq
import json
import math
import os
import queue
import sys
import threading
import time
import traceback
from collections import defaultdict

__version__ = "0.1.0"
APP_NAME = "DXF Polyline Optimizer"

INF = float("inf")
TWO_PI = 2.0 * math.pi

UNIT_NAMES = {0: "", 1: "in", 2: "ft", 3: "mi", 4: "mm", 5: "cm", 6: "m", 7: "km",
              8: "µin", 9: "mil", 10: "yd", 11: "Å", 12: "nm", 13: "µm", 14: "dm"}


# =============================================================================
#  Small helpers
# =============================================================================

def _f(v, default=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _i(v, default=0):
    try:
        return int(float(v))
    except (TypeError, ValueError):
        return default


def _first(tags, code, default=None):
    for c, v in tags:
        if c == code:
            return v
    return default


def _td(tags):
    """First value of every group code -> dict."""
    d = {}
    for c, v in tags:
        if c not in d:
            d[c] = v
    return d


def fmt_num(v):
    """Compact human readable number (UI)."""
    if v is None or v != v:
        return "–"
    if math.isinf(v):
        return "∞"
    a = abs(v)
    if a == 0:
        return "0"
    if a >= 100:
        s = f"{v:.1f}"
    elif a >= 1:
        s = f"{v:.3f}"
    else:
        d = min(12, 3 - int(math.floor(math.log10(a))))
        s = f"{v:.{d}f}"
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return s


def fmt_int(n):
    return f"{n:,}"


def plural(n, word, many=None):
    """'1 polyline', '4 polylines'."""
    return f"{n:,} {word if n == 1 else (many or word + 's')}"


def parse_num(s):
    """Accepts both '0.05' and '0,05'."""
    return float(str(s).strip().replace(",", "."))


def poly_length(pts, closed=False):
    L = 0.0
    for k in range(1, len(pts)):
        L += math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1])
    if closed and len(pts) > 2:
        L += math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1])
    return L


def clean_points(pts, closed, eps=0.0):
    """Remove consecutive duplicates (and the repeated first point of closed loops)."""
    if not pts:
        return []
    out = [pts[0]]
    e2 = eps * eps
    for p in pts[1:]:
        q = out[-1]
        dx = p[0] - q[0]
        dy = p[1] - q[1]
        if dx * dx + dy * dy > e2:
            out.append(p)
    if closed:
        while len(out) > 1:
            dx = out[-1][0] - out[0][0]
            dy = out[-1][1] - out[0][1]
            if dx * dx + dy * dy <= e2:
                out.pop()
            else:
                break
    return out


def bbox_of(pts):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


# =============================================================================
#  1. DXF reading (ASCII DXF, R12 ... R2018)
# =============================================================================

class DXFError(Exception):
    pass


class Entity:
    __slots__ = ("type", "tags", "vertices")

    def __init__(self, typ, tags):
        self.type = typ
        self.tags = tags
        self.vertices = None  # POLYLINE only: list of VERTEX tag lists


class DxfDocument:
    def __init__(self):
        self.header = {}     # $VAR -> {code: value}
        self.layers = {}     # name -> {"color", "off", "frozen"}
        self.blocks = {}     # name -> {"base", "flags", "entities"}
        self.entities = []   # model space entities
        self.path = ""

    @property
    def version(self):
        return self.header.get("$ACADVER", {}).get(1, "")

    @property
    def insunits(self):
        return _i(self.header.get("$INSUNITS", {}).get(70, 0))


def _decode_dxf(data):
    if b"Binary DXF\r\n\x1a" in data[:32]:
        raise DXFError("Binary DXF is not supported: export the file again as ASCII (text) DXF.")
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return data.decode("cp1252", errors="replace")


def _tags_from_text(text):
    lines = text.split("\n")
    n = len(lines)
    tags = []
    append = tags.append
    i = 0
    while i + 1 < n:
        cs = lines[i].strip()
        if not cs:
            if not any(l.strip() for l in lines[i:]):
                break
            raise DXFError(f"Line {i + 1}: missing group code (damaged DXF file?).")
        try:
            code = int(cs)
        except ValueError:
            raise DXFError(f"Line {i + 1}: invalid group code ({cs[:24]!r}). "
                           "Is this an ASCII DXF file?") from None
        append((code, lines[i + 1].strip()))
        i += 2
    return tags


def _split_entities(tags):
    out = []
    cur = None
    for code, val in tags:
        if code == 0:
            cur = (val, [])
            out.append(cur)
        elif cur is not None:
            cur[1].append((code, val))
    return out


def _fold_entities(raw):
    """Attach VERTEX lists to POLYLINE, drop ATTRIB/SEQEND."""
    out = []
    i = 0
    n = len(raw)
    while i < n:
        typ, t = raw[i]
        if typ == "POLYLINE":
            e = Entity(typ, t)
            verts = []
            i += 1
            while i < n and raw[i][0] == "VERTEX":
                verts.append(raw[i][1])
                i += 1
            if i < n and raw[i][0] == "SEQEND":
                i += 1
            e.vertices = verts
            out.append(e)
            continue
        if typ not in ("VERTEX", "SEQEND", "ATTRIB", "ENDBLK"):
            out.append(Entity(typ, t))
        i += 1
    return out


def _parse_header(sec, doc):
    cur = None
    for code, val in sec:
        if code == 9:
            cur = {}
            doc.header[val] = cur
        elif cur is not None and code not in cur:
            cur[code] = val


def _parse_tables(sec, doc):
    table = None
    for typ, t in _split_entities(sec):
        if typ == "TABLE":
            table = _first(t, 2)
        elif typ == "ENDTAB":
            table = None
        elif typ == "LAYER" and table in (None, "LAYER"):
            name = _first(t, 2, "0")
            col = _i(_first(t, 62, 7), 7)
            flags = _i(_first(t, 70, 0))
            doc.layers[name] = {"color": abs(col) if col else 7, "off": col < 0,
                                "frozen": bool(flags & 1)}


def _parse_blocks(sec, doc):
    raw = _split_entities(sec)
    i = 0
    n = len(raw)
    while i < n:
        typ, t = raw[i]
        if typ == "BLOCK":
            name = _first(t, 2) or _first(t, 3, "")
            base = (_f(_first(t, 10)), _f(_first(t, 20)), _f(_first(t, 30)))
            flags = _i(_first(t, 70, 0))
            j = i + 1
            while j < n and raw[j][0] != "ENDBLK":
                j += 1
            doc.blocks[name] = {"base": base, "flags": flags,
                                "entities": _fold_entities(raw[i + 1:j])}
            i = j + 1
        else:
            i += 1


def read_dxf(path):
    """Read an ASCII DXF file (all versions R12...R2018)."""
    with open(path, "rb") as fh:
        data = fh.read()
    tags = _tags_from_text(_decode_dxf(data))
    doc = DxfDocument()
    doc.path = path
    i = 0
    n = len(tags)
    found = False
    while i < n:
        code, val = tags[i]
        if code == 0 and val == "SECTION":
            name = tags[i + 1][1] if i + 1 < n and tags[i + 1][0] == 2 else ""
            j = k = i + 2
            while k < n and not (tags[k][0] == 0 and tags[k][1] == "ENDSEC"):
                k += 1
            sec = tags[j:k]
            if name == "HEADER":
                _parse_header(sec, doc)
            elif name == "TABLES":
                _parse_tables(sec, doc)
            elif name == "BLOCKS":
                _parse_blocks(sec, doc)
            elif name == "ENTITIES":
                doc.entities.extend(_fold_entities(_split_entities(sec)))
                found = True
            i = k + 1
        elif code == 0 and val == "EOF":
            break
        else:
            i += 1
    if not found and not doc.blocks:
        raise DXFError("No ENTITIES section found: this does not look like a valid DXF file.")
    return doc


# =============================================================================
#  2. Geometry extraction: entities -> 2D point chains ("pieces") + points
# =============================================================================

IDENTITY = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0))


def mat_mul(A, B):
    """Affine 3x4 composition: apply B first, then A."""
    r = []
    for i in range(3):
        a0, a1, a2, a3 = A[i]
        r.append((a0 * B[0][0] + a1 * B[1][0] + a2 * B[2][0],
                  a0 * B[0][1] + a1 * B[1][1] + a2 * B[2][1],
                  a0 * B[0][2] + a1 * B[1][2] + a2 * B[2][2],
                  a0 * B[0][3] + a1 * B[1][3] + a2 * B[2][3] + a3))
    return tuple(r)


def mat_apply(M, x, y, z):
    return (M[0][0] * x + M[0][1] * y + M[0][2] * z + M[0][3],
            M[1][0] * x + M[1][1] * y + M[1][2] * z + M[1][3],
            M[2][0] * x + M[2][1] * y + M[2][2] * z + M[2][3])


def mat_scale_factor(M):
    s = max(math.sqrt(M[0][c] ** 2 + M[1][c] ** 2 + M[2][c] ** 2) for c in range(3))
    return s if s > 1e-300 else 1.0


def mat_translate(tx, ty, tz):
    return ((1.0, 0.0, 0.0, tx), (0.0, 1.0, 0.0, ty), (0.0, 0.0, 1.0, tz))


def mat_scale(sx, sy, sz):
    return ((sx, 0.0, 0.0, 0.0), (0.0, sy, 0.0, 0.0), (0.0, 0.0, sz, 0.0))


def mat_rotz(a):
    c = math.cos(a)
    s = math.sin(a)
    return ((c, -s, 0.0, 0.0), (s, c, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0))


def ocs_from_normal(nx, ny, nz):
    """DXF 'arbitrary axis algorithm': OCS -> WCS matrix (None = identity)."""
    l = math.sqrt(nx * nx + ny * ny + nz * nz)
    if l < 1e-12:
        return None
    nx /= l
    ny /= l
    nz /= l
    if abs(nx) < 1e-12 and abs(ny) < 1e-12 and nz > 0:
        return None
    if abs(nx) < 1.0 / 64.0 and abs(ny) < 1.0 / 64.0:
        ax, ay, az = nz, 0.0, -nx          # (0,1,0) x N
    else:
        ax, ay, az = -ny, nx, 0.0          # (0,0,1) x N
    l = math.sqrt(ax * ax + ay * ay + az * az)
    ax /= l
    ay /= l
    az /= l
    bx = ny * az - nz * ay                 # N x Ax
    by = nz * ax - nx * az
    bz = nx * ay - ny * ax
    l = math.sqrt(bx * bx + by * by + bz * bz)
    bx /= l
    by /= l
    bz /= l
    return ((ax, bx, nx, 0.0), (ay, by, ny, 0.0), (az, bz, nz, 0.0))


def ocs_matrix(d):
    return ocs_from_normal(_f(d.get(210), 0.0), _f(d.get(220), 0.0), _f(d.get(230), 1.0))


def _arc_steps(r, sweep_abs, tol):
    if r <= 0:
        return 1
    if tol >= r:
        step = math.pi / 4
    else:
        step = 2.0 * math.acos(1.0 - tol / r)
    step = min(step, math.pi / 8)
    return max(1, int(math.ceil(sweep_abs / step - 1e-9)))


def arc_points(cx, cy, r, a0, sweep, tol):
    """Points of a circular arc (start + sweep, signed), start and end included."""
    n = _arc_steps(r, abs(sweep), tol)
    return [(cx + r * math.cos(a0 + sweep * k / n), cy + r * math.sin(a0 + sweep * k / n))
            for k in range(n + 1)]


def bulge_center(x1, y1, x2, y2, b):
    """Center, radius and signed sweep of a bulge segment."""
    dx = x2 - x1
    dy = y2 - y1
    c = math.hypot(dx, dy)
    theta = 4.0 * math.atan(b)
    r = c / (2.0 * abs(math.sin(theta / 2.0)))
    nx = -dy / c
    ny = dx / c
    off = r * math.cos(theta / 2.0) * (1.0 if b > 0 else -1.0)
    return (x1 + x2) / 2.0 + nx * off, (y1 + y2) / 2.0 + ny * off, r, theta


def bulge_points(x1, y1, x2, y2, b, tol):
    """Intermediate points of a bulge segment (start excluded, end included)."""
    if abs(b) < 1e-12 or math.hypot(x2 - x1, y2 - y1) < 1e-14:
        return [(x2, y2)]
    cx, cy, r, theta = bulge_center(x1, y1, x2, y2, b)
    a0 = math.atan2(y1 - cy, x1 - cx)
    pts = arc_points(cx, cy, r, a0, theta, tol)
    pts[-1] = (x2, y2)
    return pts[1:]


def _dist_pt_seg3(p, a, b):
    abx = b[0] - a[0]
    aby = b[1] - a[1]
    abz = b[2] - a[2]
    apx = p[0] - a[0]
    apy = p[1] - a[1]
    apz = p[2] - a[2]
    L2 = abx * abx + aby * aby + abz * abz
    t = 0.0 if L2 <= 0 else max(0.0, min(1.0, (apx * abx + apy * aby + apz * abz) / L2))
    dx = apx - t * abx
    dy = apy - t * aby
    dz = apz - t * abz
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def adaptive_sample(f, ts, tol, max_depth=14):
    """Sample a parametric curve so that the chord error stays below tol."""
    pa = f(ts[0])
    pts = [pa]
    for k in range(len(ts) - 1):
        pb = f(ts[k + 1])
        stack = [(ts[k], ts[k + 1], pa, pb, 0)]
        while stack:
            a, b, qa, qb, d = stack.pop()
            m = 0.5 * (a + b)
            qm = f(m)
            if d < max_depth and _dist_pt_seg3(qm, qa, qb) > tol:
                stack.append((m, b, qm, qb, d + 1))
                stack.append((a, m, qa, qm, d + 1))
            else:
                pts.append(qb)
        pa = pb
    return pts


def nurbs_points(p, U, ctrl, w, tol):
    """Evaluate a (rational) B-spline with De Boor and sample it adaptively."""
    n = len(ctrl)
    hom = [(c[0] * wi, c[1] * wi, c[2] * wi, wi) for c, wi in zip(ctrl, w)]
    lo, hi = U[p], U[n]
    if not hi > lo:
        return [tuple(c) for c in ctrl]
    last = n - 1
    while last > p and U[last] >= U[n]:
        last -= 1

    def span(u):
        if u >= U[n]:
            return last
        k = bisect.bisect_right(U, u) - 1
        if k < p:
            k = p
        if k > last:
            k = last
        return k

    def f(u):
        k = span(u)
        d = [hom[j + k - p] for j in range(p + 1)]
        for r in range(1, p + 1):
            for j in range(p, r - 1, -1):
                i = j + k - p
                den = U[i + p - r + 1] - U[i]
                a = (u - U[i]) / den if den else 0.0
                d0 = d[j - 1]
                d1 = d[j]
                d[j] = (d0[0] + a * (d1[0] - d0[0]), d0[1] + a * (d1[1] - d0[1]),
                        d0[2] + a * (d1[2] - d0[2]), d0[3] + a * (d1[3] - d0[3]))
        x, y, z, ww = d[p]
        if ww == 0:
            ww = 1e-300
        return (x / ww, y / ww, z / ww)

    ks = sorted(set(u for u in U[p:n + 1] if lo <= u <= hi))
    ts = []
    for a, b in zip(ks, ks[1:]):
        for s in range(4):
            ts.append(a + (b - a) * s / 4.0)
    ts.append(ks[-1])
    return adaptive_sample(f, ts, tol)


def fit_spline_points(P, tol, t_start=None, t_end=None):
    """SPLINE defined only by fit points: cubic interpolation with chord-length
    parametrization and natural ends (or the given end tangents): the usual CAD
    convention for splines defined by fit points."""
    pts = [tuple(p) for p in P]
    pts = [p for k, p in enumerate(pts) if k == 0 or math.dist(p, pts[k - 1]) > 1e-12]
    n = len(pts) - 1
    if n < 1:
        return pts
    if n == 1 and t_start is None and t_end is None:
        return pts
    t = [0.0]
    for k in range(1, n + 1):
        t.append(t[-1] + math.dist(pts[k], pts[k - 1]))
    h = [t[k + 1] - t[k] for k in range(n)]

    def unit(v):
        if v is None:
            return None
        L = math.sqrt(sum(c * c for c in v))
        return tuple(c / L for c in v) if L > 1e-12 else None

    ds, de = unit(t_start), unit(t_end)
    Ms = []
    for c in range(3):
        y = [p[c] for p in pts]
        a = [0.0] * (n + 1)
        b = [1.0] * (n + 1)
        cc = [0.0] * (n + 1)
        r = [0.0] * (n + 1)
        if ds is not None:
            b[0], cc[0] = 2 * h[0], h[0]
            r[0] = 6 * ((y[1] - y[0]) / h[0] - ds[c])
        for i in range(1, n):
            a[i], b[i], cc[i] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
            r[i] = 6 * ((y[i + 1] - y[i]) / h[i] - (y[i] - y[i - 1]) / h[i - 1])
        if de is not None:
            a[n], b[n] = h[n - 1], 2 * h[n - 1]
            r[n] = 6 * (de[c] - (y[n] - y[n - 1]) / h[n - 1])
        for i in range(1, n + 1):          # Thomas algorithm
            w = a[i] / b[i - 1]
            b[i] -= w * cc[i - 1]
            r[i] -= w * r[i - 1]
        M = [0.0] * (n + 1)
        M[n] = r[n] / b[n]
        for i in range(n - 1, -1, -1):
            M[i] = (r[i] - cc[i] * M[i + 1]) / b[i]
        Ms.append(M)
    out = [pts[0]]
    for i in range(n):
        hi = h[i]

        def f(u, i=i, hi=hi):
            A = t[i + 1] - u
            B = u - t[i]
            return tuple(Ms[c][i] * A ** 3 / (6 * hi) + Ms[c][i + 1] * B ** 3 / (6 * hi)
                         + (pts[i][c] / hi - Ms[c][i] * hi / 6) * A
                         + (pts[i + 1][c] / hi - Ms[c][i + 1] * hi / 6) * B for c in range(3))

        seg = adaptive_sample(f, [t[i] + hi * s / 4.0 for s in range(5)], tol)
        seg[-1] = pts[i + 1]
        out.extend(seg[1:])
    return out


class Geometry:
    """Extraction result (2D)."""

    def __init__(self):
        self.pieces = []        # (layer, [(x, y), ...], closed)
        self.points = []        # (layer, x, y)
        self.counts = {}        # entity type -> n
        self.ignored = {}       # entity type -> n
        self.layer_counts = {}  # layer -> n primitives
        self.plane = "XY"
        self.precision = 0.0
        self.warnings = []
        self.bbox = (0.0, 0.0, 1.0, 1.0)

    @property
    def diag(self):
        x0, y0, x1, y1 = self.bbox
        return math.hypot(x1 - x0, y1 - y0) or 1.0


class _Extractor:
    MAX_DEPTH = 16
    MAX_INSERTS = 20000

    def __init__(self, doc, tol):
        self.doc = doc
        self.tol = tol
        self.pieces = []
        self.points = []
        self.counts = defaultdict(int)
        self.ignored = defaultdict(int)
        self.layer_counts = defaultdict(int)
        self.warnings = []
        self.n_inserts = 0

    def warn(self, msg):
        if msg not in self.warnings:
            self.warnings.append(msg)

    def run(self):
        for e in self.doc.entities:
            if _i(_first(e.tags, 67, 0)) == 1:
                self.ignored["(paper space)"] += 1
                continue
            self.emit(e, IDENTITY, None, 0)

    def emit(self, e, M, inh_layer, depth):
        handler = getattr(self, "_e_" + e.type, None)
        if handler is None:
            self.ignored[e.type] += 1
            return
        d = _td(e.tags)
        layer = d.get(8, "0")
        if inh_layer is not None and layer == "0":
            layer = inh_layer
        tol = self.tol if M is IDENTITY else self.tol / mat_scale_factor(M)
        self.counts[e.type] += 1
        handler(e, d, M, layer, tol, depth)

    def add_piece(self, layer, pts3, closed, M):
        if M is not IDENTITY:
            pts3 = [mat_apply(M, *p) for p in pts3]
        if len(pts3) >= 2:
            self.pieces.append((layer, pts3, closed))
            self.layer_counts[layer] += 1

    # --- entities -----------------------------------------------------------

    def _e_LINE(self, e, d, M, layer, tol, depth):
        p1 = (_f(d.get(10)), _f(d.get(20)), _f(d.get(30)))
        p2 = (_f(d.get(11)), _f(d.get(21)), _f(d.get(31)))
        if p1 != p2:
            self.add_piece(layer, [p1, p2], False, M)

    def _e_POINT(self, e, d, M, layer, tol, depth):
        p = mat_apply(M, _f(d.get(10)), _f(d.get(20)), _f(d.get(30)))
        self.points.append((layer, p))
        self.layer_counts[layer] += 1

    def _bulge_poly(self, layer, verts, closed, z, M, tol):
        n = len(verts)
        if n < 2:
            return
        pts = [(verts[0][0], verts[0][1])]
        segs = n if closed else n - 1
        for k in range(segs):
            x1, y1, b = verts[k][0], verts[k][1], verts[k][2]
            q = verts[(k + 1) % n]
            if b:
                pts.extend(bulge_points(x1, y1, q[0], q[1], b, tol))
            else:
                pts.append((q[0], q[1]))
        if closed:
            pts.pop()
        self.add_piece(layer, [(x, y, z) for x, y in pts], closed, M)

    def _e_LWPOLYLINE(self, e, d, M, layer, tol, depth):
        verts = []
        cur = None
        for c, v in e.tags:
            if c == 10:
                cur = [_f(v), 0.0, 0.0]
                verts.append(cur)
            elif c == 20 and cur is not None:
                cur[1] = _f(v)
            elif c == 42 and cur is not None:
                cur[2] = _f(v)
        closed = bool(_i(d.get(70, 0)) & 1)
        O = ocs_matrix(d)
        self._bulge_poly(layer, verts, closed, _f(d.get(38)), M if O is None else mat_mul(M, O), tol)

    def _e_POLYLINE(self, e, d, M, layer, tol, depth):
        flags = _i(d.get(70, 0))
        if flags & (16 | 64):
            self.counts["POLYLINE"] -= 1
            self.ignored["POLYLINE mesh/polyface"] += 1
            return
        closed = bool(flags & 1)
        verts = []
        for vt in e.vertices or []:
            vd = _td(vt)
            if _i(vd.get(70, 0)) & 16:      # spline frame control point
                continue
            verts.append([_f(vd.get(10)), _f(vd.get(20)), _f(vd.get(42)), _f(vd.get(30))])
        if flags & 8:                        # 3D polyline (WCS, no bulges)
            pts3 = [(v[0], v[1], v[3]) for v in verts]
            self.add_piece(layer, pts3, closed and len(pts3) > 2, M)
        else:
            O = ocs_matrix(d)
            self._bulge_poly(layer, verts, closed, _f(d.get(30)),
                             M if O is None else mat_mul(M, O), tol)

    def _e_CIRCLE(self, e, d, M, layer, tol, depth):
        r = _f(d.get(40))
        if r <= 0:
            return
        cx, cy, cz = _f(d.get(10)), _f(d.get(20)), _f(d.get(30))
        pts = arc_points(cx, cy, r, 0.0, TWO_PI, tol)
        pts.pop()
        O = ocs_matrix(d)
        self.add_piece(layer, [(x, y, cz) for x, y in pts], True, M if O is None else mat_mul(M, O))

    def _e_ARC(self, e, d, M, layer, tol, depth):
        r = _f(d.get(40))
        if r <= 0:
            return
        cx, cy, cz = _f(d.get(10)), _f(d.get(20)), _f(d.get(30))
        a0 = math.radians(_f(d.get(50)))
        a1 = math.radians(_f(d.get(51), 360.0))
        sweep = (a1 - a0) % TWO_PI
        full = sweep < 1e-12
        if full:
            sweep = TWO_PI
        pts = arc_points(cx, cy, r, a0, sweep, tol)
        if full:
            pts.pop()
        O = ocs_matrix(d)
        self.add_piece(layer, [(x, y, cz) for x, y in pts], full, M if O is None else mat_mul(M, O))

    def _e_ELLIPSE(self, e, d, M, layer, tol, depth):
        c = (_f(d.get(10)), _f(d.get(20)), _f(d.get(30)))
        mj = (_f(d.get(11)), _f(d.get(21)), _f(d.get(31)))
        ratio = _f(d.get(40), 1.0)
        t0 = _f(d.get(41), 0.0)
        t1 = _f(d.get(42), TWO_PI)
        nx, ny, nz = _f(d.get(210), 0.0), _f(d.get(220), 0.0), _f(d.get(230), 1.0)
        ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
        nx, ny, nz = nx / ln, ny / ln, nz / ln
        mn = (ratio * (ny * mj[2] - nz * mj[1]), ratio * (nz * mj[0] - nx * mj[2]),
              ratio * (nx * mj[1] - ny * mj[0]))
        if math.hypot(*mj) <= 0:
            return
        while t1 <= t0:
            t1 += TWO_PI
        full = abs((t1 - t0) - TWO_PI) < 1e-9

        def f(t):
            ct = math.cos(t)
            st = math.sin(t)
            return (c[0] + ct * mj[0] + st * mn[0], c[1] + ct * mj[1] + st * mn[1],
                    c[2] + ct * mj[2] + st * mn[2])

        n0 = max(8, int(math.ceil(32 * (t1 - t0) / TWO_PI)))
        pts = adaptive_sample(f, [t0 + (t1 - t0) * k / n0 for k in range(n0 + 1)], tol)
        if full:
            pts.pop()
        self.add_piece(layer, pts, full, M)

    def _e_SPLINE(self, e, d, M, layer, tol, depth):
        flags = degree = 0
        knots, weights, ctrl, fit = [], [], [], []
        cur = curf = None
        ts = [None, None, None]
        te = [None, None, None]
        for c, v in e.tags:
            if c in (12, 22, 32):
                ts[(c - 12) // 10] = _f(v)
            elif c in (13, 23, 33):
                te[(c - 13) // 10] = _f(v)
            elif c == 70:
                flags = _i(v)
            elif c == 71:
                degree = _i(v, 3)
            elif c == 40:
                knots.append(_f(v))
            elif c == 41:
                weights.append(_f(v, 1.0))
            elif c == 10:
                cur = [_f(v), 0.0, 0.0]
                ctrl.append(cur)
            elif c == 20 and cur is not None:
                cur[1] = _f(v)
            elif c == 30 and cur is not None:
                cur[2] = _f(v)
            elif c == 11:
                curf = [_f(v), 0.0, 0.0]
                fit.append(curf)
            elif c == 21 and curf is not None:
                curf[1] = _f(v)
            elif c == 31 and curf is not None:
                curf[2] = _f(v)
        n = len(ctrl)
        pts = None
        if n >= 2 and 1 <= degree < n and len(knots) == n + degree + 1:
            w = weights if len(weights) == n else [1.0] * n
            pts = nurbs_points(degree, knots, ctrl, w, tol)
        elif len(fit) >= 2:
            tan_s = tuple(x or 0.0 for x in ts) if ts[0] is not None or ts[1] is not None else None
            tan_e = tuple(x or 0.0 for x in te) if te[0] is not None or te[1] is not None else None
            pts = fit_spline_points(fit, tol, tan_s, tan_e)
        elif n >= 2:
            pts = [tuple(p) for p in ctrl]
            self.warn("SPLINE with invalid knots: control polygon used instead.")
        if not pts or len(pts) < 2:
            return
        closed = False
        if len(pts) > 2 and math.dist(pts[0], pts[-1]) <= max(tol * 10, 1e-12):
            pts.pop()
            closed = True
        elif flags & 1 and len(pts) > 2:
            closed = True
        self.add_piece(layer, pts, closed, M)

    def _e_INSERT(self, e, d, M, layer, tol, depth):
        name = d.get(2, "")
        blk = self.doc.blocks.get(name)
        if blk is None:
            self.warn(f"Block '{name}' not found.")
            return
        if blk["flags"] & 4:
            return
        if depth >= self.MAX_DEPTH:
            self.warn("Block nesting too deep: ignored.")
            return
        ix, iy, iz = _f(d.get(10)), _f(d.get(20)), _f(d.get(30))
        sx, sy, sz = _f(d.get(41), 1.0), _f(d.get(42), 1.0), _f(d.get(43), 1.0)
        rot = math.radians(_f(d.get(50)))
        ncol = max(1, _i(d.get(70), 1))
        nrow = max(1, _i(d.get(71), 1))
        dc, dr = _f(d.get(44)), _f(d.get(45))
        O = ocs_matrix(d)
        bx, by, bz = blk["base"]
        ST = mat_mul(mat_scale(sx, sy, sz), mat_translate(-bx, -by, -bz))
        R = mat_rotz(rot)
        for r in range(nrow):
            for c in range(ncol):
                self.n_inserts += 1
                if self.n_inserts > self.MAX_INSERTS:
                    self.warn("Too many block instances: some were skipped.")
                    return
                L = mat_mul(mat_translate(ix, iy, iz),
                            mat_mul(R, mat_mul(mat_translate(c * dc, r * dr, 0.0), ST)))
                if O is not None:
                    L = mat_mul(O, L)
                MM = mat_mul(M, L)
                for sub in blk["entities"]:
                    if sub.type in ("ATTDEF", "BLOCK"):
                        continue
                    self.emit(sub, MM, layer, depth + 1)


def _auto_precision(doc):
    """Chord precision used to discretize arcs/splines (1e-5 of drawing size)."""
    xs, ys = [], []

    def scan(ents):
        for e in ents:
            for c, v in e.tags:
                if c in (10, 11):
                    xs.append(_f(v))
                elif c in (20, 21):
                    ys.append(_f(v))
            for vt in e.vertices or ():
                for c, v in vt:
                    if c == 10:
                        xs.append(_f(v))
                    elif c == 20:
                        ys.append(_f(v))

    scan(doc.entities)
    if len(xs) < 2 or (max(xs) - min(xs) + max(ys or [0]) - min(ys or [0])) <= 0:
        for b in doc.blocks.values():
            scan(b["entities"])
    if len(xs) < 2 or not ys:
        return 1e-4
    diag = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    return max(diag * 1e-5, 1e-9) if diag > 0 else 1e-4


def extract_geometry(doc, plane="auto", precision=None):
    """DXF entities -> Geometry (2D pieces + points projected on a plane)."""
    if not precision or precision <= 0:
        precision = _auto_precision(doc)
    ex = _Extractor(doc, precision)
    ex.run()
    g = Geometry()
    g.precision = precision
    g.counts = {k: v for k, v in ex.counts.items() if v > 0}
    g.ignored = dict(ex.ignored)
    g.layer_counts = dict(ex.layer_counts)
    g.warnings = ex.warnings
    allp = [p for _, pts, _ in ex.pieces for p in pts] + [p for _, p in ex.points]
    pick = (plane or "auto").upper()
    if allp:
        rx = max(p[0] for p in allp) - min(p[0] for p in allp)
        ry = max(p[1] for p in allp) - min(p[1] for p in allp)
        rz = max(p[2] for p in allp) - min(p[2] for p in allp)
        big = max(rx, ry, rz, 1e-12)
        if pick == "AUTO":
            ranges = [(rz, "XY"), (ry, "XZ"), (rx, "YZ")]
            small, cand = min(ranges, key=lambda t: t[0])
            if rz <= 1e-7 * big:
                pick = "XY"
            elif small <= 1e-7 * big:
                pick = cand
            else:
                pick = "XY"
                g.warnings.append("The geometry is not planar: projected onto the XY plane.")
        elif pick == "XY" and rz > 1e-7 * big:
            g.warnings.append("Z coordinates are not constant: projected onto the XY plane.")
    if pick not in ("XY", "XZ", "YZ"):
        pick = "XY"
    g.plane = pick
    ia, ib = {"XY": (0, 1), "XZ": (0, 2), "YZ": (1, 2)}[pick]
    for layer, pts, closed in ex.pieces:
        p2 = clean_points([(p[ia], p[ib]) for p in pts], closed)
        if len(p2) >= 2:
            g.pieces.append((layer, p2, closed and len(p2) >= 3))
    g.points = [(layer, p[ia], p[ib]) for layer, p in ex.points]
    xy = [q for _, pts, _ in g.pieces for q in pts] + [(x, y) for _, x, y in g.points]
    if xy:
        g.bbox = bbox_of(xy)
    return g


# =============================================================================
#  3. Joining pieces whose endpoints are closer than x
# =============================================================================

class JoinOptions:
    def __init__(self, tol=0.01, same_layer=True, remove_duplicates=True, smart_junctions=True,
                 link_points=True, points_mode="near", min_fragment=0.0, layers=None):
        self.tol = tol
        self.same_layer = same_layer
        self.remove_duplicates = remove_duplicates
        self.smart_junctions = smart_junctions
        self.link_points = link_points
        self.points_mode = points_mode          # "near" | "file"
        self.min_fragment = min_fragment
        self.layers = layers                    # None = all, or a set of names


class JoinResult:
    def __init__(self):
        self.chains = []      # (layer, [(x, y)], closed)
        self.open_ends = []   # [(x, y)]
        self.open_refs = []   # [(chain index, 0 = start / 1 = end)] parallel to open_ends
        self.dropped = []     # chains deleted by hand (see drop_chains), same format as chains
        self.stats = {}

    def _index_open_ends(self):
        self.open_ends, self.open_refs = [], []
        for ci, (L, p, c) in enumerate(self.chains):
            if not c:
                self.open_ends += [p[0], p[-1]]
                self.open_refs += [(ci, 0), (ci, 1)]
        st = self.stats
        st["chains"] = len(self.chains)
        st["closed"] = sum(1 for c in self.chains if c[2])
        st["open"] = st["chains"] - st["closed"]
        st["open_ends"] = len(self.open_ends)
        st["vertices"] = sum(len(c[1]) for c in self.chains)


class _UF:
    def __init__(self, n):
        self.p = list(range(n))

    def find(self, a):
        p = self.p
        while p[a] != a:
            p[a] = p[p[a]]
            a = p[a]
        return a

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


def _dist_pt_poly2(px, py, pts):
    best = INF
    for k in range(len(pts) - 1):
        ax, ay = pts[k]
        bx, by = pts[k + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        qx, qy = ax + t * dx - px, ay + t * dy - py
        d2 = qx * qx + qy * qy
        if d2 < best:
            best = d2
    return best


def _same_path(a, b, tol):
    """True if polylines a and b coincide within tol (sampled, both directions)."""
    if len(a) > 4000 or len(b) > 4000:
        return False
    t2 = tol * tol
    for P, Q in ((a, b), (b, a)):
        n = len(P)
        idx = range(n) if n <= 24 else sorted(set(int(round(k * (n - 1) / 23)) for k in range(24)))
        for k in idx:
            if _dist_pt_poly2(P[k][0], P[k][1], Q) > t2:
                return False
        if n >= 2:  # also mid points of segments
            for k in list(idx)[:-1]:
                k2 = min(k + 1, n - 1)
                mx = 0.5 * (P[k][0] + P[k2][0])
                my = 0.5 * (P[k][1] + P[k2][1])
                if _dist_pt_poly2(mx, my, Q) > t2:
                    return False
    return True


def _end_dir(pts, end, nx, ny, tol):
    seq = pts if end == 0 else pts[::-1]
    lim = 2.0 * tol
    q = seq[-1]
    for p in seq[1:]:
        if math.hypot(p[0] - nx, p[1] - ny) > lim:
            q = p
            break
    dx, dy = q[0] - nx, q[1] - ny
    L = math.hypot(dx, dy)
    return (dx / L, dy / L) if L > 0 else (0.0, 0.0)


def _link_points(P, tol, mode):
    """Chain POINT entities (list of (x, y, layer)) into polylines."""
    n = len(P)
    if n == 0:
        return []
    tol2 = tol * tol
    chains = []
    if mode == "file":
        cur = [0]
        for i in range(1, n):
            if (P[i][0] - P[i - 1][0]) ** 2 + (P[i][1] - P[i - 1][1]) ** 2 <= tol2:
                cur.append(i)
            else:
                chains.append(cur)
                cur = [i]
        chains.append(cur)
    else:
        inv = 1.0 / tol
        grid = defaultdict(set)
        keys = []
        for i, p in enumerate(P):
            k = (math.floor(p[0] * inv), math.floor(p[1] * inv))
            keys.append(k)
            grid[k].add(i)
        alive = [True] * n

        def take(i):
            alive[i] = False
            grid[keys[i]].discard(i)

        def nearest(i, dirv):
            x, y = P[i][0], P[i][1]
            gx, gy = keys[i]
            best, bs = -1, INF
            for ax in (gx - 1, gx, gx + 1):
                for ay in (gy - 1, gy, gy + 1):
                    cell = grid.get((ax, ay))
                    if not cell:
                        continue
                    for j in cell:
                        dx = P[j][0] - x
                        dy = P[j][1] - y
                        d2 = dx * dx + dy * dy
                        if d2 > tol2:
                            continue
                        dd = math.sqrt(d2)
                        if dirv is not None and dd > 0:
                            cosv = (dx * dirv[0] + dy * dirv[1]) / dd
                            sc = dd * (1.0 + 0.5 * (1.0 - cosv))
                        else:
                            sc = dd
                        if sc < bs or (sc == bs and j < best):
                            bs, best = sc, j
            return best

        def unit(a, b):
            dx, dy = P[b][0] - P[a][0], P[b][1] - P[a][1]
            L = math.hypot(dx, dy)
            return (dx / L, dy / L) if L > 0 else None

        for s in range(n):
            if not alive[s]:
                continue
            take(s)
            fwd = [s]
            cur, dv = s, None
            while True:
                j = nearest(cur, dv)
                if j < 0:
                    break
                take(j)
                dv = unit(cur, j)
                fwd.append(j)
                cur = j
            bwd = []
            cur = s
            dv = unit(fwd[1], s) if len(fwd) > 1 else None
            while True:
                j = nearest(cur, dv)
                if j < 0:
                    break
                take(j)
                dv = unit(cur, j)
                bwd.append(j)
                cur = j
            chains.append(bwd[::-1] + fwd)
    out = []
    for idx in chains:
        pts = [(P[k][0], P[k][1]) for k in idx]
        closed = len(pts) >= 3 and (pts[0][0] - pts[-1][0]) ** 2 + (pts[0][1] - pts[-1][1]) ** 2 <= tol2
        out.append((pts, closed, P[idx[0]][2]))
    return out


def _safe_gap(lengths):
    """Largest gap x that leaves the pieces intact. Endpoints closer than x are
    merged, so an x above the length of the shortest pieces would collapse
    them; stay at half the 5th percentile of the open pieces' lengths."""
    lens = sorted(v for v in lengths if v > 0)
    return 0.5 * lens[len(lens) // 20] if lens else INF


def join_geometry(geom, opt):
    """Join pieces/points into chains. Returns JoinResult."""
    tol = max(float(opt.tol), 1e-12)
    tol2 = tol * tol
    sel = opt.layers
    res = JoinResult()
    st = {"pieces": 0, "points": 0, "isolated_points": 0, "duplicates": 0, "degenerate": 0,
          "junctions": 0, "gaps_closed": 0, "max_snap": 0.0, "fragments_removed": 0}
    pieces = []
    for L, p, closed in geom.pieces:
        if sel is None or L in sel:
            pieces.append((L, p, closed))
    st["pieces"] = len(pieces)

    # --- POINT entities -> chains
    if opt.link_points:
        groups = defaultdict(list)
        for L, x, y in geom.points:
            if sel is None or L in sel:
                groups[L if opt.same_layer else ""].append((x, y, L))
        for key, P in groups.items():
            st["points"] += len(P)
            for pts, closed, L in _link_points(P, tol, opt.points_mode):
                pts = clean_points(pts, closed)
                if len(pts) >= 2:
                    pieces.append((L, pts, closed and len(pts) >= 3))
                else:
                    st["isolated_points"] += 1

    closed_chains = [(L, p, True) for L, p, c in pieces if c]
    op = [(L, p) for L, p, c in pieces if not c]
    m = len(op)
    st["safe_x"] = _safe_gap(poly_length(p) for L, p in op)

    # --- endpoint clustering (grid + union-find)
    ex = [0.0] * (2 * m)
    ey = [0.0] * (2 * m)
    for i, (L, p) in enumerate(op):
        ex[2 * i], ey[2 * i] = p[0]
        ex[2 * i + 1], ey[2 * i + 1] = p[-1]
    uf = _UF(2 * m)
    inv = 1.0 / tol
    grid = defaultdict(list)
    for k in range(2 * m):
        lk = op[k >> 1][0] if opt.same_layer else ""
        grid[(lk, math.floor(ex[k] * inv), math.floor(ey[k] * inv))].append(k)
    for (lk, gx, gy), items in grid.items():
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                other = grid.get((lk, gx + dx, gy + dy))
                if not other:
                    continue
                for a in items:
                    xa, ya = ex[a], ey[a]
                    for b in other:
                        if b > a:
                            ddx = ex[b] - xa
                            ddy = ey[b] - ya
                            if ddx * ddx + ddy * ddy <= tol2:
                                uf.union(a, b)
    node_of = [0] * (2 * m)
    nodes = {}
    for k in range(2 * m):
        r = uf.find(k)
        if r not in nodes:
            nodes[r] = len(nodes)
        node_of[k] = nodes[r]
    nn = len(nodes)
    sx = [0.0] * nn
    sy = [0.0] * nn
    cnt = [0] * nn
    for k in range(2 * m):
        q = node_of[k]
        sx[q] += ex[k]
        sy[q] += ey[k]
        cnt[q] += 1
    npos = [(sx[q] / cnt[q], sy[q] / cnt[q]) for q in range(nn)]
    for k in range(2 * m):
        x, y = npos[node_of[k]]
        dsn = math.hypot(ex[k] - x, ey[k] - y)
        if dsn > st["max_snap"]:
            st["max_snap"] = dsn
    # gaps actually closed (endpoints joined that were not exactly coincident)
    exact = defaultdict(set)
    for k in range(2 * m):
        exact[node_of[k]].add((ex[k], ey[k]))
    st["gaps_closed"] = sum(1 for q, s in exact.items() if len(s) > 1)

    removed = [False] * m
    # degenerate: both ends on the same node and very short
    for i, (L, p) in enumerate(op):
        if node_of[2 * i] == node_of[2 * i + 1] and poly_length(p) <= 2.0 * tol:
            removed[i] = True
            st["degenerate"] += 1

    # duplicates: same node pair + same path
    if opt.remove_duplicates:
        bypair = defaultdict(list)
        for i, (L, p) in enumerate(op):
            if removed[i]:
                continue
            a, b = node_of[2 * i], node_of[2 * i + 1]
            bypair[(L if opt.same_layer else "", min(a, b), max(a, b))].append(i)
        for key, lst in bypair.items():
            if len(lst) < 2:
                continue
            kept = []
            for i in lst:
                pi = op[i][1]
                dup = False
                for j in kept:
                    pj = op[j][1]
                    if _same_path(pi, pj, tol):
                        dup = True
                        break
                if dup:
                    removed[i] = True
                    st["duplicates"] += 1
                else:
                    kept.append(i)

    # --- pairing at nodes
    node_ends = defaultdict(list)
    for k in range(2 * m):
        if not removed[k >> 1]:
            node_ends[node_of[k]].append(k)
    partner = [-1] * (2 * m)
    for q, ends in node_ends.items():
        if len(ends) == 2:
            a, b = ends
            partner[a] = b
            partner[b] = a
        elif len(ends) > 2:
            st["junctions"] += 1
            if opt.smart_junctions:
                nx, ny = npos[q]
                dirs = {k: _end_dir(op[k >> 1][1], k & 1, nx, ny, tol) for k in ends}
                pairs = []
                for ii in range(len(ends)):
                    for jj in range(ii + 1, len(ends)):
                        a, b = ends[ii], ends[jj]
                        if (a >> 1) == (b >> 1) and len(ends) > 2:
                            sc = 2.0  # avoid closing a piece on itself at a junction
                        else:
                            sc = dirs[a][0] * dirs[b][0] + dirs[a][1] * dirs[b][1]
                        pairs.append((sc, a, b))
                pairs.sort()
                used = set()
                for sc, a, b in pairs:
                    if a in used or b in used:
                        continue
                    partner[a] = b
                    partner[b] = a
                    used.add(a)
                    used.add(b)

    # --- traversal
    visited = [False] * m

    def walk(k):
        out = []
        layer = op[k >> 1][0]
        while True:
            i = k >> 1
            if visited[i]:
                break
            visited[i] = True
            p = op[i][1]
            seq = list(p) if (k & 1) == 0 else p[::-1]
            seq[0] = npos[node_of[k]]
            seq[-1] = npos[node_of[k ^ 1]]
            if out:
                out.extend(seq[1:])
            else:
                out.extend(seq)
            nk = partner[k ^ 1]
            if nk < 0:
                break
            k = nk
        return layer, out

    chains = []
    for k in range(2 * m):
        i = k >> 1
        if removed[i] or visited[i] or partner[k] >= 0:
            continue
        L, pts = walk(k)
        pts = clean_points(pts, False)
        if len(pts) >= 2:
            chains.append((L, pts, False))
    for i in range(m):
        if removed[i] or visited[i]:
            continue
        L, pts = walk(2 * i)
        pts = clean_points(pts, True)
        if len(pts) >= 3:
            chains.append((L, pts, True))
        elif len(pts) == 2:
            chains.append((L, pts, False))
    for L, p, c in closed_chains:
        chains.append((L, p, True))

    if opt.min_fragment and opt.min_fragment > 0:
        kept = []
        for ch in chains:
            if poly_length(ch[1], ch[2]) < opt.min_fragment:
                st["fragments_removed"] += 1
            else:
                kept.append(ch)
        chains = kept

    res.chains = chains
    st["tol"] = tol
    st["same_layer"] = opt.same_layer
    res.stats = st
    res._index_open_ends()
    return res


def drop_chains(joined, removed, tol):
    """A copy of a join result without the polylines deleted by hand.

    removed: [(points, closed)], the polylines as they were when the user
    deleted them. A chain is dropped when every one of its points lies within
    tol of them: so a deletion survives a new tolerance, a new gap x or a finer
    curve sampling, while an outline that only touches a deleted piece is kept
    whole. Returns `joined` itself when nothing is dropped."""
    removed = [(list(p), c) for p, c in removed if p]
    if not removed or not joined.chains:
        return joined
    tol = max(float(tol), 1e-12)
    x0, y0, x1, y1 = bbox_of([q for p, _ in removed for q in p])
    grid = _SegGrid(max(2.0 * tol, math.hypot(x1 - x0, y1 - y0) / 256.0))
    segs = []
    for p, closed in removed:
        P = p + [p[0]] if closed and len(p) > 2 else (p if len(p) > 1 else p * 2)
        for (ax, ay), (bx, by) in zip(P, P[1:]):
            grid.add(len(segs), ax, ay, bx, by)
            segs.append((ax, ay, bx - ax, by - ay))

    def near(x, y):
        if x < x0 - tol or x > x1 + tol or y < y0 - tol or y > y1 + tol:
            return False
        for sid in grid.query(x, y, tol):
            ax, ay, dx, dy = segs[sid]
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            if math.hypot(ax + t * dx - x, ay + t * dy - y) <= tol:
                return True
        return False

    keep, drop = [], []
    for ch in joined.chains:
        (drop if all(near(x, y) for x, y in ch[1]) else keep).append(ch)
    if not drop:
        return joined
    res = JoinResult()
    res.chains = keep
    res.dropped = list(joined.dropped) + drop
    res.stats = dict(joined.stats)
    res._index_open_ends()
    res.stats["deleted"] = len(res.dropped)
    return res


def suggest_join_tolerance(geom, layers=None):
    """Look at the endpoint-gap distribution and suggest a joining threshold x.
    Returns (x, explanation)."""
    diag = geom.diag
    eps = []
    for idx, (L, p, closed) in enumerate(geom.pieces):
        if closed or (layers is not None and L not in layers):
            continue
        eps.append((p[0][0], p[0][1], idx))
        eps.append((p[-1][0], p[-1][1], idx))
    n_piece_ends = len(eps)
    for L, x, y in geom.points:
        if layers is None or L in layers:
            eps.append((x, y, -1 - len(eps)))
    n = len(eps)
    tiny = diag * 1e-9
    fallback = max(diag * 1e-6, 1e-9)
    if n < 2:
        return fallback, "No free endpoints: minimum gap used."
    # endpoints that already coincide exactly with another piece need no search
    exact = defaultdict(set)
    for x, y, pid in eps:
        exact[(x, y)].add(pid)
    todo = [k for k, (x, y, pid) in enumerate(eps) if len(exact[(x, y)]) < 2]
    if not todo:
        return fallback, "All endpoints already meet exactly: minimum gap used."
    # multi-level grid nearest neighbour (fine -> coarse)
    levels = [diag * 10.0 ** e for e in range(-7, 0)]
    grids = {}

    def grid_for(cell):
        g = grids.get(cell)
        if g is None:
            g = defaultdict(list)
            inv = 1.0 / cell
            for k, (x, y, pid) in enumerate(eps):
                g[(math.floor(x * inv), math.floor(y * inv))].append(k)
            grids[cell] = g
        return g

    nnd = {}
    for k in todo:
        x, y, pid = eps[k]
        found = INF
        for cell in levels:
            g = grid_for(cell)
            gx, gy = math.floor(x / cell), math.floor(y / cell)
            best = INF
            for ax in (gx - 1, gx, gx + 1):
                for ay in (gy - 1, gy, gy + 1):
                    for j in g.get((ax, ay), ()):
                        if eps[j][2] == pid:
                            continue
                        d = math.hypot(eps[j][0] - x, eps[j][1] - y)
                        if d < best:
                            best = d
            found = min(found, best)
            if best <= cell:
                break
        nnd[k] = found
    if n - n_piece_ends > n_piece_ends:
        # mostly POINT entities: link with a margin over the typical spacing
        sp = sorted(d for k, d in nnd.items() if k >= n_piece_ends and tiny < d < INF)
        if not sp:
            return fallback, "Coincident points: minimum gap used."
        p90 = sp[min(len(sp) - 1, int(0.9 * len(sp)))]
        x = min(2.0 * p90, 0.05 * diag)
        return x, (f"Points: typical spacing {fmt_num(sp[len(sp) // 2])}, 90th percentile "
                   f"{fmt_num(p90)}. Suggested x = {fmt_num(x)}.")
    pos = sorted(d for d in nnd.values() if tiny < d < INF)
    n_exact = n - len(todo)
    safe = _safe_gap(poly_length(p) for L, p, closed in geom.pieces
                     if not closed and len(p) > 1 and (layers is None or L in layers))

    def capped(x, found):
        if x > safe:
            x = max(safe, fallback)
            return x, (f"{found} Suggested x = {fmt_num(x)}: a larger x would collapse the shortest pieces "
                       f"(it stays under half their length).")
        return x, f"{found} Suggested x = {fmt_num(x)}."

    if not pos or pos[0] > 0.01 * diag:
        return fallback, (f"No small gaps: {n_exact} endpoints already meet, "
                          f"{len(todo)} free endpoints are far apart.")
    best_ratio, cut = 0.0, None
    for i in range(len(pos) - 1):
        if pos[i] > 0.01 * diag:
            break
        r = pos[i + 1] / pos[i]
        if r > best_ratio:
            best_ratio, cut = r, i
    small = [d for d in pos if d <= 0.01 * diag]
    if cut is None or best_ratio < 3.0:
        x = min(small[-1] * 1.5, 0.01 * diag)
        return capped(x, f"{len(small)} endpoints with gaps up to {fmt_num(small[-1])} (no clear jump).")
    lo, hi = pos[cut], pos[cut + 1]
    x = min(lo * 2.0, math.sqrt(lo * hi))
    nclosed = sum(1 for d in pos if d <= x)
    return capped(x, f"{nclosed} endpoints with gaps ≤ {fmt_num(lo)}, next distance {fmt_num(hi)}.")


# =============================================================================
#  4. Simplification inside a guaranteed tolerance band
# =============================================================================

class SimplifyOptions:
    """eps is the half width of the tolerance band: nothing in the result is
    farther than eps from the joined original. band (when band_locked) is a
    form-tolerance limit that caps eps."""

    def __init__(self, eps=0.01, algorithm="dp", protect_corners=True, corner_angle=30.0,
                 min_segment=False, min_segment_len=0.0, arcs=True, arc_max_radius=0.0,
                 band_locked=False, band=0.05, fix_crossings=True):
        self.eps = eps                          # tolerance band half width
        self.algorithm = algorithm              # "dp" | "vw" | "none"
        self.protect_corners = protect_corners
        self.corner_angle = corner_angle        # degrees
        self.min_segment = min_segment
        self.min_segment_len = min_segment_len
        self.arcs = arcs
        self.arc_max_radius = arc_max_radius    # 0 = auto
        self.band_locked = band_locked
        self.band = band                        # form-tolerance limit (half width)
        self.fix_crossings = fix_crossings

    @property
    def effective_eps(self):
        e = self.eps if not self.band_locked else min(self.eps, self.band)
        return max(e, 1e-12)


class SimplifyResult:
    def __init__(self):
        self.items = []   # dict(layer, x, y, b, closed, devs, maxdev, maxloc, n_in, n_out, arcs, src)
        self.stats = {}


def line_dev(xs, ys, a, b):
    """Max distance of points a..b to segment (P_a, P_b) -> (dist, index)."""
    if b - a < 2:
        return 0.0, -1
    ax = xs[a]
    ay = ys[a]
    dx = xs[b] - ax
    dy = ys[b] - ay
    L2 = dx * dx + dy * dy
    dmax = -1.0
    kmax = -1
    if L2 > 0.0:
        inv = 1.0 / L2
        for k in range(a + 1, b):
            px = xs[k] - ax
            py = ys[k] - ay
            t = (px * dx + py * dy) * inv
            if t <= 0.0:
                d2 = px * px + py * py
            elif t >= 1.0:
                qx = px - dx
                qy = py - dy
                d2 = qx * qx + qy * qy
            else:
                qx = px - t * dx
                qy = py - t * dy
                d2 = qx * qx + qy * qy
            if d2 > dmax:
                dmax = d2
                kmax = k
    else:
        for k in range(a + 1, b):
            px = xs[k] - ax
            py = ys[k] - ay
            d2 = px * px + py * py
            if d2 > dmax:
                dmax = d2
                kmax = k
    return math.sqrt(max(dmax, 0.0)), kmax


def dp_simplify(xs, ys, anchors, eps):
    n = len(xs)
    keep = bytearray(n)
    for a in anchors:
        keep[a] = 1
    eps2 = eps * eps
    for a0, b0 in zip(anchors, anchors[1:]):
        stack = [(a0, b0)]
        while stack:
            a, b = stack.pop()
            if b - a < 2:
                continue
            ax = xs[a]
            ay = ys[a]
            dx = xs[b] - ax
            dy = ys[b] - ay
            L2 = dx * dx + dy * dy
            dmax = -1.0
            kmax = -1
            inv = 1.0 / L2 if L2 > 0 else 0.0
            for k in range(a + 1, b):
                px = xs[k] - ax
                py = ys[k] - ay
                if L2 > 0:
                    t = (px * dx + py * dy) * inv
                    if t <= 0.0:
                        d2 = px * px + py * py
                    elif t >= 1.0:
                        qx = px - dx
                        qy = py - dy
                        d2 = qx * qx + qy * qy
                    else:
                        qx = px - t * dx
                        qy = py - t * dy
                        d2 = qx * qx + qy * qy
                else:
                    d2 = px * px + py * py
                if d2 > dmax:
                    dmax = d2
                    kmax = k
            if dmax > eps2:
                keep[kmax] = 1
                stack.append((a, kmax))
                stack.append((kmax, b))
    return [k for k in range(n) if keep[k]]


def _linked(m):
    prev = list(range(-1, m - 1))
    nxt = list(range(1, m + 1))
    nxt[m - 1] = -1
    return prev, nxt


def vw_simplify(xs, ys, anchors, eps):
    """Visvalingam-Whyatt (smallest triangle first), every removal checked
    against the ORIGINAL points, so the deviation never exceeds eps."""
    n = len(xs)
    if n <= 2:
        return list(range(n))
    prev, nxt = _linked(n)
    alive = bytearray(b"\x01") * n
    fixed = bytearray(n)
    for a in anchors:
        fixed[a] = 1
    ver = [0] * n

    def area(k):
        a = prev[k]
        c = nxt[k]
        return abs((xs[k] - xs[a]) * (ys[c] - ys[a]) - (xs[c] - xs[a]) * (ys[k] - ys[a])) * 0.5

    heap = [(area(k), k, 0) for k in range(1, n - 1) if not fixed[k]]
    heapq.heapify(heap)
    pop = heapq.heappop
    push = heapq.heappush
    while heap:
        ar, k, v = pop(heap)
        if not alive[k] or v != ver[k]:
            continue
        a = prev[k]
        c = nxt[k]
        if line_dev(xs, ys, a, c)[0] > eps:
            continue
        alive[k] = 0
        nxt[a] = c
        prev[c] = a
        for q in (a, c):
            if not fixed[q] and alive[q]:
                ver[q] += 1
                push(heap, (area(q), q, ver[q]))
    return [k for k in range(n) if alive[k]]


def short_segment_filter(xs, ys, V, anchor_set, Lmin, limit):
    """Merge segments shorter than Lmin by dropping one of their vertices."""
    m = len(V)
    if m < 3:
        return V
    prev, nxt = _linked(m)
    alive = [True] * m
    ver = [0] * m
    fixed = [V[i] in anchor_set for i in range(m)]
    fixed[0] = fixed[-1] = True

    def seglen(i):
        j = nxt[i]
        return math.hypot(xs[V[j]] - xs[V[i]], ys[V[j]] - ys[V[i]])

    heap = [(seglen(i), i, 0) for i in range(m - 1)]
    heapq.heapify(heap)
    while heap:
        L, i, v = heapq.heappop(heap)
        if L >= Lmin:
            break
        if not alive[i] or v != ver[i] or nxt[i] < 0:
            continue
        j = nxt[i]
        cands = []
        for r in (i, j):
            if fixed[r]:
                continue
            a, c = prev[r], nxt[r]
            if a < 0 or c < 0:
                continue
            ax, ay = xs[V[a]], ys[V[a]]
            cx, cy = xs[V[c]], ys[V[c]]
            px, py = xs[V[r]], ys[V[r]]
            dx, dy = cx - ax, cy - ay
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
            cands.append((math.hypot(ax + t * dx - px, ay + t * dy - py), r))
        cands.sort()
        for dev, r in cands:
            a, c = prev[r], nxt[r]
            if limit is not None and line_dev(xs, ys, V[a], V[c])[0] > limit:
                continue
            alive[r] = False
            nxt[a] = c
            prev[c] = a
            ver[a] += 1
            heapq.heappush(heap, (seglen(a), a, ver[a]))
            break
    return [V[i] for i in range(m) if alive[i]]


def circle3(x1, y1, x2, y2, x3, y3):
    bx, by = x2 - x1, y2 - y1
    cx, cy = x3 - x1, y3 - y1
    d = 2.0 * (bx * cy - by * cx)
    b2 = bx * bx + by * by
    c2 = cx * cx + cy * cy
    if abs(d) <= 1e-12 * (b2 + c2):
        return None
    ux = (cy * b2 - by * c2) / d
    uy = (bx * c2 - cx * b2) / d
    return x1 + ux, y1 + uy, math.hypot(ux, uy)


def arc_measure(xs, ys, i, j, cx, cy, R, cutoff=INF, max_sweep=TWO_PI, strict=True):
    """Exact deviation (Hausdorff) between the original polyline i..j and the arc
    from P_i to P_j around (cx, cy). Returns (dev, sweep, lx, ly).
    dev = INF if the polyline is not a monotone sweep around the center (strict)."""
    ax, ay = xs[i], ys[i]
    x0, y0 = ax - cx, ay - cy
    prev = math.atan2(y0, x0)
    dev = abs(math.hypot(x0, y0) - R)
    lx, ly = ax, ay
    acc = 0.0
    accs = [0.0]
    px, py = ax, ay
    hyp = math.hypot
    atan2 = math.atan2
    for k in range(i + 1, j + 1):
        qx = xs[k]
        qy = ys[k]
        dx = qx - cx
        dy = qy - cy
        e = abs(hyp(dx, dy) - R)
        if e > dev:
            dev = e
            lx, ly = qx, qy
        sx = qx - px
        sy = qy - py
        L2 = sx * sx + sy * sy
        if L2 > 0.0:
            t = ((cx - px) * sx + (cy - py) * sy) / L2
            if 0.0 < t < 1.0:
                mx = px + t * sx
                my = py + t * sy
                e = R - hyp(mx - cx, my - cy)
                if e > dev:
                    dev = e
                    lx, ly = mx, my
        if dev > cutoff:
            return INF, 0.0, lx, ly
        a = atan2(dy, dx)
        da = a - prev
        if da > math.pi:
            da -= TWO_PI
        elif da <= -math.pi:
            da += TWO_PI
        acc += da
        accs.append(acc)
        prev = a
        px, py = qx, qy
    sweep = acc
    if strict and not (1e-9 < abs(sweep) <= max_sweep):
        return INF, sweep, lx, ly
    s = 1.0 if sweep >= 0 else -1.0
    lim = abs(sweep)
    slack = min(0.5 * cutoff / R, 0.05) if cutoff < INF else 0.05
    bx, by = xs[j], ys[j]
    for idx, a in enumerate(accs):
        a *= s
        if a < 0.0 or a > lim:
            if strict and (a < -slack or a > lim + slack):
                return INF, sweep, lx, ly
            k = i + idx
            e = min(hyp(xs[k] - ax, ys[k] - ay), hyp(xs[k] - bx, ys[k] - by))
            if e > dev:
                dev = e
                lx, ly = xs[k], ys[k]
    if dev > cutoff:
        return INF, sweep, lx, ly
    return dev, sweep, lx, ly


def arc_tester(xs, ys, cum, tol, rmax, max_sweep=math.radians(200.0), min_pts=4):
    """Returns try_arc(i, j) -> bulge of a circular arc from P_i to P_j that stays
    within tol of the original points i..j, or None."""
    gr = 0.6180339887498949

    def try_arc(i, j, refine=True):
        if j - i < min_pts - 1:
            return None
        ax, ay, bx, by = xs[i], ys[i], xs[j], ys[j]
        ux, uy = bx - ax, by - ay
        c = math.hypot(ux, uy)
        if c <= 1e-12:
            return None
        k = bisect.bisect_left(cum, 0.5 * (cum[i] + cum[j]), i + 1, j)
        if k >= j:
            k = j - 1
        circ = circle3(ax, ay, xs[k], ys[k], bx, by)
        if circ is None:
            return None
        ccx, ccy, R = circ
        if R <= rmax:
            dev, sw, _, _ = arc_measure(xs, ys, i, j, ccx, ccy, R, tol, max_sweep)
            if dev <= tol:
                return math.tan(sw / 4.0)
        if not refine:
            return None
        # refine the bulge (golden section on the sagitta), endpoints fixed;
        # only for promising candidates (within 2x the tolerance)
        dev0, _, _, _ = arc_measure(xs, ys, i, j, ccx, ccy, R, 2.0 * tol, max_sweep)
        if dev0 == INF:
            return None
        rnx, rny = uy / c, -ux / c
        mx0, my0 = 0.5 * (ax + bx), 0.5 * (ay + by)
        side = (xs[k] - mx0) * rnx + (ys[k] - my0) * rny
        s_c = (ccx - mx0) * rnx + (ccy - my0) * rny
        h0 = s_c + (R if side > 0 else -R)

        def F(h):
            if abs(h) < 1e-15:
                return INF, 0.0
            Rh = (c * c / 4.0 + h * h) / (2.0 * abs(h))
            if Rh > rmax:
                return INF, 0.0
            off = h - (Rh if h > 0 else -Rh)
            d, sw, _, _ = arc_measure(xs, ys, i, j, mx0 + rnx * off, my0 + rny * off, Rh,
                                      3.0 * tol, max_sweep)
            return d, sw

        w = max(2.0 * tol, 0.25 * abs(h0))
        lo, hi = h0 - w, h0 + w
        if h0 > 0:
            lo = max(lo, 1e-12)
        else:
            hi = min(hi, -1e-12)
        x1 = hi - gr * (hi - lo)
        x2 = lo + gr * (hi - lo)
        f1 = F(x1)
        f2 = F(x2)
        for _ in range(16):
            best = f1 if f1[0] <= f2[0] else f2
            if best[0] <= tol:
                break
            if f1[0] == INF and f2[0] == INF:
                return None
            if f1[0] < f2[0]:
                hi, x2, f2 = x2, x1, f1
                x1 = hi - gr * (hi - lo)
                f1 = F(x1)
            else:
                lo, x1, f1 = x1, x2, f2
                x2 = lo + gr * (hi - lo)
                f2 = F(x2)
        best = f1 if f1[0] <= f2[0] else f2
        if best[0] <= tol and best[1] != 0.0:
            return math.tan(best[1] / 4.0)
        return None

    return try_arc


def fit_arcs(V, anchor_set, try_arc, min_pts=4):
    """Greedy: replace runs of segments by circular arcs (validated by try_arc).
    Arcs never pass through anchors (corners)."""
    m = len(V)
    if m < 3:
        return V, [0.0] * (m - 1)
    is_anchor = [V[k] in anchor_set for k in range(m)]
    is_anchor[0] = is_anchor[-1] = True
    nxt_anchor = [m - 1] * m
    na = m - 1
    for k in range(m - 1, -1, -1):
        nxt_anchor[k] = na
        if is_anchor[k]:
            na = k
    outV = [V[0]]
    outB = []
    k = 0
    while k < m - 1:
        lim = nxt_anchor[k]
        best_j = None
        best_b = 0.0
        # first candidate: at least 2 output segments AND min_pts original points
        j0 = k + 2
        while j0 <= lim and V[j0] - V[k] < min_pts - 1:
            j0 += 1
        if j0 <= lim:
            r = try_arc(V[k], V[j0])
            if r is not None:
                lo, best_b = j0, r
                hi = None
                step = 1
                while True:
                    j = lo + step
                    if j > lim:
                        if lo < lim:
                            j = lim
                        else:
                            break
                    r = try_arc(V[k], V[j])
                    if r is not None:
                        lo, best_b = j, r
                        if j == lim:
                            break
                        step *= 2
                    else:
                        hi = j
                        break
                if hi is not None:
                    while hi - lo > 1:
                        mid = (lo + hi) // 2
                        r = try_arc(V[k], V[mid])
                        if r is not None:
                            lo, best_b = mid, r
                        else:
                            hi = mid
                best_j = lo
        if best_j is None:
            outV.append(V[k + 1])
            outB.append(0.0)
            k += 1
        else:
            outV.append(V[best_j])
            outB.append(best_b)
            k = best_j
    return outV, outB


def polish_vertices(xs, ys, V, B, anchor_set, tol, try_arc=None, min_len=0.0, max_passes=3):
    """Local optimisation: drop vertex V[k] by sliding its neighbour V[k+1]
    along the original points, so that the two new elements (line or arc)
    still stay within tol. Fixes the typical extra vertex at line/arc
    transitions. Every element is re-validated against the original points."""

    def elem(i, j):
        if j - i < 2:
            return 0.0
        if line_dev(xs, ys, i, j)[0] <= tol:
            return 0.0
        if try_arc is not None:
            return try_arc(i, j, False)
        return None

    def seglen(i, j):
        return math.hypot(xs[j] - xs[i], ys[j] - ys[i])

    V = list(V)
    B = list(B)
    for _ in range(max_passes):
        changed = False
        k = 1
        while k < len(V) - 2:
            if (V[k] in anchor_set or V[k + 1] in anchor_set or
                    (B[k - 1] != 0.0 and B[k] != 0.0 and B[k + 1] != 0.0)):
                k += 1        # only around straight stretches (transitions)
                continue
            a, d = V[k - 1], V[k + 2]
            lo, hi = V[k], d          # elem(a, lo) exists already -> valid
            bl = B[k - 1]
            while hi - lo > 1:        # largest p with a valid left element
                mid = (lo + hi) // 2
                r = elem(a, mid)
                if r is not None:
                    lo, bl = mid, r
                else:
                    hi = mid
            p = lo
            br = elem(p, d) if p > V[k] else None
            if (br is not None and p < d and
                    (min_len <= 0 or (seglen(a, p) >= min_len and seglen(p, d) >= min_len))):
                V = V[:k] + [p] + V[k + 2:]
                B = B[:k - 1] + [bl, br] + B[k + 2:]
                changed = True
                continue
            k += 1
        if not changed:
            break
    return V, B


def find_corners(xs, ys, closed, thr, win):
    """Indices of sharp corners (turn > thr rad). Directions are measured over a
    window 'win' so that micro-segments do not hide/duplicate corners."""
    n = len(xs)
    if n < 3:
        return []
    cum = [0.0] * n
    for k in range(1, n):
        cum[k] = cum[k - 1] + math.hypot(xs[k] - xs[k - 1], ys[k] - ys[k - 1])
    total = cum[-1] + (math.hypot(xs[0] - xs[-1], ys[0] - ys[-1]) if closed else 0.0)
    if total <= 0:
        return []
    win = min(win, total / 4.0 if closed else total / 2.0)

    def before(t):
        if closed:
            w = math.floor(t / total)
            r = t - w * total
            return bisect.bisect_right(cum, r) - 1 + w * n
        return bisect.bisect_right(cum, t) - 1

    def after(t):
        if closed:
            w = math.floor(t / total)
            r = t - w * total
            j = bisect.bisect_left(cum, r)
            if j >= n:
                j = 0
                w += 1
            return j + w * n
        return bisect.bisect_left(cum, t)

    cand = []
    rng = range(n) if closed else range(1, n - 1)
    for k in rng:
        b = min(before(cum[k] - win), k - 1)
        f = max(after(cum[k] + win), k + 1)
        if not closed:
            b = max(b, 0)
            f = min(f, n - 1)
        b %= n
        f %= n
        ux, uy = xs[k] - xs[b], ys[k] - ys[b]
        vx, vy = xs[f] - xs[k], ys[f] - ys[k]
        if (ux == 0 and uy == 0) or (vx == 0 and vy == 0):
            continue
        ang = abs(math.atan2(ux * vy - uy * vx, ux * vx + uy * vy))
        if ang > thr:
            cand.append((k, ang))
    if not cand:
        return []
    groups = []
    for k, a in cand:
        if groups and cum[k] - cum[groups[-1][-1][0]] <= 2.0 * win:
            groups[-1].append((k, a))
        else:
            groups.append([(k, a)])
    if closed and len(groups) > 1:
        if total - cum[groups[-1][-1][0]] + cum[groups[0][0][0]] <= 2.0 * win:
            groups[0] = groups.pop() + groups[0]
    kept = [max(g, key=lambda t: t[1]) for g in groups]
    kept.sort(key=lambda t: -t[1])
    return [k for k, a in kept]


def _ensure_closed_min(xs, ys, V):
    """A closed outline needs at least 3 distinct vertices (V has first == last)."""
    while len(V) < 4:
        best = (-1.0, -1, -1)
        for s in range(len(V) - 1):
            d, k = line_dev(xs, ys, V[s], V[s + 1])
            if k >= 0 and d > best[0]:
                best = (d, k, s)
        if best[1] < 0:
            break
        V = V[:best[2] + 1] + [best[1]] + V[best[2] + 1:]
    return V


def measure_chain(xs, ys, V, B):
    devs = []
    maxdev = 0.0
    loc = (xs[V[0]], ys[V[0]])
    for k in range(len(V) - 1):
        a, b = V[k], V[k + 1]
        if B[k] == 0.0:
            d, km = line_dev(xs, ys, a, b)
            l = (xs[km], ys[km]) if km >= 0 else (xs[a], ys[a])
        else:
            cx, cy, R, th = bulge_center(xs[a], ys[a], xs[b], ys[b], B[k])
            d, sw, lx, ly = arc_measure(xs, ys, a, b, cx, cy, R, INF, TWO_PI, strict=False)
            l = (lx, ly)
        devs.append(d)
        if d > maxdev:
            maxdev = d
            loc = l
    return devs, maxdev, loc


def simplify_chain(pts, closed, opt, rmax):
    """Simplify one chain. Output vertices are always original points, every
    segment/arc is verified against the original geometry."""
    n0 = len(pts)
    if n0 < 2:
        return None
    if closed and n0 < 3:
        closed = False
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    corners = []
    if opt.protect_corners and n0 >= 3:
        corners = find_corners(xs, ys, closed, math.radians(opt.corner_angle), opt.effective_eps)
    if not closed:
        return _simplify_core(xs, ys, False, 0, corners, opt, rmax)
    if corners:
        return _simplify_core(xs, ys, True, corners[0], corners, opt, rmax)
    # closed outline without corners: the start point is a forced vertex, so
    # start where a vertex is needed anyway: the end of the longest straight
    # stretch of a quick Douglas-Peucker pass (a line/arc transition)
    src = dp_simplify(xs + [xs[0]], ys + [ys[0]], [0, n0], opt.effective_eps)[:-1]
    m = len(src)
    s2, best = 0, -1.0
    if m >= 3:
        for k in range(m):
            a, b = src[k], src[(k + 1) % m]
            L = math.hypot(xs[b] - xs[a], ys[b] - ys[a])
            if L > best:
                best, s2 = L, a
    return _simplify_core(xs, ys, True, s2, corners, opt, rmax)


def _simplify_core(xs, ys, closed, s, corners, opt, rmax):
    n0 = len(xs)
    eps = opt.effective_eps
    if closed:
        xs = xs[s:] + xs[:s] + [xs[s]]
        ys = ys[s:] + ys[:s] + [ys[s]]
        corners = [(c - s) % n0 for c in corners]
    n = len(xs)
    anchors = sorted(set([0, n - 1] + corners))
    anchor_set = set(anchors)
    if opt.algorithm == "vw":
        V = vw_simplify(xs, ys, anchors, eps)
    elif opt.algorithm == "none":
        V = list(range(n))
    else:
        V = dp_simplify(xs, ys, anchors, eps)
    if opt.min_segment and opt.min_segment_len > 0:
        V = short_segment_filter(xs, ys, V, anchor_set, opt.min_segment_len, eps)
    if closed:
        V = _ensure_closed_min(xs, ys, V)
    try_arc = None
    cum = None
    if opt.arcs and len(V) >= 3:
        cum = _cumlen(xs, ys)
        try_arc = arc_tester(xs, ys, cum, eps, rmax)
        V, B = fit_arcs(V, anchor_set, try_arc)
    else:
        B = [0.0] * (len(V) - 1)
    if opt.algorithm != "none" and len(V) >= 4:
        V, B = polish_vertices(xs, ys, V, B, anchor_set, eps, try_arc,
                               opt.min_segment_len if opt.min_segment else 0.0)
        if closed and len(V) < 4 and not any(B):
            V = _ensure_closed_min(xs, ys, V)
            B = [0.0] * (len(V) - 1)
    it = {"closed": closed, "n_in": n0, "_xs": xs, "_ys": ys, "_V": V, "_B": B,
          "_T": [eps] * len(B), "_eps": eps, "_rmax": rmax, "_s": s, "_arcs_on": opt.arcs,
          "_cum": cum}
    _finalize_item(it)
    return it


def _cumlen(xs, ys):
    n = len(xs)
    cum = [0.0] * n
    for k in range(1, n):
        cum[k] = cum[k - 1] + math.hypot(xs[k] - xs[k - 1], ys[k] - ys[k - 1])
    return cum


def _finalize_item(it):
    """(Re)compute the public fields of a result item from its V/B lists."""
    xs, ys, V, B = it["_xs"], it["_ys"], it["_V"], it["_B"]
    devs, maxdev, loc = measure_chain(xs, ys, V, B)
    n0 = it["n_in"]
    s = it["_s"]
    if it["closed"]:
        it["x"] = [xs[k] for k in V[:-1]]
        it["y"] = [ys[k] for k in V[:-1]]
        it["b"] = list(B)
        it["_src"] = [(k + s) % n0 for k in V[:-1]]
    else:
        it["x"] = [xs[k] for k in V]
        it["y"] = [ys[k] for k in V]
        it["b"] = list(B) + [0.0]
        it["_src"] = list(V)
    it["devs"] = devs
    it["maxdev"] = maxdev
    it["maxloc"] = loc
    it["n_out"] = len(it["x"])
    it["arcs"] = sum(1 for b in B if b != 0.0)


def simplify_all(chains, opt):
    t0 = time.time()
    res = SimplifyResult()
    allpts = [p for _, pts, _ in chains for p in pts]
    diag = 1.0
    if allpts:
        x0, y0, x1, y1 = bbox_of(allpts)
        diag = math.hypot(x1 - x0, y1 - y0) or 1.0
    rmax = opt.arc_max_radius if opt.arc_max_radius and opt.arc_max_radius > 0 else 10.0 * diag
    for idx, (L, pts, closed) in enumerate(chains):
        r = simplify_chain(pts, closed, opt, rmax)
        if r is None:
            continue
        r["layer"] = L
        r["src"] = idx
        res.items.append(r)
    topo = {"new_found": 0, "new_fixed": 0, "new_left": [], "original": [], "iterations": 0}
    if res.items:
        topo = fix_crossings(res.items, chains, diag, repair=opt.fix_crossings)
    compute_nesting(res.items)
    n_in = sum(r["n_in"] for r in res.items)
    n_out = sum(r["n_out"] for r in res.items)
    arcs = sum(r["arcs"] for r in res.items)
    maxdev = 0.0
    maxloc = None
    for r in res.items:
        if r["maxdev"] >= maxdev:
            maxdev = r["maxdev"]
            maxloc = r["maxloc"]
    closed_items = [r for r in res.items if r["closed"]]
    res.stats = {"n_in": n_in, "n_out": n_out, "arcs": arcs, "maxdev": maxdev, "maxloc": maxloc,
                 "eps": opt.effective_eps, "locked": opt.band_locked,
                 "band": opt.band if opt.band_locked else None,
                 "polylines": len(res.items), "closed": len(closed_items),
                 "outer": sum(1 for r in closed_items if r["depth"] % 2 == 0),
                 "holes": sum(1 for r in closed_items if r["depth"] % 2 == 1),
                 "crossings_fixed": topo["new_fixed"], "crossings_left": topo["new_left"],
                 "crossings_original": topo["original"], "crossings_repair": opt.fix_crossings,
                 "min_segment": opt.min_segment_len if opt.min_segment else 0.0,
                 "time": time.time() - t0}
    return res


# =============================================================================
#  4b. Topology: crossings created by the simplification, nesting, orientation
# =============================================================================

def _seg_cross(ax, ay, bx, by, cx, cy, dx, dy):
    """Proper crossing point of segments AB and CD, or None (touching does not count)."""
    ux, uy = bx - ax, by - ay
    d1 = ux * (cy - ay) - uy * (cx - ax)
    d2 = ux * (dy - ay) - uy * (dx - ax)
    if d1 == 0.0 or d2 == 0.0 or (d1 > 0.0) == (d2 > 0.0):
        return None
    vx, vy = dx - cx, dy - cy
    d3 = vx * (ay - cy) - vy * (ax - cx)
    d4 = vx * (by - cy) - vy * (bx - cx)
    if d3 == 0.0 or d4 == 0.0 or (d3 > 0.0) == (d4 > 0.0):
        return None
    t = d1 / (d1 - d2)
    return cx + t * vx, cy + t * vy


def _seg_seg_dist(ax, ay, bx, by, cx, cy, dx, dy):
    if _seg_cross(ax, ay, bx, by, cx, cy, dx, dy) is not None:
        return 0.0

    def pd(px, py, qx, qy, rx, ry):
        sx, sy = rx - qx, ry - qy
        L2 = sx * sx + sy * sy
        t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - qx) * sx + (py - qy) * sy) / L2))
        return math.hypot(qx + t * sx - px, qy + t * sy - py)

    return min(pd(ax, ay, cx, cy, dx, dy), pd(bx, by, cx, cy, dx, dy),
               pd(cx, cy, ax, ay, bx, by), pd(dx, dy, ax, ay, bx, by))


def _item_segments(it, arc_tol):
    """Straight pieces of a result item (arcs finely sampled): (x1, y1, x2, y2, element)."""
    xs, ys, V, B = it["_xs"], it["_ys"], it["_V"], it["_B"]
    out = []
    for k in range(len(V) - 1):
        a, b = V[k], V[k + 1]
        x1, y1, x2, y2 = xs[a], ys[a], xs[b], ys[b]
        if B[k] == 0.0:
            out.append((x1, y1, x2, y2, k))
            continue
        cx, cy, R, th = bulge_center(x1, y1, x2, y2, B[k])
        nst = min(256, max(4, _arc_steps(R, abs(th), arc_tol)))
        a0 = math.atan2(y1 - cy, x1 - cx)
        px, py = x1, y1
        for st in range(1, nst + 1):
            if st == nst:
                qx, qy = x2, y2
            else:
                ang = a0 + th * st / nst
                qx, qy = cx + R * math.cos(ang), cy + R * math.sin(ang)
            out.append((px, py, qx, qy, k))
            px, py = qx, qy
    return out


class _SegGrid:
    """Uniform grid over segments; long segments are split so that each piece
    touches only a few cells."""

    def __init__(self, cell):
        self.cell = cell
        self.inv = 1.0 / cell
        self.cells = defaultdict(list)

    def add(self, sid, x1, y1, x2, y2):
        n = max(1, int(math.hypot(x2 - x1, y2 - y1) * self.inv) + 1)
        inv = self.inv
        seen = set()
        for q in range(n):
            ax = x1 + (x2 - x1) * q / n
            ay = y1 + (y2 - y1) * q / n
            bx = x1 + (x2 - x1) * (q + 1) / n
            by = y1 + (y2 - y1) * (q + 1) / n
            for i in range(math.floor(min(ax, bx) * inv), math.floor(max(ax, bx) * inv) + 1):
                for j in range(math.floor(min(ay, by) * inv), math.floor(max(ay, by) * inv) + 1):
                    if (i, j) not in seen:
                        seen.add((i, j))
                        self.cells[(i, j)].append(sid)

    def query(self, x, y, r):
        inv = self.inv
        out = set()
        for i in range(math.floor((x - r) * inv), math.floor((x + r) * inv) + 1):
            for j in range(math.floor((y - r) * inv), math.floor((y + r) * inv) + 1):
                out.update(self.cells.get((i, j), ()))
        return out


def find_crossings(items, arc_tol):
    """All proper crossings between result elements (also within one polyline).
    Returns [(item_a, elem_a, item_b, elem_b, (x, y))]."""
    segs = []
    for ii, it in enumerate(items):
        for x1, y1, x2, y2, k in _item_segments(it, arc_tol):
            segs.append((x1, y1, x2, y2, ii, k))
    if len(segs) < 2:
        return []
    total = sum(math.hypot(s[2] - s[0], s[3] - s[1]) for s in segs)
    cell = max(total / len(segs) * 2.0, 1e-12)
    g = _SegGrid(cell)
    for sid, s in enumerate(segs):
        g.add(sid, s[0], s[1], s[2], s[3])
    tested = set()
    out = []
    for ids in g.cells.values():
        if len(ids) < 2:
            continue
        for p in range(len(ids)):
            a = ids[p]
            sa = segs[a]
            for q in range(p + 1, len(ids)):
                b = ids[q]
                sb = segs[b]
                if sa[4] == sb[4] and sa[5] == sb[5]:
                    continue
                key = (a, b) if a < b else (b, a)
                if key in tested:
                    continue
                tested.add(key)
                P = _seg_cross(sa[0], sa[1], sa[2], sa[3], sb[0], sb[1], sb[2], sb[3])
                if P is not None:
                    out.append((sa[4], sa[5], sb[4], sb[5], P))
    return out


class _OriginalIndex:
    """Lazy spatial index of the original (joined) chains, to tell crossings
    that already exist in the drawing from crossings made by simplification."""

    def __init__(self, chains, cell):
        self.chains = chains
        self.cell = cell
        self.grids = {}

    def _grid(self, ci):
        g = self.grids.get(ci)
        if g is None:
            g = _SegGrid(self.cell)
            L, pts, closed = self.chains[ci]
            n = len(pts)
            segs = []
            for k in range(n - 1 + (1 if closed and n > 2 else 0)):
                a, b = pts[k], pts[(k + 1) % n]
                segs.append((k, a[0], a[1], b[0], b[1]))
                g.add(len(segs) - 1, a[0], a[1], b[0], b[1])
            g.segs = segs
            g.n = n
            g.closed = closed
            self.grids[ci] = g
        return g

    def near(self, ci, x, y, r):
        g = self._grid(ci)
        return [g.segs[i] for i in g.query(x, y, r)], g.n, g.closed

    def classify(self, ca, cb, P, r, touch):
        """'original' if the originals cross/touch near P, 'touch' near open ends, else 'new'."""
        x, y = P
        for ci in {ca, cb}:
            L, pts, closed = self.chains[ci]
            if not closed:
                for e in (pts[0], pts[-1]):
                    if math.hypot(e[0] - x, e[1] - y) <= r:
                        return "touch"
        sa, n, closed = self.near(ca, x, y, r)
        sb = sa if ca == cb else self.near(cb, x, y, r)[0]
        for s1 in sa:
            for s2 in sb:
                if ca == cb:
                    d = abs(s1[0] - s2[0])
                    if d <= 1 or (closed and d == n - 1):
                        continue
                if _seg_cross(s1[1], s1[2], s1[3], s1[4], s2[1], s2[2], s2[3], s2[4]) is not None:
                    return "original"
                if _seg_seg_dist(s1[1], s1[2], s1[3], s1[4], s2[1], s2[2], s2[3], s2[4]) <= touch:
                    return "original"
        return "new"


def _refine_element(it, k):
    """Re-simplify element k of an item with half its tolerance (local fix)."""
    xs, ys, V, B, T = it["_xs"], it["_ys"], it["_V"], it["_B"], it["_T"]
    a, b = V[k], V[k + 1]
    if b - a < 2:
        return False
    tol = T[k] * 0.5
    sub = dp_simplify(xs, ys, [a, b], tol)
    if it["_arcs_on"] and len(sub) >= 3:
        if it["_cum"] is None:
            it["_cum"] = _cumlen(xs, ys)
        subV, subB = fit_arcs(sub, set(), arc_tester(xs, ys, it["_cum"], tol, it["_rmax"]))
    else:
        subV, subB = sub, [0.0] * (len(sub) - 1)
    it["_V"] = V[:k] + subV + V[k + 2:]
    it["_B"] = B[:k] + subB + B[k + 1:]
    it["_T"] = T[:k] + [tol] * len(subB) + T[k + 1:]
    return True


def fix_crossings(items, chains, diag, max_iter=40, repair=True):
    """Find crossings that the simplification created and (if repair) remove
    them by locally halving the tolerance of the elements involved; crossings
    already present in the original are kept and reported."""
    eps_max = max(it["_eps"] for it in items)
    arc_tol = max(eps_max * 0.05, diag * 1e-9)
    index = _OriginalIndex(chains, max(4.0 * eps_max, diag * 1e-6))
    touch = diag * 1e-9

    def dedupe(pts):
        out = []
        for p in pts:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 4 * eps_max for q in out):
                out.append(p)
        return out

    def classify_all():
        new, original = [], []
        for ia, ea, ib, eb, P in find_crossings(items, arc_tol):
            A, Bi = items[ia], items[ib]
            r = 2.0 * (A["_eps"] + Bi["_eps"]) + touch
            cls = index.classify(A["src"], Bi["src"], P, r, touch)
            if cls == "new":
                new.append((ia, ea, ib, eb, P))
            elif cls == "original":
                original.append(P)
        return new, original

    new, original = classify_all()
    found = len(dedupe([c[4] for c in new]))
    iterations = 0
    while repair and new and iterations < max_iter:
        iterations += 1
        marks = defaultdict(set)
        for ia, ea, ib, eb, P in new:
            marks[ia].add(ea)
            marks[ib].add(eb)
        progress = False
        for ii, elems in marks.items():
            for k in sorted(elems, reverse=True):
                if _refine_element(items[ii], k):
                    progress = True
            _finalize_item(items[ii])
        if not progress:
            break
        new, original = classify_all()
    left = dedupe([c[4] for c in new])
    return {"new_found": found, "new_fixed": max(0, found - len(left)) if repair else 0,
            "new_left": left, "original": dedupe(original), "iterations": iterations}


def item_polygon(it, tol):
    """Output vertices of an item with arcs sampled (for areas, nesting, drawing)."""
    xs, ys, bs = it["x"], it["y"], it["b"]
    n = len(xs)
    pts = [(xs[0], ys[0])]
    for k in range(n if it["closed"] else n - 1):
        k2 = (k + 1) % n
        if bs[k] == 0.0:
            pts.append((xs[k2], ys[k2]))
        else:
            pts.extend(bulge_points(xs[k], ys[k], xs[k2], ys[k2], bs[k], tol))
    if it["closed"]:
        pts.pop()
    return pts


def _signed_area(pts):
    a = 0.0
    n = len(pts)
    for k in range(n):
        x1, y1 = pts[k]
        x2, y2 = pts[(k + 1) % n]
        a += x1 * y2 - x2 * y1
    return 0.5 * a


def _point_in_poly(x, y, pts):
    inside = False
    n = len(pts)
    j = n - 1
    for i in range(n):
        xi, yi = pts[i]
        xj, yj = pts[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def _element_midpoint(it, k):
    xs, ys, bs = it["x"], it["y"], it["b"]
    n = len(xs)
    k2 = (k + 1) % n
    if bs[k] == 0.0:
        return (xs[k] + xs[k2]) / 2.0, (ys[k] + ys[k2]) / 2.0
    cx, cy, R, th = bulge_center(xs[k], ys[k], xs[k2], ys[k2], bs[k])
    a = math.atan2(ys[k] - cy, xs[k] - cx) + th / 2.0
    return cx + R * math.cos(a), cy + R * math.sin(a)


def compute_nesting(items):
    """depth = how many closed outlines contain this one (even = outer
    boundary, odd = hole); area > 0 means counter-clockwise."""
    loops = []
    for idx, it in enumerate(items):
        it["depth"] = 0
        it["parent"] = None
        if not it["closed"]:
            it["area"] = 0.0
            continue
        pts = item_polygon(it, max(it["_eps"] * 0.25, 1e-12))
        it["area"] = _signed_area(pts)
        x0, y0, x1, y1 = bbox_of(pts)
        loops.append((abs(it["area"]), idx, pts, (x0, y0, x1, y1), _element_midpoint(it, 0)))
    loops.sort(key=lambda t: -t[0])
    for p in range(len(loops)):
        ap, ip, pp, bp, rep = loops[p]
        for q in range(p):
            aq, iq, pq, bq, _ = loops[q]
            if bq[0] <= bp[0] and bq[1] <= bp[1] and bq[2] >= bp[2] and bq[3] >= bp[3] and aq > ap:
                if _point_in_poly(rep[0], rep[1], pq):
                    items[ip]["depth"] += 1
                    items[ip]["parent"] = iq


# =============================================================================
#  4c. Quality report: a 0-100 score and plain-language checks
# =============================================================================

SURFACE_TYPES = ("3DFACE", "MESH", "3DSOLID", "REGION", "BODY", "SURFACE", "PLANESURFACE",
                 "EXTRUDEDSURFACE", "LOFTEDSURFACE", "REVOLVEDSURFACE", "SWEPTSURFACE",
                 "POLYLINE mesh/polyface", "SOLID", "TRACE")
SCORE_LABELS = ((100, "Perfect"), (90, "Ready for CAD"), (70, "Usable: check the warnings"),
                (0, "Needs attention"))


def _nearest_ends(ends, cell):
    """For every open end: (distance, index) of the nearest other end within ~cell."""
    inv = 1.0 / cell
    grid = defaultdict(list)
    for i, (x, y) in enumerate(ends):
        grid[(math.floor(x * inv), math.floor(y * inv))].append(i)
    out = []
    for i, (x, y) in enumerate(ends):
        gx, gy = math.floor(x * inv), math.floor(y * inv)
        best, bk = INF, -1
        for ax in (gx - 1, gx, gx + 1):
            for ay in (gy - 1, gy, gy + 1):
                for k in grid.get((ax, ay), ()):
                    if k != i:
                        d = math.hypot(ends[k][0] - x, ends[k][1] - y)
                        if d < best:
                            best, bk = d, k
        out.append((best, bk))
    return out


def quality_report(geom, joined, result, units=""):
    """Score 0-100 (100 = ready for CAD) and a list of checks. Every check has
    a status (fail / warn / ok / info), a penalty, the places to show in the
    drawing and, when possible, a one-click fix."""
    js, rs = joined.stats, result.stats
    diag = geom.diag
    u = f" {units}" if units else ""

    def f(v):
        return fmt_num(v) + u

    items = []

    def add(key, status, title, text, penalty=0, points=(), fix=None, fix_label="", sizes=None):
        items.append({"key": key, "status": status, "title": title, "text": text,
                      "penalty": int(round(penalty)), "points": list(points), "fix": fix,
                      "fix_label": fix_label, "sizes": list(sizes) if sizes else None})

    x = js.get("tol", 0.0)
    eps = rs["eps"]
    limit = rs["band"] if rs["locked"] else None

    # 1. accuracy ---------------------------------------------------------------
    snap = js.get("max_snap", 0.0)
    worst = rs["maxdev"] + snap
    where = [rs["maxloc"]] if rs.get("maxloc") else []
    if snap > 0.01 * diag:
        add("accuracy", "fail", "Accuracy",
            f"Joining with the gap x = {f(x)} moved endpoints by up to {f(snap)}: pieces shorter than x "
            f"collapsed and the outlines are distorted. Lower the gap x in step 2 ('Suggest' proposes a "
            f"safe value).", 40, where)
    elif limit is not None and worst > limit * (1 + 1e-9):
        why = (f" Closing the gaps in step 2 moved some endpoints by up to {f(snap)}: lower the gap x."
               if snap > 0 else "")
        add("accuracy", "fail", "Accuracy",
            f"The result can be up to {f(worst)} away from the original drawing: more than the form "
            f"tolerance ±{f(limit)}.{why}", 40, where)
    elif limit is None and snap > eps * (1 + 1e-9):
        add("accuracy", "warn", "Accuracy",
            f"The simplification stays within ±{f(eps)}, but closing the gaps in step 2 moved some "
            f"endpoints by up to {f(snap)}.", 5, where)
    elif limit is not None:
        add("accuracy", "ok", "Accuracy",
            f"Never more than {f(worst)} away from the original drawing: inside the form tolerance "
            f"±{f(limit)}.", 0, where)
    elif snap > 0:
        add("accuracy", "ok", "Accuracy",
            f"Never more than {f(worst)} away from the original drawing: up to {f(rs['maxdev'])} from "
            f"simplifying (tolerance ±{f(eps)}) plus up to {f(snap)} from closing the gaps.", 0, where)
    else:
        add("accuracy", "ok", "Accuracy",
            f"Never more than {f(rs['maxdev'])} away from the original drawing (tolerance ±{f(eps)}).",
            0, where)

    # 2. gaps and open ends -------------------------------------------------------
    ends, refs, chains = joined.open_ends, joined.open_refs, joined.chains
    gap_chains = set()
    if not ends:
        n = js.get("chains", 0)
        add("gaps", "ok", "Closed outlines",
            f"All {plural(n, 'polyline')} are closed." if n > 1 else
            ("The polyline is closed." if n == 1 else "There is nothing to check."))
    else:
        reach = max(0.01 * diag, 2.0 * x)
        nearest = _nearest_ends(ends, reach)
        gap_pts, gap_d, cross_layer, lonely, junction = [], [], 0, [], []
        seen = set()
        for i, (d, k) in enumerate(nearest):
            if k < 0 or d > 0.01 * diag:
                lonely.append(ends[i])
                continue
            other_layer = chains[refs[k][0]][0] != chains[refs[i][0]][0]
            if d <= x * (1 + 1e-9) and not (other_layer and js.get("same_layer", True)):
                junction.append(ends[i])
                continue
            pair = (min(i, k), max(i, k))
            if pair in seen:
                continue
            seen.add(pair)
            gap_chains.update((refs[i][0], refs[k][0]))
            gap_pts.append(((ends[i][0] + ends[k][0]) / 2.0, (ends[i][1] + ends[k][1]) / 2.0))
            gap_d.append(d)
            if other_layer and js.get("same_layer", True):
                cross_layer += 1
        if gap_pts:
            n = len(gap_pts)
            lo, hi = min(gap_d), max(gap_d)
            size = f"{f(lo)}" if abs(hi - lo) <= 1e-12 else f"{f(lo)} to {f(hi)}"
            text = (f"{plural(n, 'gap')} of {size} between polyline ends {'was' if n == 1 else 'were'} "
                    f"not joined (the gap x is {f(x)}).")
            if cross_layer:
                text += (f" {plural(cross_layer, 'gap')} {'is' if cross_layer == 1 else 'are'} between "
                         f"different layers.")
                fix, label = ("mix_layers", hi * 1.1), f"join across layers (x = {fmt_num(hi * 1.1)})"
            else:
                fix, label = ("join_x", hi * 1.1), f"join them (x = {fmt_num(hi * 1.1)})"
            safe = js.get("safe_x", INF)
            if hi * 1.1 > safe:
                text += (f" Joining {'it' if n == 1 else 'them'} would need a gap x above {f(safe)}, half the "
                         f"length of the shortest pieces, which would collapse them: look with 'show' and "
                         f"delete stray pieces in the view.")
                fix, label = None, ""
            add("gaps", "warn", "Gaps", text, min(30, 5 * n), gap_pts, fix, label, gap_d)
        elif lonely or junction:
            n = js.get("open", 0)
            text = (f"{plural(n, 'open polyline')} with ends far from any other end: "
                    f"{'it looks' if n == 1 else 'they look'} intentional (a centre line, a single edge).")
            if junction:
                text += f" {plural(len(junction), 'end')} {'stops' if len(junction) == 1 else 'stop'} " \
                        f"where other pieces meet."
            add("gaps", "ok", "No gaps", text, 0, lonely + junction)

    # 3. crossings ------------------------------------------------------------------
    left = rs.get("crossings_left", [])
    if left:
        if rs.get("crossings_repair", True):
            add("crossings", "fail", "Crossings",
                f"{plural(len(left), 'crossing')} created by simplifying could not be fixed.", 30, left)
        else:
            add("crossings", "fail", "Crossings",
                f"Simplifying created {plural(len(left), 'crossing')} (the repair is switched off).",
                30, left, ("fix_crossings", True), "repair them")
    elif rs.get("crossings_fixed"):
        add("crossings", "ok", "Crossings",
            f"{plural(rs['crossings_fixed'], 'crossing')} created by simplifying "
            f"{'was' if rs['crossings_fixed'] == 1 else 'were'} fixed by lowering the tolerance there.")
    else:
        add("crossings", "ok", "Crossings", "Simplifying created no crossings.")
    orig = rs.get("crossings_original", [])
    if orig:
        add("drawing_crossings", "warn", "Crossings in the drawing",
            f"{plural(len(orig), 'crossing')} {'is' if len(orig) == 1 else 'are'} already in the original "
            f"drawing and {'was' if len(orig) == 1 else 'were'} kept. Crossing outlines can disturb "
            f"offsets and CAM paths.", min(10, 2 * len(orig)), orig)

    # 4. very short segments ----------------------------------------------------------
    t_short = max(eps, diag * 1e-4)
    short, short_len = [], []
    for it in result.items:
        xs, ys = it["x"], it["y"]
        n = len(xs)
        for k in range(n if it["closed"] else n - 1):
            k2 = (k + 1) % n
            L = math.hypot(xs[k2] - xs[k], ys[k2] - ys[k])
            if L < t_short:
                short.append(((xs[k] + xs[k2]) / 2.0, (ys[k] + ys[k2]) / 2.0))
                short_len.append(L)
    if short:
        if rs.get("min_segment", 0.0) >= t_short:
            add("short", "warn", "Very short segments",
                f"{plural(len(short), 'segment')} {'is' if len(short) == 1 else 'are'} shorter than "
                f"{f(t_short)} and cannot be merged without leaving the tolerance band.",
                min(10, len(short)), short, sizes=short_len)
        else:
            add("short", "warn", "Very short segments",
                f"{plural(len(short), 'segment')} {'is' if len(short) == 1 else 'are'} shorter than "
                f"{f(t_short)}. Some CNC controllers stutter on them.", min(10, len(short)), short,
                ("min_seg", t_short), "merge them", short_len)
    else:
        add("short", "ok", "Short segments", f"No segment is shorter than {f(t_short)}.")

    # 5. tiny polylines (debris) --------------------------------------------------------
    t_tiny = 0.005 * diag
    tiny, tiny_len = [], []
    for it in result.items:
        if it["src"] in gap_chains:
            continue          # an unjoined fragment, already reported as a gap
        poly = item_polygon(it, max(eps, 1e-12))
        L = poly_length(poly, it["closed"])
        if L < t_tiny:
            tiny.append(poly[0])
            tiny_len.append(L)
    if tiny:
        add("tiny", "warn", "Tiny polylines",
            f"{plural(len(tiny), 'polyline')} {'is' if len(tiny) == 1 else 'are'} shorter than "
            f"{f(t_tiny)}: probably debris from the export.", min(10, 2 * len(tiny)), tiny,
            ("min_fragment", t_tiny * 1.01), "discard them", tiny_len)

    # 6. geometry that could not be read ------------------------------------------------
    surf = {k: v for k, v in geom.ignored.items() if k in SURFACE_TYPES}
    if surf:
        add("skipped", "warn", "Surfaces not read",
            ", ".join(f"{v} {k}" for k, v in surf.items()) + " skipped: surfaces and solids cannot be "
            "turned into outlines. Export their edges or a 2D projection instead.")

    # 7. polylines deleted by hand -------------------------------------------------------
    gone = getattr(joined, "dropped", [])
    if gone:
        n = len(gone)
        boxes = [bbox_of(pts) for _, pts, _ in gone]
        add("deleted", "info", "Deleted by hand",
            f"{plural(n, 'polyline')} deleted in the view {'is' if n == 1 else 'are'} left out of the "
            f"result, of these checks and of the saved file.", 0,
            [((b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0) for b in boxes],
            ("restore", True), "restore " + ("it" if n == 1 else "them"),
            [max(math.hypot(b[2] - b[0], b[3] - b[1]), 1e-12) for b in boxes])

    # 8. summary ------------------------------------------------------------------------
    red = 100.0 * (1.0 - rs["n_out"] / rs["n_in"]) if rs["n_in"] else 0.0
    add("summary", "info", "Result",
        f"{fmt_int(rs['n_in'])} → {plural(rs['n_out'], 'vertex', 'vertices')} (−{red:.1f}%), "
        f"{plural(rs['arcs'], 'arc')}. {plural(rs['outer'], 'outer outline')}, "
        f"{plural(rs['holes'], 'hole')}, {plural(rs['polylines'] - rs['closed'], 'open polyline')}.")

    order = {"fail": 0, "warn": 1, "ok": 2, "info": 3}
    items.sort(key=lambda it: order[it["status"]])
    score = max(0, 100 - sum(it["penalty"] for it in items))
    label = next(l for t, l in SCORE_LABELS if score >= t)
    tags = {"fail": "FAIL", "warn": "WARN", "ok": " OK ", "info": "INFO"}
    lines = [f"Quality score {score}/100 – {label}"]
    for it in items:
        pen = f" (-{it['penalty']})" if it["penalty"] else ""
        lines.append(f"  [{tags[it['status']]}] {it['title']}{pen}: {it['text']}")
    return {"score": score, "label": label, "items": items, "text": "\n".join(lines)}


def oriented_items(items, mode="outer_ccw", inner_first=True):
    """Copies of the items ready for export: closed outlines oriented
    (outer CCW + holes CW, or the opposite) and inner contours first."""
    out = []
    for it in items:
        x, y, b = it["x"], it["y"], it["b"]
        if it["closed"] and mode in ("outer_ccw", "outer_cw") and it.get("area"):
            hole = it.get("depth", 0) % 2 == 1
            want_ccw = (not hole) if mode == "outer_ccw" else hole
            if want_ccw != (it["area"] > 0):
                n = len(x)
                x = [x[0]] + x[:0:-1]
                y = [y[0]] + y[:0:-1]
                b = [-b[k] for k in range(n - 1, -1, -1)]
        d = dict(it)
        d["x"], d["y"], d["b"] = x, y, b
        out.append(d)
    if inner_first:
        out.sort(key=lambda d: (1 if d["closed"] else 0, -d.get("depth", 0)))
    return out


# =============================================================================
#  5. DXF writing
# =============================================================================

_R12_CHARS = set("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789$_-")


class _R12Names:
    """Strict DXF R12 names (as required by strict readers)."""

    def __init__(self):
        self.cache = {}
        self.used = set()

    def __call__(self, name):
        key = (name or "0").upper()
        if key in self.cache:
            return self.cache[key]
        s = "".join(ch if ch in _R12_CHARS else "_" for ch in key[:31]) or "0"
        base, i = s, 0
        while s in self.used:
            i += 1
            suf = str(i)
            s = base[:31 - len(suf)] + suf
        self.used.add(s)
        self.cache[key] = s
        return s


def _dxf_num(v):
    if v != v or math.isinf(v):
        v = 0.0
    s = f"{v:.10f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "", "-") else s


def _items_bbox(items, extra=()):
    xs, ys = [], []
    for it in items:
        xs.extend(it["x"])
        ys.extend(it["y"])
    for L, pts, c in extra:
        xs.extend(p[0] for p in pts)
        ys.extend(p[1] for p in pts)
    if not xs:
        return 0.0, 0.0, 0.0, 0.0
    return min(xs), min(ys), max(xs), max(ys)


def _arc_entity_params(x1, y1, x2, y2, b):
    cx, cy, r, th = bulge_center(x1, y1, x2, y2, b)
    a1 = math.degrees(math.atan2(y1 - cy, x1 - cx)) % 360.0
    a2 = math.degrees(math.atan2(y2 - cy, x2 - cx)) % 360.0
    if th < 0:
        a1, a2 = a2, a1
    return cx, cy, r, a1, a2


def write_dxf_r12(path, items, layer_colors=None, mode="polyline", ref_chains=None,
                  ref_layer="ORIGINAL_REFERENCE", out_layer=None):
    """Generic DXF R12 (AC1009): accepted by virtually every CAD/CAM.
    mode = "polyline" (POLYLINE with bulges) or "lines" (LINE + ARC)."""
    layer_colors = layer_colors or {}
    names = _R12Names()
    buf = []
    ent = []
    w = ent.append
    used_layers = {}

    def lay(name, color):
        n = names(name)
        used_layers.setdefault(n, color)
        return n

    for it in items:
        L = lay(out_layer or it["layer"], layer_colors.get(it["layer"], 7))
        xs, ys, bs, closed = it["x"], it["y"], it["b"], it["closed"]
        n = len(xs)
        if mode == "lines":
            segs = n if closed else n - 1
            for k in range(segs):
                k2 = (k + 1) % n
                b = bs[k]
                if b == 0.0:
                    w(f"  0\nLINE\n  8\n{L}\n 10\n{_dxf_num(xs[k])}\n 20\n{_dxf_num(ys[k])}\n 30\n0\n"
                      f" 11\n{_dxf_num(xs[k2])}\n 21\n{_dxf_num(ys[k2])}\n 31\n0\n")
                else:
                    cx, cy, r, a1, a2 = _arc_entity_params(xs[k], ys[k], xs[k2], ys[k2], b)
                    w(f"  0\nARC\n  8\n{L}\n 10\n{_dxf_num(cx)}\n 20\n{_dxf_num(cy)}\n 30\n0\n"
                      f" 40\n{_dxf_num(r)}\n 50\n{_dxf_num(a1)}\n 51\n{_dxf_num(a2)}\n")
        else:
            w(f"  0\nPOLYLINE\n  8\n{L}\n 66\n1\n 10\n0\n 20\n0\n 30\n0\n 70\n{1 if closed else 0}\n")
            for k in range(n):
                s = f"  0\nVERTEX\n  8\n{L}\n 10\n{_dxf_num(xs[k])}\n 20\n{_dxf_num(ys[k])}\n 30\n0\n"
                if bs[k] != 0.0 and (closed or k < n - 1):
                    s += f" 42\n{_dxf_num(bs[k])}\n"
                w(s)
            w(f"  0\nSEQEND\n  8\n{L}\n")
    if ref_chains:
        L = lay(ref_layer, 8)
        for layer, pts, closed in ref_chains:
            w(f"  0\nPOLYLINE\n  8\n{L}\n 66\n1\n 10\n0\n 20\n0\n 30\n0\n 70\n{1 if closed else 0}\n")
            for x, y in pts:
                w(f"  0\nVERTEX\n  8\n{L}\n 10\n{_dxf_num(x)}\n 20\n{_dxf_num(y)}\n 30\n0\n")
            w(f"  0\nSEQEND\n  8\n{L}\n")

    x0, y0, x1, y1 = _items_bbox(items, ref_chains or ())
    h = buf.append
    h("  0\nSECTION\n  2\nHEADER\n")
    h("  9\n$ACADVER\n  1\nAC1009\n  9\n$DWGCODEPAGE\n  3\nANSI_1252\n")
    h("  9\n$INSBASE\n 10\n0\n 20\n0\n 30\n0\n")
    h(f"  9\n$EXTMIN\n 10\n{_dxf_num(x0)}\n 20\n{_dxf_num(y0)}\n 30\n0\n")
    h(f"  9\n$EXTMAX\n 10\n{_dxf_num(x1)}\n 20\n{_dxf_num(y1)}\n 30\n0\n")
    h("  0\nENDSEC\n")
    h("  0\nSECTION\n  2\nTABLES\n")
    h("  0\nTABLE\n  2\nLTYPE\n 70\n1\n")
    h("  0\nLTYPE\n  2\nCONTINUOUS\n 70\n0\n  3\nSolid line\n 72\n65\n 73\n0\n 40\n0.0\n")
    h("  0\nENDTAB\n")
    if "0" not in used_layers:
        used_layers = dict([("0", 7)] + list(used_layers.items()))
    h(f"  0\nTABLE\n  2\nLAYER\n 70\n{len(used_layers)}\n")
    for name, col in used_layers.items():
        col = col if 1 <= abs(col) <= 255 else 7
        h(f"  0\nLAYER\n  2\n{name}\n 70\n0\n 62\n{abs(col)}\n  6\nCONTINUOUS\n")
    h("  0\nENDTAB\n")
    h("  0\nENDSEC\n")
    h("  0\nSECTION\n  2\nENTITIES\n")
    with open(path, "w", encoding="ascii", errors="replace", newline="\r\n") as fh:
        fh.write("".join(buf))
        fh.write("".join(ent))
        fh.write("  0\nENDSEC\n  0\nEOF\n")


def ezdxf_available():
    """True when the optional ezdxf library (needed only for R2010 output) is installed."""
    try:
        import importlib.util
        return importlib.util.find_spec("ezdxf") is not None
    except Exception:
        return False


def write_dxf_r2010(path, items, layer_colors=None, insunits=0, ref_chains=None,
                    ref_layer="ORIGINAL_REFERENCE", out_layer=None):
    """DXF R2010 with light polylines (LWPOLYLINE); needs the optional,
    open-source ezdxf library."""
    import ezdxf
    layer_colors = layer_colors or {}
    doc = ezdxf.new("R2010")
    if insunits:
        doc.header["$INSUNITS"] = int(insunits)
    msp = doc.modelspace()
    bad = set('<>/\\":;?*|=`')

    def lay(name, color):
        n = "".join("_" if ch in bad else ch for ch in (name or "0")).strip() or "0"
        if n not in doc.layers:
            doc.layers.add(n, color=color if 1 <= color <= 255 else 7)
        return n

    for it in items:
        L = lay(out_layer or it["layer"], layer_colors.get(it["layer"], 7))
        pts = [(x, y, b) for x, y, b in zip(it["x"], it["y"], it["b"])]
        if not it["closed"]:
            pts[-1] = (pts[-1][0], pts[-1][1], 0.0)
        msp.add_lwpolyline(pts, format="xyb", close=it["closed"], dxfattribs={"layer": L})
    if ref_chains:
        L = lay(ref_layer, 8)
        for layer, pts, closed in ref_chains:
            msp.add_lwpolyline(pts, format="xy", close=closed, dxfattribs={"layer": L})
    doc.saveas(path)


def write_output(path, fmt, result, joined=None, geom_layers=None, insunits=0,
                 include_reference=False, out_layer=None, orient="outer_ccw", inner_first=True):
    """fmt: 'r12' (POLYLINE with arcs), 'r12lines' (LINE + ARC) or 'r2010'
    (LWPOLYLINE, needs ezdxf). orient: 'keep' | 'outer_ccw' | 'outer_cw'."""
    colors = {k: v.get("color", 7) for k, v in (geom_layers or {}).items()}
    ref = joined.chains if (include_reference and joined is not None) else None
    items = oriented_items(result.items, orient, inner_first)
    if fmt == "r2010":
        write_dxf_r2010(path, items, colors, insunits, ref, out_layer=out_layer)
    else:
        write_dxf_r12(path, items, colors, "lines" if fmt == "r12lines" else "polyline",
                      ref, out_layer=out_layer)


# =============================================================================
#  6. Batch (command line)
# =============================================================================

def run_batch(a):
    t0 = time.time()
    doc = read_dxf(a.input)
    geom = extract_geometry(doc, a.plane, a.sampling)
    layers = set(s.strip() for s in a.layers.split(",")) if a.layers else None
    if a.join is None:
        x, why = suggest_join_tolerance(geom, layers)
        print(f"Join gap chosen automatically: {why}")
    else:
        x = a.join
    joined = join_geometry(geom, JoinOptions(
        tol=x, same_layer=not a.mix_layers, remove_duplicates=not a.keep_duplicates,
        smart_junctions=not a.no_smart_junctions, link_points=not a.no_points,
        points_mode=a.points, min_fragment=a.min_fragment, layers=layers))
    tol = a.tol if a.tol is not None else geom.diag * 1e-4
    limit = a.limit
    sopt = SimplifyOptions(eps=tol, algorithm=a.method, protect_corners=a.corner > 0,
                           corner_angle=a.corner, min_segment=a.min_seg > 0,
                           min_segment_len=a.min_seg, arcs=not a.no_arcs,
                           arc_max_radius=a.max_radius, band_locked=limit is not None,
                           band=limit or 0.0, fix_crossings=not a.no_fix_crossings)
    res = simplify_all(joined.chains, sopt)
    fmt = a.format
    if fmt == "r2010" and not ezdxf_available():
        print("ezdxf is not installed: writing DXF R12 instead (pip install ezdxf for R2010).")
        fmt = "r12"
    write_output(a.output, fmt, res, joined, doc.layers, doc.insunits, a.reference, a.out_layer,
                 a.orient.replace("-", "_"), not a.no_inner_first)
    s, js = res.stats, joined.stats
    u = UNIT_NAMES.get(doc.insunits, "")
    uu = f" {u}" if u else ""
    red = 100.0 * (1 - s["n_out"] / s["n_in"]) if s["n_in"] else 0.0
    print(f"{APP_NAME} {__version__}")
    print(f"  Read      {sum(geom.counts.values())} entities {dict(geom.counts)}")
    if geom.ignored:
        print(f"  Ignored   {dict(geom.ignored)}")
    for wmsg in geom.warnings:
        print(f"  Warning   {wmsg}")
    print(f"  Join      x = {fmt_num(x)}{uu}: {js['pieces'] + js['points']} elements -> {js['chains']} "
          f"polylines ({js['closed']} closed, {js['open']} open), {js['open_ends']} open ends, "
          f"{js['duplicates']} duplicates removed, endpoints moved <= {fmt_num(js['max_snap'])}{uu}")
    print(f"  Simplify  ±{fmt_num(s['eps'])}{uu}: {s['n_in']} -> {s['n_out']} vertices (-{red:.1f}%), "
          f"{s['arcs']} arcs")
    line = f"  Check     max deviation {fmt_num(s['maxdev'])}{uu}"
    if limit:
        line += (f", form tolerance ±{fmt_num(limit)}{uu}: "
                 f"{'OK' if s['maxdev'] <= limit * (1 + 1e-9) else 'EXCEEDED'}")
    print(line)
    print(f"  Topology  {s['outer']} outer + {s['holes']} holes, {s['crossings_fixed']} crossings fixed, "
          f"{len(s['crossings_original'])} crossings already in the drawing")
    print()
    print(quality_report(geom, joined, res, u)["text"])
    print()
    print(f"  Written   {a.output} ({fmt}) in {time.time() - t0:.2f} s")
    return 0


# =============================================================================
#  7. GUI (Tkinter)
# =============================================================================

try:
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox
    import tkinter.font as tkfont
except Exception:  # pragma: no cover - GUI not available
    tk = None

STAGE_EXTRACT, STAGE_JOIN, STAGE_SIMPLIFY = 1, 2, 3
PLANES = [("Auto", "auto"), ("XY (top)", "XY"), ("XZ (front)", "XZ"), ("YZ (side)", "YZ")]
METHODS = [("Douglas-Peucker", "dp"), ("Visvalingam-Whyatt", "vw"), ("None (filters only)", "none")]
FORMATS = [("DXF R12 · polylines (any CAD)", "r12"),
           ("DXF R12 · lines + arcs (simple CAM)", "r12lines"),
           ("DXF R2010 · light polylines (needs ezdxf)", "r2010")]
ORIENTS = [("Outer CCW, holes CW", "outer_ccw"), ("Outer CW, holes CCW", "outer_cw"),
           ("Keep as drawn", "keep")]
POINT_MODES = [("by proximity", "near"), ("in file order", "file")]

# side panel
UI_BG = "#eef0f3"
UI_CARD = "#ffffff"
UI_TEXT = "#111827"
UI_MUTED = "#6b7280"
UI_ACCENT = "#2563eb"
UI_BORDER = "#d5d9df"
UI_SOFT = "#f7f8fa"
UI_OK = "#15803d"
UI_WARN = "#b45309"
UI_ERR = "#dc2626"
# drawing (dark background, colour-blind friendly palette)
CV_BG = "#15171c"
CV_LINE = "#56b4e9"       # result: straight segments
CV_ARC = "#e69f00"        # result: arcs
CV_VERTEX = "#f5f5f5"
CV_ORIG = "#9aa0a6"       # original (dashed)
CV_BAND = "#1b4d43"       # tolerance band
CV_MAX = "#cc79a7"        # max deviation marker
CV_BAD = "#ff5a4e"        # open ends, unfixed crossings
CV_INFO = "#f0e442"       # crossings already in the drawing
CV_SELECT = "#ffffff"
CV_TEXT = "#d1d5db"
RAMP = [(0.0, (0x56, 0xb4, 0xe9)), (0.6, (0xf0, 0xe4, 0x42)), (1.0, (0xe6, 0x9f, 0x00))]
SETTINGS_FILE = os.path.join(os.path.expanduser("~"), ".dxf_polyline_optimizer2.json")


def ramp_color(r):
    """Deviation colour: 0 = on the original (sky blue) ... 1 = at the edge of the band (orange)."""
    r = max(0.0, min(1.0, r))
    for (t0, c0), (t1, c1) in zip(RAMP, RAMP[1:]):
        if r <= t1:
            f = (r - t0) / (t1 - t0) if t1 > t0 else 0.0
            return "#%02x%02x%02x" % tuple(int(a + (b - a) * f) for a, b in zip(c0, c1))
    return "#%02x%02x%02x" % RAMP[-1][1]


def _clip_runs(coords, x0, y0, x1, y1):
    """Split a screen polyline into runs clipped to a rectangle (Liang-Barsky)."""
    runs = []
    cur = []
    for k in range(0, len(coords) - 2, 2):
        ax, ay, bx, by = coords[k], coords[k + 1], coords[k + 2], coords[k + 3]
        dx, dy = bx - ax, by - ay
        t0, t1 = 0.0, 1.0
        ok = True
        for p, q in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):
            if p == 0:
                if q < 0:
                    ok = False
                    break
            else:
                t = q / p
                if p < 0:
                    if t > t1:
                        ok = False
                        break
                    t0 = max(t0, t)
                else:
                    if t < t0:
                        ok = False
                        break
                    t1 = min(t1, t)
        if not ok:
            if len(cur) >= 4:
                runs.append(cur)
            cur = []
            continue
        sx, sy = ax + t0 * dx, ay + t0 * dy
        ex, ey = ax + t1 * dx, ay + t1 * dy
        if not cur or t0 > 0.0:
            if len(cur) >= 4:
                runs.append(cur)
            cur = [sx, sy]
        cur.extend((ex, ey))
        if t1 < 1.0:
            runs.append(cur)
            cur = []
    if len(cur) >= 4:
        runs.append(cur)
    return runs


def _dist_to_polyline(x, y, pts, closed):
    best = INF
    n = len(pts)
    for k in range(n - 1 + (1 if closed and n > 2 else 0)):
        ax, ay = pts[k]
        bx, by = pts[(k + 1) % n]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        d = math.hypot(ax + t * dx - x, ay + t * dy - y)
        if d < best:
            best = d
    return best


class Tooltip:
    def __init__(self, widget, text, font=None, wrap=330):
        self.w = widget
        self.text = text
        self.font = font
        self.wrap = wrap
        self.tip = None
        self.job = None
        widget.bind("<Enter>", self._enter, add="+")
        widget.bind("<Leave>", self._leave, add="+")
        widget.bind("<ButtonPress>", self._leave, add="+")

    def _enter(self, _e):
        self.job = self.w.after(500, self._show)

    def _leave(self, _e):
        if self.job:
            self.w.after_cancel(self.job)
            self.job = None
        if self.tip:
            self.tip.destroy()
            self.tip = None

    def _show(self):
        x = self.w.winfo_rootx() + 10
        y = self.w.winfo_rooty() + self.w.winfo_height() + 6
        self.tip = tw = tk.Toplevel(self.w)
        tw.wm_overrideredirect(True)
        tw.wm_geometry(f"+{x}+{y}")
        tk.Label(tw, text=self.text, justify="left", bg="#111827", fg="#f9fafb",
                 wraplength=self.wrap, padx=9, pady=6, font=self.font).pack()


class Foldout:
    """'More options' section that opens and closes."""

    def __init__(self, parent, text, opened=False, on_toggle=None):
        self.text = text
        self.on_toggle = on_toggle
        self.frame = ttk.Frame(parent, style="Card.TFrame")
        self.frame.pack(fill="x", pady=(6, 0))
        self.btn = ttk.Button(self.frame, style="Link.TButton", width=0, command=self.toggle)
        self.btn.pack(anchor="w")
        self.body = ttk.Frame(self.frame, style="Card.TFrame")
        self.opened = not opened
        self.toggle()

    def toggle(self):
        self.opened = not self.opened
        self.btn.configure(text=("▾ " if self.opened else "▸ ") + self.text)
        if self.opened:
            self.body.pack(fill="x", padx=(14, 0), pady=(2, 0))
        else:
            self.body.pack_forget()
        if self.on_toggle:
            self.on_toggle()


class App:
    def __init__(self, root, initial_path=None):
        self.root = root
        self.settings = self._load_settings()
        self.doc = self.geom = self.joined = self.active = self.result = None
        self.path = None
        self.gen = 0
        self.jobs = 0
        self.loading = False
        self.dirty = None
        self.debounce = None
        self.q = queue.Queue()
        self.auto_join_pending = False
        self.first_fit = False
        self.layer_names = []
        self.vcx = self.vcy = 0.0
        self.scale = 1.0
        self.redraw_job = None
        self.drag = None
        self.orig_cache = []
        self.res_cache = []
        self.selected = []      # [("res" | "orig", chain index)]
        self.item_of = {}       # chain index -> index in res_cache
        self.removed = []       # polylines deleted by hand: (points, closed, gap x, group)
        self.del_group = 0
        self.note = ""
        self.issues = []
        self.focus = None
        self.show_pos = {}
        self.report = None
        self._slider_lock = False

        root.title(f"{APP_NAME} {__version__}")
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        try:
            gw, gh = (int(v) for v in self.settings.get("geometry", "").split("+")[0].split("x"))
        except ValueError:
            gw, gh = 1400, 880
        root.geometry(f"{min(gw, sw - 40)}x{min(gh, sh - 90)}")
        root.minsize(min(1040, sw - 40), min(620, sh - 90))
        root.configure(bg=UI_BG)
        try:
            self.ui = max(1.0, min(3.0, root.winfo_fpixels("1i") / 96.0))
        except tk.TclError:
            self.ui = 1.0
        self._fonts()
        self._styles()
        self._vars()
        self._defaults = {n: getattr(self, n).get() for n in self._PERSIST}
        self._build()
        self._apply_settings()
        root.protocol("WM_DELETE_WINDOW", self._on_close)
        root.after(60, self._poll)
        if initial_path:
            root.after(150, lambda: self.open_file(initial_path))

    # ------------------------------------------------------------------ setup
    def px(self, n):
        return int(round(n * self.ui))

    def _fonts(self):
        self.f_base = tkfont.nametofont("TkDefaultFont")
        if abs(self.f_base.cget("size")) < 10 and sys.platform.startswith("linux"):
            self.f_base.configure(size=10)
        size = abs(self.f_base.cget("size"))
        self.f_small = self.f_base.copy()
        self.f_small.configure(size=max(8, size - 1))
        self.f_bold = self.f_base.copy()
        self.f_bold.configure(weight="bold")
        self.f_step = self.f_base.copy()
        self.f_step.configure(weight="bold", size=size + 1)
        self.f_title = self.f_base.copy()
        self.f_title.configure(weight="bold", size=size + 3)
        self.f_score = self.f_base.copy()
        self.f_score.configure(weight="bold", size=size + 14)

    def _styles(self):
        st = ttk.Style(self.root)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure(".", background=UI_BG, foreground=UI_TEXT, font=self.f_base)
        st.configure("TFrame", background=UI_BG)
        st.configure("Card.TFrame", background=UI_CARD)
        st.configure("TLabel", background=UI_BG)
        st.configure("Card.TLabel", background=UI_CARD)
        st.configure("Muted.TLabel", background=UI_CARD, foreground=UI_MUTED, font=self.f_small)
        st.configure("Muted2.TLabel", background=UI_BG, foreground=UI_MUTED, font=self.f_small)
        st.configure("Stat.TLabel", background=UI_CARD, foreground="#374151", font=self.f_small)
        st.configure("Sub.TLabel", background=UI_CARD, foreground=UI_TEXT, font=self.f_bold)
        st.configure("Step.TLabel", background=UI_CARD, foreground=UI_TEXT, font=self.f_step)
        st.configure("StepStatus.TLabel", background=UI_CARD, foreground=UI_MUTED, font=self.f_small)
        st.configure("Bar.TLabel", background=UI_BG, foreground=UI_TEXT, font=self.f_bold)
        st.configure("Status.TLabel", background="#e2e5ea", foreground="#374151", font=self.f_small,
                     padding=(8, 3))
        st.configure("Card.TCheckbutton", background=UI_CARD)
        st.map("Card.TCheckbutton", background=[("active", UI_CARD)])
        st.configure("TCheckbutton", background=UI_BG)
        st.map("TCheckbutton", background=[("active", UI_BG)])
        st.configure("TRadiobutton", background=UI_BG)
        st.map("TRadiobutton", background=[("active", UI_BG)])
        st.configure("TButton", padding=(10, 4))
        st.configure("Accent.TButton", background=UI_ACCENT, foreground="white", bordercolor=UI_ACCENT,
                     focuscolor=UI_ACCENT, padding=(12, 5), font=self.f_bold)
        st.map("Accent.TButton", background=[("active", "#1d4ed8"), ("disabled", "#93c5fd")],
               foreground=[("disabled", "#eff6ff")])
        st.configure("Tool.TButton", padding=(8, 3))
        st.configure("Link.TButton", background=UI_CARD, foreground=UI_ACCENT, borderwidth=0,
                     relief="flat", padding=(0, 2), focuscolor=UI_CARD, font=self.f_small)
        st.map("Link.TButton", background=[("active", UI_CARD)], foreground=[("active", "#1d4ed8")])
        st.configure("Horizontal.TScale", background=UI_CARD)
        for name, col in (("Ok", "#16a34a"), ("Bad", "#ef4444")):
            st.configure(f"{name}.Horizontal.TProgressbar", troughcolor="#e5e7eb", background=col,
                         bordercolor="#e5e7eb", lightcolor=col, darkcolor=col)
        st.configure("TEntry", padding=(4, 2))
        st.configure("TCombobox", padding=(4, 2))

    def _vars(self):
        V = tk.StringVar
        B = tk.BooleanVar
        self.v_plane = V(value=PLANES[0][0])
        self.v_sampling = V(value="auto")
        self.v_join = V(value="0.01")
        self.v_autojoin = B(value=True)
        self.v_same_layer = B(value=True)
        self.v_dups = B(value=True)
        self.v_smart = B(value=True)
        self.v_points = B(value=True)
        self.v_points_mode = V(value=POINT_MODES[0][0])
        self.v_minfrag = V(value="0")
        self.v_tol = V(value="0.01")
        self.v_slider = tk.DoubleVar(value=500.0)
        self.v_arcs = B(value=True)
        self.v_corner = B(value=True)
        self.v_corner_ang = V(value="30")
        self.v_minseg = B(value=False)
        self.v_minseg_len = V(value="0.1")
        self.v_method = V(value=METHODS[0][0])
        self.v_rmax = V(value="auto")
        self.v_lock = B(value=False)
        self.v_limit = V(value="0.1")
        self.v_fix = B(value=True)
        self.v_fmt = V(value=FORMATS[0][0])
        self.v_orient = V(value=ORIENTS[0][0])
        self.v_inner_first = B(value=True)
        self.v_outlayer_on = B(value=False)
        self.v_outlayer = V(value="OPTIMIZED")
        self.v_ref = B(value=False)
        self.v_l_result = B(value=True)
        self.v_l_orig = B(value=False)
        self.v_l_issues = B(value=True)
        self.v_l_band = B(value=False)
        self.v_vertices = B(value=True)
        self.v_colorby = V(value="type")

    _PERSIST = ("v_plane", "v_sampling", "v_join", "v_autojoin", "v_same_layer", "v_dups", "v_smart",
                "v_points", "v_points_mode", "v_minfrag", "v_tol", "v_arcs", "v_corner",
                "v_corner_ang", "v_minseg", "v_minseg_len", "v_method", "v_rmax", "v_lock",
                "v_limit", "v_fix", "v_fmt", "v_orient", "v_inner_first",
                "v_outlayer_on", "v_outlayer", "v_ref", "v_l_result", "v_l_orig", "v_l_issues", "v_l_band",
                "v_vertices", "v_colorby")
    _CHOICES = {"v_plane": PLANES, "v_points_mode": POINT_MODES, "v_method": METHODS,
                "v_fmt": FORMATS, "v_orient": ORIENTS}

    # ------------------------------------------------------------------ layout
    def _build(self):
        root = self.root
        tb = ttk.Frame(root, padding=(10, 8, 10, 6))
        tb.pack(side="top", fill="x")
        ttk.Button(tb, text="Open DXF…", style="Accent.TButton", command=self.ask_open).pack(side="left")
        self.btn_save = ttk.Button(tb, text="Save optimized DXF…", command=self.ask_save, state="disabled")
        self.btn_save.pack(side="left", padx=(8, 0))
        self.lbl_file = ttk.Label(tb, text="No file open", foreground=UI_MUTED)
        self.lbl_file.pack(side="left", padx=14)
        ttk.Button(tb, text="Help", style="Tool.TButton", command=self.show_help).pack(side="right")
        ttk.Button(tb, text="Fit view", style="Tool.TButton", command=self.fit_view).pack(side="right",
                                                                                         padx=(0, 6))
        sb = ttk.Frame(root)
        sb.pack(side="bottom", fill="x")
        self.lbl_status = ttk.Label(sb, text="Open a DXF file to start (Ctrl+O).", style="Status.TLabel")
        self.lbl_status.pack(side="left", fill="x", expand=True)
        self.lbl_coords = ttk.Label(sb, text="", style="Status.TLabel", width=34, anchor="e")
        self.lbl_coords.pack(side="right")

        body = ttk.Frame(root)
        body.pack(fill="both", expand=True)
        side_outer = ttk.Frame(body, width=self.px(392))
        side_outer.pack(side="left", fill="y")
        side_outer.pack_propagate(False)
        self.side_canvas = tk.Canvas(side_outer, bg=UI_BG, highlightthickness=0, width=self.px(376))
        sbar = ttk.Scrollbar(side_outer, orient="vertical", command=self.side_canvas.yview)
        self.side_canvas.configure(yscrollcommand=sbar.set)
        sbar.pack(side="right", fill="y")
        self.side_canvas.pack(side="left", fill="both", expand=True)
        self.side = ttk.Frame(self.side_canvas)
        self.side_win = self.side_canvas.create_window(0, 0, anchor="nw", window=self.side)
        self.side.bind("<Configure>", lambda e: self.side_canvas.configure(
            scrollregion=self.side_canvas.bbox("all")))
        self.side_canvas.bind("<Configure>", lambda e: self.side_canvas.itemconfigure(
            self.side_win, width=e.width))
        self._build_side(self.side)

        view = ttk.Frame(body, padding=(0, 0, 8, 0))
        view.pack(side="left", fill="both", expand=True)
        self._build_layer_bar(view)
        self.inspector = tk.Label(view, text=INSPECT_HINT, bg="#23262e", fg="#e5e7eb", anchor="w",
                                  justify="left", padx=10, pady=5, font=self.f_small)
        self.inspector.pack(side="bottom", fill="x")
        self.canvas = tk.Canvas(view, bg=CV_BG, highlightthickness=1, highlightbackground=UI_BORDER,
                                cursor="crosshair")
        self.canvas.pack(fill="both", expand=True)
        c = self.canvas
        c.bind("<Configure>", lambda e: self.schedule_redraw(30))
        for b in ("1", "2"):
            c.bind(f"<ButtonPress-{b}>", self._press)
            c.bind(f"<B{b}-Motion>", self._drag_move)
            c.bind(f"<ButtonRelease-{b}>", self._release)
        c.bind("<Double-Button-1>", lambda e: self.fit_view())
        c.bind("<Motion>", self._motion)
        for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            root.bind_all(ev, self._wheel_router)
            root.bind_class("TCombobox", ev, self._wheel_router)
            root.bind_class("Listbox", ev, self._wheel_router)
        root.bind("<Control-o>", lambda e: self.ask_open())
        root.bind("<Control-s>", lambda e: self.ask_save())
        root.bind("<Escape>", lambda e: self.clear_focus())
        for key in ("<Delete>", "<BackSpace>", "<KP_Delete>"):
            root.bind(key, self._delete_key)
        for key in ("<Control-z>", "<Control-Z>", "<Command-z>"):
            try:
                root.bind(key, lambda e: self.undo_delete())
            except tk.TclError:          # Command exists only on some platforms
                pass
        root.bind("<KeyPress-f>", lambda e: None if isinstance(e.widget, (ttk.Entry, tk.Entry))
                  else self.fit_view())

    def _tip(self, w, text):
        Tooltip(w, text, self.f_small, self.px(340))
        return w

    def _step(self, parent, num, title, desc):
        outer = tk.Frame(parent, bg=UI_BORDER)
        outer.pack(fill="x", padx=(10, 6), pady=(10, 0))
        card = ttk.Frame(outer, style="Card.TFrame", padding=(12, 10, 12, 12))
        card.pack(fill="both", padx=1, pady=1)
        head = ttk.Frame(card, style="Card.TFrame")
        head.pack(fill="x")
        d = self.px(24)
        badge = tk.Canvas(head, width=d, height=d, bg=UI_CARD, highlightthickness=0)
        badge.create_oval(1, 1, d - 1, d - 1, fill=UI_ACCENT, outline=UI_ACCENT)
        badge.create_text(d / 2, d / 2, text=str(num), fill="white", font=self.f_bold)
        badge.pack(side="left")
        ttk.Label(head, text=title, style="Step.TLabel").pack(side="left", padx=(8, 0))
        status = ttk.Label(head, text="", style="StepStatus.TLabel")
        status.pack(side="right")
        ttk.Label(card, text=desc, style="Muted.TLabel", wraplength=self.px(332),
                  justify="left").pack(fill="x", pady=(5, 8))
        body = ttk.Frame(card, style="Card.TFrame")
        body.pack(fill="x")
        return body, status

    def _row(self, parent, pady=(3, 0)):
        r = ttk.Frame(parent, style="Card.TFrame")
        r.pack(fill="x", pady=pady)
        return r

    def _entry(self, parent, var, width=9, stage=STAGE_SIMPLIFY, cmd=None):
        e = ttk.Entry(parent, textvariable=var, width=width, justify="right")

        def go(_ev=None):
            if cmd:
                cmd()
            self.schedule(stage, 10)
        for ev in ("<Return>", "<KP_Enter>", "<FocusOut>"):
            e.bind(ev, go)
        return e

    def _check(self, parent, text, var, stage, cmd=None):
        def f():
            if cmd:
                cmd()
            self.schedule(stage, 10)
        return ttk.Checkbutton(parent, text=text, variable=var, style="Card.TCheckbutton", command=f)

    def _combo(self, parent, var, choices, width, stage, cmd=None):
        cb = ttk.Combobox(parent, textvariable=var, values=[c[0] for c in choices], state="readonly",
                          width=width)

        def f(_e=None):
            if cmd:
                cmd()
            if stage:
                self.schedule(stage, 10)
        cb.bind("<<ComboboxSelected>>", f)
        return cb

    def _unit(self, parent):
        l = ttk.Label(parent, text=self._units() or "", style="Muted.TLabel", width=4)
        self.unit_labels.append(l)
        return l

    def _build_side(self, side):
        self.unit_labels = []
        W = self.px(332)
        # 1 ------------------------------------------------------------- open
        b, self.st1 = self._step(side, 1, "Open",
                                 "Reads the whole drawing: lines, arcs, circles, ellipses, splines, "
                                 "polylines, points and blocks. Pick the layers to process.")
        self.lbl_import = ttk.Label(b, text="No file open yet.", style="Stat.TLabel", wraplength=W,
                                    justify="left")
        self.lbl_import.pack(fill="x")
        r = self._row(b, (8, 2))
        ttk.Label(r, text="Layers to process", style="Sub.TLabel").pack(side="left")
        ttk.Button(r, text="none", style="Link.TButton", width=0, command=lambda: self._layers_all(False)).pack(
            side="right")
        ttk.Label(r, text="·", style="Muted.TLabel").pack(side="right", padx=3)
        ttk.Button(r, text="all", style="Link.TButton", width=0, command=lambda: self._layers_all(True)).pack(
            side="right")
        lf = ttk.Frame(b, style="Card.TFrame")
        lf.pack(fill="x")
        self.lst_layers = tk.Listbox(lf, selectmode="multiple", height=3, exportselection=False,
                                     activestyle="none", relief="solid", borderwidth=1,
                                     highlightthickness=0, selectbackground="#dbeafe",
                                     selectforeground=UI_TEXT, font=self.f_small)
        ls = ttk.Scrollbar(lf, orient="vertical", command=self.lst_layers.yview)
        self.lst_layers.configure(yscrollcommand=ls.set)
        self.lst_layers.pack(side="left", fill="x", expand=True)
        ls.pack(side="left", fill="y")
        self.lst_layers.bind("<<ListboxSelect>>", lambda e: (self._layer_marks(),
                                                             self.schedule(STAGE_JOIN, 250)))
        self._tip(self.lst_layers, "Click to switch a layer on or off. Layers that are off or frozen "
                                   "in the drawing start switched off.")
        fo = Foldout(b, "More options", on_toggle=self._side_resized)
        r = self._row(fo.body)
        ttk.Label(r, text="Projection plane", style="Card.TLabel").pack(side="left")
        self._tip(self._combo(r, self.v_plane, PLANES, 12, STAGE_EXTRACT),
                  "Plane the outline is drawn on. Auto recognises outlines exported on XY, XZ or YZ "
                  "(typical of 3D exports).").pack(side="right")
        r = self._row(fo.body)
        ttk.Label(r, text="Curve sampling", style="Card.TLabel").pack(side="left")
        self._unit(r).pack(side="right")
        self._tip(self._entry(r, self.v_sampling, 8, STAGE_EXTRACT),
                  "Chord error used to read arcs, ellipses and splines. 'auto' = 1/100,000 of the "
                  "drawing size.").pack(side="right", padx=(0, 2))

        # 2 ------------------------------------------------------------- join
        b, self.st2 = self._step(side, 2, "Join",
                                 "Pieces whose endpoints are closer than the gap x are chained into "
                                 "continuous polylines. Ends that stay open get a red ring in the view.")
        r = self._row(b, (0, 0))
        ttk.Label(r, text="Gap x", style="Card.TLabel").pack(side="left")
        self._tip(self._entry(r, self.v_join, 10, STAGE_JOIN),
                  "Endpoints closer than x are joined (they meet at their middle point). "
                  "POINT entities are linked when they are closer than x.").pack(side="left", padx=(8, 2))
        self._unit(r).pack(side="left")
        self._tip(ttk.Button(r, text="Suggest", style="Tool.TButton", command=self.suggest_x),
                  "Looks at the gaps between free endpoints and proposes the x that closes them "
                  "without merging separate outlines.").pack(side="right")
        ttk.Checkbutton(b, text="Suggest x automatically when a file is opened",
                        variable=self.v_autojoin, style="Card.TCheckbutton").pack(anchor="w", pady=(4, 0))
        self.lbl_suggest = ttk.Label(b, text="", style="Muted.TLabel", wraplength=W, justify="left")
        self.lbl_suggest.pack(fill="x", pady=(2, 0))
        self.lbl_join = ttk.Label(b, text="", style="Stat.TLabel", wraplength=W, justify="left")
        self.lbl_join.pack(fill="x", pady=(4, 0))
        fo = Foldout(b, "More options", on_toggle=self._side_resized)
        self._tip(self._check(fo.body, "Only join pieces on the same layer", self.v_same_layer, STAGE_JOIN),
                  "Keeps, for example, visible edges and hidden lines apart.").pack(anchor="w")
        self._tip(self._check(fo.body, "Remove duplicate (overlapping) pieces", self.v_dups, STAGE_JOIN),
                  "3D exports often contain the same edge twice.").pack(anchor="w")
        self._tip(self._check(fo.body, "At T and X junctions go straight on", self.v_smart, STAGE_JOIN),
                  "Where 3 or more pieces meet, pairs the straightest continuations instead of "
                  "ending the polylines there.").pack(anchor="w")
        r = self._row(fo.body, (0, 0))
        self._tip(self._check(r, "Link POINT entities", self.v_points, STAGE_JOIN),
                  "Turns a sequence of points into a polyline (the step between points must be < x).").pack(
            side="left")
        self._combo(r, self.v_points_mode, POINT_MODES, 12, STAGE_JOIN).pack(side="right")
        r = self._row(fo.body)
        ttk.Label(r, text="Discard polylines shorter than", style="Card.TLabel").pack(side="left")
        self._unit(r).pack(side="right")
        self._tip(self._entry(r, self.v_minfrag, 7, STAGE_JOIN),
                  "Removes small debris after joining. 0 = keep everything.").pack(side="right", padx=(0, 2))

        # 3 ------------------------------------------------------------- simplify
        b, self.st3 = self._step(side, 3, "Simplify",
                                 "Removes vertices while the result stays inside a tolerance band (±) "
                                 "around the joined outline. Slide right for a lighter drawing.")
        r = self._row(b, (0, 0))
        self.lbl_fine = ttk.Label(r, text="◂ precise", style="Muted.TLabel")
        self.lbl_fine.pack(side="left")
        self.lbl_coarse = ttk.Label(r, text="light ▸", style="Muted.TLabel")
        self.lbl_coarse.pack(side="right")
        self.slider = ttk.Scale(b, from_=0, to=1000, orient="horizontal", variable=self.v_slider,
                                command=self._slider_moved)
        self.slider.pack(fill="x")
        r = self._row(b, (4, 2))
        ttk.Label(r, text="Tolerance ±", style="Card.TLabel").pack(side="left")
        self.e_tol = self._entry(r, self.v_tol, 10, STAGE_SIMPLIFY, cmd=self._tol_typed)
        self._tip(self.e_tol, "Half width of the band: no point of the result is farther than this "
                              "from the original.").pack(side="left", padx=(8, 2))
        self._unit(r).pack(side="left")
        self.lbl_cap = ttk.Label(r, text="", style="Muted.TLabel")
        self.lbl_cap.pack(side="right")
        r = self._row(b, (2, 0))
        cb = ttk.Checkbutton(r, text="Show the band in the view", variable=self.v_l_band,
                             style="Card.TCheckbutton", command=self._band_toggled)
        cb.pack(side="left")
        sw = tk.Canvas(r, width=self.px(46), height=self.px(18), bg=CV_BG, highlightthickness=0)
        sw.pack(side="left", padx=(6, 0))
        self._legend(sw, "band")
        self._tip(cb, "Draws the ± band (green) around the original and marks the point of largest "
                      "distance: the result never leaves the band. Same switch as 'Tolerance band' "
                      "above the drawing.")
        r = self._row(b, (2, 0))
        self._tip(self._check(r, "Form tolerance limit  ±", self.v_lock, STAGE_SIMPLIFY,
                              cmd=self._lock_changed),
                  "The largest deviation from the original that your drawing allows. When it is on, "
                  "the tolerance and the slider cannot go beyond it and the check in step 4 compares "
                  "the result with it.").pack(side="left")
        self.e_limit = self._entry(r, self.v_limit, 7, STAGE_SIMPLIFY, cmd=self._lock_changed)
        self.e_limit.pack(side="left", padx=(4, 2))
        self._unit(r).pack(side="left")
        g = ttk.Frame(b, style="Card.TFrame")
        g.pack(fill="x", pady=(8, 0))
        g.columnconfigure(0, weight=1)
        cb = self._check(g, "Detect arcs", self.v_arcs, STAGE_SIMPLIFY)
        cb.grid(row=0, column=0, sticky="w")
        self._tip(cb, "Replaces runs of segments with true arcs when they fit inside the band. "
                      "The biggest saving: a fillet made of 50 segments becomes one arc; splines "
                      "become arcs too.")
        ttk.Label(g, text="biggest saving", style="Muted.TLabel").grid(row=0, column=1, columnspan=2,
                                                                       sticky="e")
        cb = self._check(g, "Keep sharp corners above", self.v_corner, STAGE_SIMPLIFY)
        cb.grid(row=1, column=0, sticky="w")
        self._tip(cb, "Corners that turn more than this angle stay exact vertices: they are never "
                      "rounded or cut.")
        self._entry(g, self.v_corner_ang, 6, STAGE_SIMPLIFY).grid(row=1, column=1, sticky="e", padx=(4, 2))
        ttk.Label(g, text="°", style="Muted.TLabel", width=4).grid(row=1, column=2, sticky="w")
        cb = self._check(g, "Merge segments shorter than", self.v_minseg, STAGE_SIMPLIFY)
        cb.grid(row=2, column=0, sticky="w")
        self._tip(cb, "Removes tiny segments, but only where the result stays inside the band.")
        self._entry(g, self.v_minseg_len, 6, STAGE_SIMPLIFY).grid(row=2, column=1, sticky="e", padx=(4, 2))
        self._unit(g).grid(row=2, column=2, sticky="w")
        self.lbl_simp = ttk.Label(b, text="", style="Stat.TLabel", wraplength=W, justify="left")
        self.lbl_simp.pack(fill="x", pady=(6, 0))
        fo = Foldout(b, "More options", on_toggle=self._side_resized)
        r = self._row(fo.body)
        ttk.Label(r, text="Method", style="Card.TLabel").pack(side="left")
        self._tip(self._combo(r, self.v_method, METHODS, 20, STAGE_SIMPLIFY),
                  "Douglas-Peucker: classic and robust. Visvalingam-Whyatt: drops the smallest details "
                  "first (smoother shapes). Both always stay inside the band.").pack(side="right")
        r = self._row(fo.body)
        ttk.Label(r, text="Largest arc radius", style="Card.TLabel").pack(side="left")
        self._unit(r).pack(side="right")
        self._tip(self._entry(r, self.v_rmax, 8, STAGE_SIMPLIFY),
                  "Arcs bigger than this become straight segments. 'auto' = 10 × drawing size.").pack(
            side="right", padx=(0, 2))
        self._tip(self._check(fo.body, "Repair crossings created by simplifying", self.v_fix,
                              STAGE_SIMPLIFY),
                  "Two outlines closer than twice the tolerance could cross after simplifying. Where "
                  "that happens the tolerance is lowered locally until the crossing is gone. Crossings "
                  "that are already in the drawing are kept.").pack(anchor="w", pady=(4, 0))

        # 4 ------------------------------------------------------------- check
        b, self.st4 = self._step(side, 4, "Check",
                                 "A report card of the result: 100 means ready for CAD, every warning "
                                 "takes some points off. Use 'show' to find it in the drawing.")
        card = tk.Frame(b, bg=UI_SOFT, highlightthickness=1, highlightbackground=UI_BORDER)
        card.pack(fill="x")
        self.lbl_score = tk.Label(card, text="–", font=self.f_score, bg=UI_SOFT, fg=UI_MUTED, width=3)
        self.lbl_score.pack(side="left", padx=(10, 4), pady=6)
        right = tk.Frame(card, bg=UI_SOFT)
        right.pack(side="left", fill="x", expand=True, pady=8, padx=(0, 12))
        self.lbl_score_label = tk.Label(right, text="Open a file to check it", font=self.f_bold, bg=UI_SOFT,
                                        fg=UI_TEXT, anchor="w")
        self.lbl_score_label.pack(fill="x")
        self.score_bar = tk.Canvas(right, height=self.px(8), bg=UI_SOFT, highlightthickness=0)
        self.score_bar.pack(fill="x", pady=(5, 3))
        self.score_bar.bind("<Configure>", lambda e: self._draw_score_bar())
        self.lbl_score_sub = tk.Label(right, text="", font=self.f_small, bg=UI_SOFT, fg=UI_MUTED, anchor="w")
        self.lbl_score_sub.pack(fill="x")
        self._tip(card, "100 = ready for CAD. Points taken off: accuracy beyond the form tolerance 40, "
                        "crossings created by simplifying 30, gaps 5 each (max 30), crossings in the "
                        "drawing 2 each, very short segments 1 each, tiny polylines 2 each (max 10 each).")
        self.checks_frame = ttk.Frame(b, style="Card.TFrame")
        self.checks_frame.pack(fill="x", pady=(4, 0))
        r = self._row(b, (8, 0))
        self._tip(ttk.Button(r, text="copy report", style="Link.TButton", width=0, command=self.copy_report),
                  "Copies the report as plain text, e.g. to paste it in an e-mail or a job sheet.").pack(
            side="right")

        # 5 ------------------------------------------------------------- export
        b, self.st5 = self._step(side, 5, "Export",
                                 "Writes a clean, light DXF that any CAD or CAM can read.")
        g = ttk.Frame(b, style="Card.TFrame")
        g.pack(fill="x")
        g.columnconfigure(1, weight=1)
        ttk.Label(g, text="Format", style="Card.TLabel").grid(row=0, column=0, sticky="w", pady=2)
        self._tip(self._combo(g, self.v_fmt, FORMATS, 30, None),
                  "R12 polylines: read by virtually every CAD/CAM program; many convert them to "
                  "light polylines when they open the file. Lines + arcs: for CAM software that "
                  "cannot read arcs inside polylines. R2010: native light polylines, needs the "
                  "open-source ezdxf library (pip install ezdxf).").grid(
            row=0, column=1, sticky="ew", padx=(8, 0), pady=2)
        ttk.Label(g, text="Direction", style="Card.TLabel").grid(row=1, column=0, sticky="w", pady=2)
        self._tip(self._combo(g, self.v_orient, ORIENTS, 30, None),
                  "Direction of closed outlines. A consistent direction helps CAM tool paths and "
                  "offsets.").grid(row=1, column=1, sticky="ew", padx=(8, 0), pady=2)
        self._tip(ttk.Checkbutton(b, text="Write inner contours first (cutting order)",
                                  variable=self.v_inner_first, style="Card.TCheckbutton"),
                  "Holes and inner details come before the outline that contains them: the usual "
                  "order for laser, plasma and CNC.").pack(anchor="w", pady=(4, 0))
        r = self._row(b)
        ttk.Checkbutton(r, text="Put everything on one layer:", variable=self.v_outlayer_on,
                        style="Card.TCheckbutton").pack(side="left")
        ttk.Entry(r, textvariable=self.v_outlayer, width=14).pack(side="right")
        self._tip(ttk.Checkbutton(b, text="Also write the original, for comparison",
                                  variable=self.v_ref, style="Card.TCheckbutton"),
                  "Adds the joined input on the layer ORIGINAL_REFERENCE, to compare in your CAD.").pack(anchor="w", pady=(2, 0))
        self.btn_save2 = ttk.Button(b, text="Save optimized DXF…", style="Accent.TButton",
                                    command=self.ask_save, state="disabled")
        self.btn_save2.pack(fill="x", pady=(10, 0))
        r = ttk.Frame(side)
        r.pack(fill="x", padx=(10, 6), pady=(10, 14))
        self._tip(ttk.Button(r, text="Reset all settings", style="Tool.TButton",
                             command=self.reset_defaults),
                  "Back to the default values.").pack(side="right")

    def _side_resized(self):
        self.root.after_idle(lambda: self.side_canvas.configure(scrollregion=self.side_canvas.bbox("all")))

    def _build_layer_bar(self, parent):
        bar = ttk.Frame(parent, padding=(2, 2, 2, 2))
        bar.pack(side="top", fill="x")
        ttk.Label(bar, text="Layers", style="Bar.TLabel").pack(side="left", padx=(0, 10))
        for text, var, kind, tip in (
                ("Result", self.v_l_result, "result",
                 "The simplified polylines: the work in progress."),
                ("Original", self.v_l_orig, "original",
                 "The joined drawing before simplification (dashed)."),
                ("Tolerance band", self.v_l_band, "band",
                 "The ± band around the original (green) and the point of largest distance. "
                 "The result always stays inside the band."),
                ("Issues", self.v_l_issues, "issues",
                 "Red rings: open ends. Red crosses: crossings not fixed. Yellow diamonds: "
                 "crossings already in the drawing.")):
            f = ttk.Frame(bar)
            f.pack(side="left", padx=(0, 16))
            cb = ttk.Checkbutton(f, text=text, variable=var,
                                 command=self._band_toggled if kind == "band" else self.redraw)
            cb.pack(side="left")
            lc = tk.Canvas(f, width=self.px(46), height=self.px(18), bg=CV_BG, highlightthickness=0)
            lc.pack(side="left", padx=(4, 0))
            self._legend(lc, kind)
            self._tip(cb, tip)
            self._tip(lc, tip)
        bar2 = ttk.Frame(parent, padding=(2, 0, 2, 4))
        bar2.pack(side="top", fill="x")
        ttk.Label(bar2, text="Result display:", style="Muted2.TLabel").pack(side="left")
        ttk.Checkbutton(bar2, text="vertices", variable=self.v_vertices, command=self.redraw).pack(
            side="left", padx=(6, 12))
        ttk.Label(bar2, text="colour by", style="Muted2.TLabel").pack(side="left")
        ttk.Radiobutton(bar2, text="type (line / arc)", value="type", variable=self.v_colorby,
                        command=self.redraw).pack(side="left", padx=(6, 0))
        rb = ttk.Radiobutton(bar2, text="distance from the original", value="deviation",
                             variable=self.v_colorby, command=self.redraw)
        rb.pack(side="left", padx=(6, 0))
        self._tip(rb, "Blue = on the original, yellow = half the tolerance, orange = at the edge of the "
                      "tolerance band.")

    def _legend(self, c, kind):
        s = self.ui
        h = 18 * s
        m = h / 2
        if kind == "result":
            c.create_line(4 * s, m, 20 * s, m, fill=CV_LINE, width=2)
            c.create_arc(18 * s, 3 * s, 38 * s, 23 * s, start=90, extent=90, style="arc", outline=CV_ARC,
                         width=2)
            c.create_rectangle(18 * s, m - 2, 18 * s + 4, m + 2, outline=CV_VERTEX, fill=CV_BG)
        elif kind == "original":
            c.create_line(4 * s, m, 42 * s, m, fill=CV_ORIG, width=1, dash=(4, 3))
        elif kind == "band":
            c.create_line(9 * s, m, 37 * s, m, fill=CV_BAND, width=12 * s, capstyle="round")
            c.create_line(5 * s, m, 41 * s, m, fill=CV_ORIG, width=1, dash=(3, 2))
        elif kind == "issues":
            c.create_oval(4 * s, m - 5 * s, 14 * s, m + 5 * s, outline=CV_BAD, width=2)
            c.create_line(19 * s, m - 4 * s, 27 * s, m + 4 * s, fill=CV_BAD, width=2)
            c.create_line(19 * s, m + 4 * s, 27 * s, m - 4 * s, fill=CV_BAD, width=2)
            c.create_polygon(37 * s, m - 5 * s, 42 * s, m, 37 * s, m + 5 * s, 32 * s, m, outline=CV_INFO,
                             fill="", width=2)

    # ---------------------------------------------------------------- settings
    def _load_settings(self):
        try:
            with open(SETTINGS_FILE, "r", encoding="utf-8") as fh:
                return json.load(fh)
        except Exception:
            return {}

    def _apply_settings(self):
        vals = self.settings.get("vars", {})
        for name in self._PERSIST:
            if name not in vals:
                continue
            choices = self._CHOICES.get(name)
            if choices and vals[name] not in [c[0] for c in choices]:
                continue
            try:
                getattr(self, name).set(vals[name])
            except (tk.TclError, ValueError):
                pass
        self._sync_slider_from_tol()

    def _on_close(self):
        try:
            data = {"vars": {n: getattr(self, n).get() for n in self._PERSIST},
                    "geometry": self.root.geometry(), "lastdir": self.settings.get("lastdir", "")}
            with open(SETTINGS_FILE, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=1)
        except Exception:
            pass
        self.root.destroy()

    def reset_defaults(self):
        for n, v in self._defaults.items():
            getattr(self, n).set(v)
        self._sync_slider_from_tol()
        self.schedule(STAGE_EXTRACT, 10)
        self.redraw()

    # ---------------------------------------------------------------- params
    def _num(self, var, what, allow_zero=False):
        try:
            v = parse_num(var.get())
        except ValueError:
            raise ValueError(f"'{var.get()}' is not a valid number for {what}.")
        if not math.isfinite(v) or v < 0 or (v == 0 and not allow_zero):
            raise ValueError(f"{what} must be a positive number.")
        return v

    def _limit(self):
        return self._num(self.v_limit, "the form tolerance limit")

    def _selected_layers(self):
        if not self.layer_names:
            return None
        sel = set(self.lst_layers.curselection())
        if len(sel) == len(self.layer_names):
            return None
        return set(self.layer_names[i] for i in sel)

    def _collect(self):
        P = {"plane": dict(PLANES).get(self.v_plane.get(), "auto")}
        sv = self.v_sampling.get().strip().lower()
        P["precision"] = None if sv in ("", "auto", "a") else self._num(self.v_sampling, "curve sampling")
        P["join"] = JoinOptions(
            tol=self._num(self.v_join, "the gap x"), same_layer=self.v_same_layer.get(),
            remove_duplicates=self.v_dups.get(), smart_junctions=self.v_smart.get(),
            link_points=self.v_points.get(),
            points_mode=dict(POINT_MODES).get(self.v_points_mode.get(), "near"),
            min_fragment=self._num(self.v_minfrag, "the shortest polyline", allow_zero=True),
            layers=self._selected_layers())
        rv = self.v_rmax.get().strip().lower()
        locked = self.v_lock.get()
        P["simp"] = SimplifyOptions(
            eps=self._num(self.v_tol, "the tolerance"),
            algorithm=dict(METHODS).get(self.v_method.get(), "dp"),
            protect_corners=self.v_corner.get(),
            corner_angle=self._num(self.v_corner_ang, "the corner angle"),
            min_segment=self.v_minseg.get(),
            min_segment_len=self._num(self.v_minseg_len, "the shortest segment", allow_zero=True),
            arcs=self.v_arcs.get(),
            arc_max_radius=0.0 if rv in ("", "auto", "a") else self._num(self.v_rmax, "the arc radius"),
            band_locked=locked, band=self._limit() if locked else 0.0,
            fix_crossings=self.v_fix.get())
        return P

    # ---------------------------------------------------------------- slider
    def _tol_range(self):
        diag = self.geom.diag if self.geom else 100.0
        lo = diag * 1e-6
        hi = diag * 0.02
        if self.v_lock.get():
            try:
                hi = self._limit()
            except ValueError:
                pass
        if hi <= lo:
            lo = hi / 1000.0
        return lo, hi

    def _slider_moved(self, _v=None):
        if self._slider_lock:
            return
        lo, hi = self._tol_range()
        self.v_tol.set(fmt_num(lo * (hi / lo) ** (self.v_slider.get() / 1000.0)))
        self.schedule(STAGE_SIMPLIFY, 180)

    def _sync_slider_from_tol(self):
        lo, hi = self._tol_range()
        try:
            e = min(max(parse_num(self.v_tol.get()), lo), hi)
        except ValueError:
            e = hi
        self._slider_lock = True
        self.v_slider.set(1000.0 * math.log(e / lo) / math.log(hi / lo) if hi > lo else 1000.0)
        self._slider_lock = False
        u = self._units()
        self.lbl_fine.configure(text=f"◂ precise   {fmt_num(lo)} {u}".rstrip())
        self.lbl_coarse.configure(text=f"{fmt_num(hi)} {u}   light ▸" if not self.v_lock.get()
                                  else f"{fmt_num(hi)} {u}   = form limit ▸")
        self.lbl_cap.configure(text="capped by the limit" if self.v_lock.get() else "")

    def _tol_typed(self):
        try:
            e = parse_num(self.v_tol.get())
        except ValueError:
            return
        if self.v_lock.get():
            try:
                d = self._limit()
                if e > d:
                    self.v_tol.set(fmt_num(d))
            except ValueError:
                pass
        self._sync_slider_from_tol()

    def _lock_changed(self):
        self._tol_typed()

    def _units(self):
        if self.doc is None:
            return ""
        return UNIT_NAMES.get(self.doc.insunits, "")

    # ---------------------------------------------------------------- jobs
    def schedule(self, stage, delay=200):
        if self.doc is None:
            return
        self.dirty = stage if self.dirty is None else min(self.dirty, stage)
        if self.debounce:
            self.root.after_cancel(self.debounce)
        self.debounce = self.root.after(delay, self._start_job)

    def _start_job(self):
        self.debounce = None
        if self.doc is None or self.dirty is None or self.loading or self.jobs > 0:
            return
        try:
            P = self._collect()
        except ValueError as ex:
            self._status(str(ex), error=True)
            self.dirty = None
            return
        stage = self.dirty
        self.dirty = None
        P["auto_join"] = self.auto_join_pending
        P["units"] = self._units()
        P["removed"] = list(self.removed)
        self.auto_join_pending = False
        self.jobs += 1
        self._status("Working…")
        self._cursor()
        args = (self.gen, stage, P, self.doc, self.geom, self.joined)
        threading.Thread(target=self._worker, args=args, daemon=True).start()

    def _worker(self, gen, stage, P, doc, geom, joined):
        try:
            t0 = time.time()
            suggestion = None
            if stage <= STAGE_EXTRACT or geom is None:
                geom = extract_geometry(doc, P["plane"], P["precision"])
                joined = None
            if P.get("auto_join"):
                suggestion = suggest_join_tolerance(geom, P["join"].layers)
                P["join"].tol = suggestion[0]
            if stage <= STAGE_JOIN or joined is None:
                joined = join_geometry(geom, P["join"])
            active = joined
            removed = P.get("removed")
            if removed:
                reach = (2.0 * max([joined.stats.get("tol", 0.0)] + [r[2] for r in removed]) +
                         geom.precision + geom.diag * 1e-9)
                active = drop_chains(joined, [(r[0], r[1]) for r in removed], reach)
            result = simplify_all(active.chains, P["simp"])
            result.report = quality_report(geom, active, result, P.get("units", ""))
            self.q.put(("done", gen, geom, joined, active, result, suggestion, time.time() - t0,
                        P["join"].layers))
        except Exception:
            self.q.put(("error", gen, traceback.format_exc()))

    def _loader(self, gen, path):
        try:
            self.q.put(("loaded", gen, read_dxf(path), path))
        except Exception as ex:
            msg = str(ex) if isinstance(ex, (DXFError, OSError)) else traceback.format_exc()
            self.q.put(("loaderror", gen, msg))

    def _poll(self):
        try:
            while True:
                self._handle(self.q.get_nowait())
        except queue.Empty:
            pass
        self.root.after(60, self._poll)

    def _handle(self, msg):
        kind, gen = msg[0], msg[1]
        if kind in ("done", "error"):
            self.jobs = max(0, self.jobs - 1)
        elif kind in ("loaded", "loaderror") and gen == self.gen:
            self.loading = False
        self._cursor()
        if gen != self.gen:
            if kind in ("done", "error") and self.dirty is not None:
                self._start_job()
            return
        if kind == "loaded":
            _, _, doc, path = msg
            self.doc = doc
            self.path = path
            self.geom = self.joined = self.active = self.result = None
            self.selected = []
            self.removed = []
            self.note = ""
            self.focus = None
            self.issues = []
            self.lbl_file.configure(text=os.path.basename(path), foreground=UI_TEXT)
            self.root.title(f"{os.path.basename(path)} – {APP_NAME}")
            for l in self.unit_labels:
                l.configure(text=self._units())
            self.layer_names = []
            self.lst_layers.delete(0, "end")
            self.st5.configure(text="")
            self.auto_join_pending = self.v_autojoin.get()
            self.first_fit = True
            self.schedule(STAGE_EXTRACT, 1)
        elif kind == "loaderror":
            self._status("The file could not be read.", error=True)
            messagebox.showerror(APP_NAME, f"The file could not be read:\n\n{msg[2]}")
        elif kind == "done":
            _, _, geom, joined, active, result, suggestion, dt, joined_layers = msg
            geom_changed = geom is not self.geom
            chains_changed = ([id(c[1]) for c in active.chains] !=
                              [id(c[1]) for c in (self.active.chains if self.active else [])])
            self.geom, self.joined, self.active, self.result = geom, joined, active, result
            if suggestion is not None:
                self.v_join.set(fmt_num(suggestion[0]))
                self.lbl_suggest.configure(text=suggestion[1])
            if geom_changed:
                self._fill_layers(geom)
                if self._selected_layers() != joined_layers:
                    self.dirty = STAGE_JOIN if self.dirty is None else min(self.dirty, STAGE_JOIN)
                lo, hi = self._tol_range()
                try:
                    e = parse_num(self.v_tol.get())
                    if e < lo or e > hi:
                        self.v_tol.set(fmt_num(min(max(e, lo), hi)))
                        self.dirty = STAGE_SIMPLIFY if self.dirty is None else self.dirty
                except ValueError:
                    pass
                self._sync_slider_from_tol()
            if chains_changed:
                self._cache_orig()
                self.selected = []
            self.focus = None
            self.show_pos = {}
            self._cache_res()
            self._build_issues()
            self._update_stats(dt)
            if self.first_fit:
                self.first_fit = False
                self.fit_view()
            else:
                self.redraw()
            self.btn_save.configure(state="normal")
            self.btn_save2.configure(state="normal")
            if self.dirty is not None:
                self._start_job()
        elif kind == "error":
            self._status("Unexpected error while computing (details in the window).", error=True)
            messagebox.showerror(APP_NAME, "Unexpected error:\n\n" + msg[2][-2500:])

    def _cursor(self):
        self.root.configure(cursor="watch" if (self.jobs > 0 or self.loading) else "")

    def _status(self, text, error=False):
        self.lbl_status.configure(text=text, foreground=UI_ERR if error else "#374151")

    # ---------------------------------------------------------------- file
    def ask_open(self):
        p = filedialog.askopenfilename(
            title="Open DXF", initialdir=self.settings.get("lastdir") or os.getcwd(),
            filetypes=[("DXF drawings", "*.dxf *.DXF"), ("All files", "*.*")])
        if p:
            self.open_file(p)

    def open_file(self, path):
        self.settings["lastdir"] = os.path.dirname(os.path.abspath(path))
        self.gen += 1
        self.loading = True
        self.dirty = None
        self._status(f"Reading {os.path.basename(path)}…")
        self._cursor()
        threading.Thread(target=self._loader, args=(self.gen, path), daemon=True).start()

    def ask_save(self):
        if self.result is None:
            return
        fmt = dict(FORMATS).get(self.v_fmt.get(), "r12")
        if fmt == "r2010" and not ezdxf_available():
            messagebox.showwarning(APP_NAME, "DXF R2010 output needs the open-source ezdxf library:\n\n"
                                   "    pip install ezdxf\n\nMeanwhile you can save as DXF R12: most CAD "
                                   "programs turn its polylines into light polylines when they open it.")
            return
        base = os.path.splitext(os.path.basename(self.path or "output.dxf"))[0]
        p = filedialog.asksaveasfilename(
            title="Save optimized DXF", defaultextension=".dxf",
            initialdir=self.settings.get("lastdir") or os.getcwd(),
            initialfile=f"{base}_optimized.dxf", filetypes=[("DXF drawings", "*.dxf")])
        if not p:
            return
        try:
            out_layer = self.v_outlayer.get().strip() if self.v_outlayer_on.get() else None
            write_output(p, fmt, self.result, self.active, self.doc.layers, self.doc.insunits,
                         self.v_ref.get(), out_layer or None,
                         dict(ORIENTS).get(self.v_orient.get(), "outer_ccw"), self.v_inner_first.get())
        except Exception as ex:
            messagebox.showerror(APP_NAME, f"The file could not be written:\n\n{ex}")
            return
        s = self.result.stats
        kb = os.path.getsize(p) / 1024.0
        u = self._units()
        self.st5.configure(text="saved ✓", foreground=UI_OK)
        self._status(f"Saved {os.path.basename(p)} · {s['polylines']} polylines · "
                     f"{fmt_int(s['n_out'])} vertices · {kb:.1f} KB")
        messagebox.showinfo(APP_NAME, f"Saved:\n{p}\n\n{s['polylines']} polylines, "
                            f"{fmt_int(s['n_out'])} vertices, {s['arcs']} arcs\n"
                            f"Max deviation {fmt_num(s['maxdev'])} {u}\nSize {kb:.1f} KB")

    def _fill_layers(self, geom):
        L = self.lst_layers
        prev = None
        if self.layer_names:
            prev = set(self.layer_names[i] for i in L.curselection())
        L.delete(0, "end")
        counts = geom.layer_counts
        names = sorted(counts) or sorted(self.doc.layers)
        self.layer_names = names
        self.layer_texts = []
        for i, n in enumerate(names):
            info = self.doc.layers.get(n, {})
            off = info.get("off") or info.get("frozen")
            self.layer_texts.append(f"{n}   ·   {plural(counts.get(n, 0), 'object')}" +
                                    ("   (off in the drawing)" if off else ""))
            L.insert("end", self.layer_texts[-1])
            if (n in prev) if prev is not None else (not off or len(names) == 1):
                L.selection_set(i)
        if not L.curselection():
            L.selection_set(0, "end")
        L.configure(height=min(6, max(2, len(names))))
        self._layer_marks()

    def _layer_marks(self):
        """Prefix a check mark to the layers that are processed."""
        L = self.lst_layers
        sel = set(L.curselection())
        top = L.yview()[0]
        for i, base in enumerate(getattr(self, "layer_texts", [])):
            L.delete(i)
            L.insert(i, ("✓  " if i in sel else "     ") + base)
            if i in sel:
                L.selection_set(i)
        L.yview_moveto(top)

    def _layers_all(self, on):
        if not self.layer_names:
            return
        if on:
            self.lst_layers.selection_set(0, "end")
        else:
            self.lst_layers.selection_clear(0, "end")
        self._layer_marks()
        self.schedule(STAGE_JOIN, 10)

    def suggest_x(self):
        if self.geom is None:
            return
        x, why = suggest_join_tolerance(self.geom, self._selected_layers())
        self.v_join.set(fmt_num(x))
        self.lbl_suggest.configure(text=why)
        self.schedule(STAGE_JOIN, 10)

    # ---------------------------------------------------------------- stats
    def _update_stats(self, dt):
        g, j, r = self.geom, self.joined, self.result
        u = self._units()
        uu = f" {u}" if u else ""
        n_ent = sum(g.counts.values())
        types = sorted(g.counts.items(), key=lambda t: -t[1])
        txt = (f"{fmt_int(n_ent)} objects: " + (", ".join(f"{k} {fmt_int(v)}" for k, v in types[:6])
                                                  or "no geometry"))
        txt += f"\nUnits: {u or 'not set'} · plane {g.plane} · DXF {self.doc.version or '?'}"
        if g.ignored:
            txt += "\nSkipped: " + ", ".join(f"{k} {v}" for k, v in
                                             sorted(g.ignored.items(), key=lambda t: -t[1])[:5])
        for wmsg in g.warnings[:3]:
            txt += f"\n⚠ {wmsg}"
        self.lbl_import.configure(text=txt)
        self.st1.configure(text=plural(n_ent, "object"), foreground=UI_MUTED)
        s = j.stats
        jt = (f"{plural(s['pieces'] + s['points'], 'piece')} → {plural(s['chains'], 'polyline')} "
              f"({s['closed']} closed, {s['open']} open)\n"
              f"{plural(s['open_ends'], 'open end')} · {plural(s['gaps_closed'], 'gap')} closed · "
              f"{plural(s['duplicates'], 'duplicate')} removed")
        if s["junctions"]:
            jt += f" · {s['junctions']} T/X junctions"
        if s["points"]:
            jt += f"\nPOINTs linked: {s['points'] - s['isolated_points']}, isolated: {s['isolated_points']}"
        if s["fragments_removed"]:
            jt += f"\nShort polylines discarded: {s['fragments_removed']}"
        if self.active is not None and self.active.dropped:
            jt += f"\nDeleted by hand: {len(self.active.dropped)} (listed in step 4)"
        self.lbl_join.configure(text=jt)
        self.st2.configure(text=plural(s["chains"], "polyline"), foreground=UI_MUTED)
        rs = r.stats
        red = 100.0 * (1.0 - rs["n_out"] / rs["n_in"]) if rs["n_in"] else 0.0
        self.lbl_simp.configure(text=f"Vertices {fmt_int(rs['n_in'])} → {fmt_int(rs['n_out'])} "
                                     f"(−{red:.1f}%) · {plural(rs['arcs'], 'arc')}")
        self.st3.configure(text=f"−{red:.0f}% vertices", foreground=UI_MUTED)
        self._render_report(r.report)
        self._status(f"Score {r.report['score']}/100 · {fmt_int(rs['n_in'])} → "
                     f"{plural(rs['n_out'], 'vertex', 'vertices')} (−{red:.1f}%) · {plural(rs['arcs'], 'arc')} · "
                     f"{plural(rs['polylines'], 'polyline')} · max distance {fmt_num(rs['maxdev'])}{uu} · "
                     f"{dt:.2f} s")

    # ---------------------------------------------------------------- report card
    def _score_colour(self, score):
        return UI_OK if score >= 90 else (UI_WARN if score >= 70 else UI_ERR)

    def _draw_score_bar(self):
        c = self.score_bar
        c.delete("all")
        w = max(c.winfo_width(), 10)
        h = max(c.winfo_height(), 4)
        c.create_rectangle(0, 0, w, h, fill="#e5e7eb", outline="")
        if self.report:
            sc = self.report["score"]
            c.create_rectangle(0, 0, w * sc / 100.0, h, fill=self._score_colour(sc), outline="")

    def _render_report(self, rep):
        self.report = rep
        sc = rep["score"]
        col = self._score_colour(sc)
        self.lbl_score.configure(text=str(sc), fg=col)
        self.lbl_score_label.configure(text=rep["label"])
        n_warn = sum(1 for it in rep["items"] if it["status"] in ("warn", "fail"))
        n_ok = sum(1 for it in rep["items"] if it["status"] == "ok")
        self.lbl_score_sub.configure(text=f"out of 100 · {plural(n_warn, 'warning')} · "
                                          f"{plural(n_ok, 'check')} passed")
        self._draw_score_bar()
        self.st4.configure(text=f"{sc} / 100", foreground=col)
        for w in self.checks_frame.winfo_children():
            w.destroy()
        icons = {"fail": ("✕", UI_ERR), "warn": ("!", UI_WARN), "ok": ("✓", UI_OK), "info": ("i", "#9ca3af")}
        for it in rep["items"]:
            row = ttk.Frame(self.checks_frame, style="Card.TFrame")
            row.pack(fill="x", pady=(7, 0))
            sym, colr = icons[it["status"]]
            tk.Label(row, text=sym, fg="white", bg=colr, font=self.f_small, width=2).pack(
                side="left", anchor="n", padx=(0, 8), pady=(2, 0))
            body = ttk.Frame(row, style="Card.TFrame")
            body.pack(side="left", fill="x", expand=True)
            head = ttk.Frame(body, style="Card.TFrame")
            head.pack(fill="x")
            ttk.Label(head, text=it["title"], style="Sub.TLabel").pack(side="left")
            if it["penalty"]:
                tk.Label(head, text=f"−{it['penalty']}", fg=colr, bg=UI_CARD, font=self.f_bold).pack(side="right")
            ttk.Label(body, text=it["text"], style="Stat.TLabel", wraplength=self.px(300),
                      justify="left").pack(fill="x")
            if it["points"] or it["fix"]:
                acts = ttk.Frame(body, style="Card.TFrame")
                acts.pack(fill="x")
                if it["points"]:
                    n = len(it["points"])
                    ttk.Button(acts, text="show" if n == 1 else f"show ({n})", style="Link.TButton", width=0,
                               command=lambda it=it: self._show_check(it)).pack(side="left")
                if it["fix"]:
                    if it["points"]:
                        ttk.Label(acts, text="·", style="Muted.TLabel").pack(side="left", padx=4)
                    ttk.Button(acts, text=it["fix_label"], style="Link.TButton", width=0,
                               command=lambda fx=it["fix"]: self._apply_fix(fx)).pack(side="left")
        self._side_resized()

    def _show_check(self, it):
        pts = it["points"]
        key = it["key"]
        i = (self.show_pos.get(key, -1) + 1) % len(pts)
        self.show_pos[key] = i
        sizes = it.get("sizes")
        size = sizes[i] if sizes else None
        self.focus = {"key": key, "point": pts[i], "i": i, "n": len(pts), "title": it["title"],
                      "size": size}
        self.selected = []
        self.note = ""
        if key in ("gaps", "crossings", "drawing_crossings"):
            self.v_l_issues.set(True)
        eps = self.result.stats["eps"]
        tiny = self.geom.diag * 1e-9
        if key == "accuracy":
            scale = 32.0 / max(eps, 1e-12)
        elif size is not None and key in ("gaps", "short"):
            scale = 90.0 / max(size, tiny)
        elif size is not None:
            scale = 220.0 / max(size, tiny)
        else:
            scale = 120.0 / max(10.0 * eps, self.geom.diag * 0.002)
        self._zoom_on(pts[i][0], pts[i][1], scale)

    def _apply_fix(self, fix):
        kind, val = fix
        if kind == "join_x":
            self.v_join.set(fmt_num(val))
            self.schedule(STAGE_JOIN, 1)
            msg = f"Gap x set to {fmt_num(val)} (step 2)."
        elif kind == "mix_layers":
            self.v_same_layer.set(False)
            try:
                cur = parse_num(self.v_join.get())
            except ValueError:
                cur = 0.0
            self.v_join.set(fmt_num(max(val, cur)))
            self.schedule(STAGE_JOIN, 1)
            msg = "Pieces on different layers can now be joined (step 2, More options)."
        elif kind == "fix_crossings":
            self.v_fix.set(True)
            self.schedule(STAGE_SIMPLIFY, 1)
            msg = "Crossing repair switched on (step 3, More options)."
        elif kind == "min_seg":
            self.v_minseg.set(True)
            self.v_minseg_len.set(fmt_num(val))
            self.schedule(STAGE_SIMPLIFY, 1)
            msg = f"Merging segments shorter than {fmt_num(val)} (step 3)."
        elif kind == "min_fragment":
            self.v_minfrag.set(fmt_num(val))
            self.schedule(STAGE_JOIN, 1)
            msg = f"Polylines shorter than {fmt_num(val)} are discarded (step 2, More options)."
        elif kind == "restore":
            n = len(self.removed)
            self.restore_all()
            msg = f"{plural(n, 'deleted polyline')} restored."
        else:
            return
        self.root.after(30, lambda: self._status(msg))

    def copy_report(self):
        if not self.report:
            return
        name = os.path.basename(self.path) if self.path else ""
        self.root.clipboard_clear()
        self.root.clipboard_append(f"{APP_NAME} {__version__} · {name}\n{self.report['text']}\n")
        self._status("Report copied to the clipboard.")

    def _build_issues(self):
        self.issues = []
        for p in self.active.open_ends:
            self.issues.append(("open end", p))
        for p in self.result.stats["crossings_left"]:
            self.issues.append(("crossing not fixed", p))
        for p in self.result.stats["crossings_original"]:
            self.issues.append(("crossing already in the drawing", p))

    def _zoom_on(self, x, y, scale=None):
        if scale is None:
            eps = self.result.stats["eps"] if self.result else 1.0
            scale = 120.0 / max(10.0 * eps, self.geom.diag * 0.002)
        self.vcx, self.vcy = x, y
        self.scale = scale
        self.redraw()

    # ---------------------------------------------------------------- caches
    def _cache_orig(self):
        self.orig_cache = [(bbox_of(pts), pts, closed) for L, pts, closed in self.active.chains]

    def _cache_res(self):
        self.res_cache = []
        self.item_of = {}
        chains = self.active.chains if self.active else []
        eps = self.result.stats["eps"] or 1.0
        for it in self.result.items:
            xs, ys, bs, closed = it["x"], it["y"], it["b"], it["closed"]
            n = len(xs)
            segs = []
            for k in range(n if closed else n - 1):
                k2 = (k + 1) % n
                dev = it["devs"][k] / eps if k < len(it["devs"]) else 0.0
                if bs[k] == 0.0:
                    segs.append((xs[k], ys[k], xs[k2], ys[k2], None, dev))
                else:
                    cx, cy, r, th = bulge_center(xs[k], ys[k], xs[k2], ys[k2], bs[k])
                    a0 = math.atan2(ys[k] - cy, xs[k] - cx)
                    segs.append((xs[k], ys[k], xs[k2], ys[k2], (cx, cy, r, a0, th), dev))
            poly = item_polygon(it, max(eps * 0.25, 1e-12))
            src = it["src"]
            self.item_of[src] = len(self.res_cache)
            self.res_cache.append({"bbox": bbox_of(poly), "segs": segs, "x": xs, "y": ys,
                                   "poly": poly, "closed": closed, "it": it,
                                   "cid": id(chains[src][1]) if src < len(chains) else None})

    # ---------------------------------------------------------------- view
    def fit_view(self):
        if self.geom is None:
            return
        self.focus = None
        x0, y0, x1, y1 = self.geom.bbox
        W = max(self.canvas.winfo_width(), 50)
        H = max(self.canvas.winfo_height(), 50)
        self.scale = 0.9 * min(W / max(x1 - x0, 1e-9), H / max(y1 - y0, 1e-9))
        self.vcx = (x0 + x1) / 2
        self.vcy = (y0 + y1) / 2
        self.redraw()

    def _w2s(self):
        W = self.canvas.winfo_width()
        H = self.canvas.winfo_height()
        s = self.scale
        return W / 2 - self.vcx * s, H / 2 + self.vcy * s, s, W, H

    def schedule_redraw(self, delay=120):
        if self.redraw_job:
            self.root.after_cancel(self.redraw_job)
        self.redraw_job = self.root.after(delay, self.redraw)

    def _press(self, e):
        self.canvas.focus_set()
        box = getattr(e, "num", 1) == 1 and bool(e.state & 0x0001) and self.result is not None
        self.drag = (e.x, e.y, e.x, e.y, False, box)
        self.canvas.configure(cursor="tcross" if box else "fleur")

    def _drag_move(self, e):
        if not self.drag:
            return
        x0, y0, lx, ly, moved, box = self.drag
        if not moved and abs(e.x - x0) + abs(e.y - y0) < 4:
            return
        if box:
            self.canvas.delete("rubber")
            self.canvas.create_rectangle(x0, y0, e.x, e.y, outline=CV_SELECT, dash=(4, 3), tags="rubber")
        else:
            self.canvas.move("all", e.x - lx, e.y - ly)
            self.vcx -= (e.x - lx) / self.scale
            self.vcy += (e.y - ly) / self.scale
        self.drag = (x0, y0, e.x, e.y, True, box)

    def _release(self, e):
        d = self.drag
        self.drag = None
        self.canvas.configure(cursor="crosshair")
        if d is None:
            return
        x0, y0, lx, ly, moved, box = d
        if box and moved:
            self._select_box(x0, y0, e.x, e.y)
        elif not moved and getattr(e, "num", 1) == 1:
            hit = self._pick(e.x, e.y)
            if box:
                self._toggle(hit)
            else:
                self.select(hit)
        else:
            self.redraw()

    def _band_toggled(self):
        """Switching the band on where it would be thinner than 2 px zooms on the point of
        largest distance, so that the band is about 40 px wide."""
        r = self.result
        if self.v_l_band.get() and r is not None and 2.0 * r.stats["eps"] * self.scale < 2.0 \
                and r.stats.get("maxloc"):
            self.focus = None
            x, y = r.stats["maxloc"]
            self._zoom_on(x, y, 20.0 / max(r.stats["eps"], 1e-12))
        else:
            self.redraw()

    def _gone(self):
        """Ids of the point lists deleted by hand and not yet left out by the worker."""
        return {id(r[0]) for r in self.removed}

    def _pick(self, sx, sy):
        if self.result is None:
            return None
        ox, oy, s, W, H = self._w2s()
        wx = (sx - ox) / s
        wy = (oy - sy) / s
        tol = 8.0 / s
        gone = self._gone()
        best, bd = None, tol
        if self.v_l_result.get():
            for rc in self.res_cache:
                b = rc["bbox"]
                if rc["cid"] in gone or wx < b[0] - tol or wx > b[2] + tol or wy < b[1] - tol or wy > b[3] + tol:
                    continue
                d = _dist_to_polyline(wx, wy, rc["poly"], rc["closed"])
                if d < bd:
                    best, bd = ("res", rc["it"]["src"]), d
        if best is None and self.v_l_orig.get():
            for ci, (b, pts, closed) in enumerate(self.orig_cache):
                if id(pts) in gone or wx < b[0] - tol or wx > b[2] + tol or wy < b[1] - tol or wy > b[3] + tol:
                    continue
                d = _dist_to_polyline(wx, wy, pts, closed)
                if d < bd:
                    best, bd = ("orig", ci), d
        return best

    def select(self, what):
        self.selected = [what] if what else []
        self.focus = None
        self.note = ""
        self.redraw()

    def _toggle(self, what):
        if what is not None:
            if what in self.selected:
                self.selected.remove(what)
            else:
                self.selected.append(what)
        self.focus = None
        self.note = ""
        self.redraw()

    def _select_box(self, sx0, sy0, sx1, sy1):
        """Adds the polylines lying completely inside a box drawn with Shift+drag."""
        ox, oy, s, W, H = self._w2s()
        X0, X1 = sorted(((sx0 - ox) / s, (sx1 - ox) / s))
        Y0, Y1 = sorted(((oy - sy0) / s, (oy - sy1) / s))

        def inside(b):
            return b[0] >= X0 and b[2] <= X1 and b[1] >= Y0 and b[3] <= Y1

        gone = self._gone()
        if self.v_l_result.get():
            found = [("res", rc["it"]["src"]) for rc in self.res_cache
                     if rc["cid"] not in gone and inside(rc["bbox"])]
        elif self.v_l_orig.get():
            found = [("orig", ci) for ci, (b, pts, closed) in enumerate(self.orig_cache)
                     if id(pts) not in gone and inside(b)]
        else:
            found = []
        for f in found:
            if f not in self.selected:
                self.selected.append(f)
        self.focus = None
        self.note = "" if found else "No polyline lies completely inside the box."
        self.redraw()

    def clear_focus(self):
        self.selected = []
        self.focus = None
        self.note = ""
        self.redraw()

    def _delete_key(self, e):
        if isinstance(e.widget, (ttk.Entry, tk.Entry, tk.Text, tk.Spinbox)):
            return None          # editing a value: the key belongs to the field
        self.delete_selected()
        return "break"

    def delete_selected(self):
        """Leaves the selected polylines out of the work (dirt, spurious pieces)."""
        if self.active is None or self.result is None:
            return
        n = len(self.active.chains)
        cis = sorted({ci for _, ci in self.selected if ci < n})
        if not cis:
            self.note = "Select a polyline first (click it), then press Del."
            self._update_inspector()
            return
        self.del_group += 1
        x = self.active.stats.get("tol", 0.0)
        for ci in cis:
            L, pts, closed = self.active.chains[ci]
            self.removed.append((pts, closed, x, self.del_group))
        self.selected = []
        self.focus = None
        self.note = (f"Deleted {plural(len(cis), 'polyline')}.  Ctrl+Z = undo  ·  step 4 lists the "
                     f"deleted polylines and can restore them.")
        self.redraw()
        self.schedule(STAGE_SIMPLIFY, 1)

    def undo_delete(self):
        if not self.removed:
            return
        g = self.removed[-1][3]
        n = sum(1 for r in self.removed if r[3] == g)
        self.removed = [r for r in self.removed if r[3] != g]
        self.focus = None
        self.note = f"Restored {plural(n, 'polyline')}."
        self.schedule(STAGE_SIMPLIFY, 1)

    def restore_all(self):
        self.removed = []
        self.focus = None
        self.note = ""
        self.schedule(STAGE_SIMPLIFY, 1)

    def _motion(self, e):
        if self.geom is None:
            return
        ox, oy, s, W, H = self._w2s()
        self.lbl_coords.configure(text=f"X {fmt_num((e.x - ox) / s)}   Y {fmt_num((oy - e.y) / s)} "
                                       f"{self._units()}")

    def _wheel_router(self, e):
        num = getattr(e, "num", None)
        if num == 4:
            steps = 1.0
        elif num == 5:
            steps = -1.0
        else:
            d = getattr(e, "delta", 0) or 0
            if d == 0:
                return None
            if sys.platform == "darwin":
                steps = float(d)
            else:
                steps = d / 120.0 if abs(d) >= 120 else (1.0 if d > 0 else -1.0)
        try:
            w = self.root.winfo_containing(e.x_root, e.y_root)
        except (KeyError, tk.TclError):
            return None
        if w is None:
            return None
        path = str(w)
        if path.startswith(str(self.canvas)):
            self._zoom_at(e.x_root - self.canvas.winfo_rootx(), e.y_root - self.canvas.winfo_rooty(),
                          1.2 ** max(-4.0, min(4.0, steps)))
            return "break"
        n = int(math.copysign(max(1, round(abs(steps))), steps))
        if w is self.lst_layers:
            self.lst_layers.yview_scroll(-n, "units")
            return "break"
        if path.startswith(str(self.side_canvas)):
            self.side_canvas.yview_scroll(-2 * n, "units")
            return "break"
        return None

    def _zoom_at(self, x, y, f):
        ox, oy, s, W, H = self._w2s()
        wx = (x - ox) / s
        wy = (oy - y) / s
        ns = min(max(s * f, 1e-9), 1e12)
        f = ns / s
        self.scale = ns
        self.vcx = wx - (x - W / 2) / ns
        self.vcy = wy + (y - H / 2) / ns
        self.canvas.scale("all", x, y, f, f)
        self.schedule_redraw(110)

    def _screen_pts(self, pts, ox, oy, s, closed):
        out = []
        lx = ly = -1e30
        for x, y in pts:
            X = ox + x * s
            Y = oy - y * s
            if abs(X - lx) + abs(Y - ly) >= 0.8:
                out.append(X)
                out.append(Y)
                lx, ly = X, Y
        if pts:
            X = ox + pts[0][0] * s if closed else ox + pts[-1][0] * s
            Y = oy - pts[0][1] * s if closed else oy - pts[-1][1] * s
            if closed or (len(out) >= 2 and (out[-2] != X or out[-1] != Y)):
                out.append(X)
                out.append(Y)
        return out

    def _line(self, coords, W, H, **kw):
        if len(coords) < 4:
            return
        if max(coords) > 20000.0 or min(coords) < -20000.0:
            for run in _clip_runs(coords, -400.0, -400.0, W + 400.0, H + 400.0):
                self.canvas.create_line(*run, **kw)
        else:
            self.canvas.create_line(*coords, **kw)

    def _arc_coords(self, arc, ox, oy, s):
        cx, cy, r, a0, th = arc
        npx = max(2, min(256, int(abs(th) * r * s / 3.0) + 2))
        coords = []
        for k in range(npx + 1):
            a = a0 + th * k / npx
            coords.append(ox + (cx + r * math.cos(a)) * s)
            coords.append(oy - (cy + r * math.sin(a)) * s)
        return coords

    def redraw(self):
        self.redraw_job = None
        c = self.canvas
        c.delete("all")
        W = c.winfo_width()
        H = c.winfo_height()
        if self.joined is None or self.result is None:
            c.create_text(W / 2, H / 2 - 16, text=APP_NAME, fill="#e5e7eb", font=self.f_title)
            c.create_text(W / 2, H / 2 + 14, text="Open a DXF (Ctrl+O) to start  ·  wheel = zoom  ·  "
                          "drag = pan  ·  double click = fit  ·  click = inspect", fill="#9ca3af",
                          font=self.f_small)
            return
        ox, oy, s, W, H = self._w2s()
        wx0, wx1 = (-50 - ox) / s, (W + 50 - ox) / s
        wy0, wy1 = (oy - H - 50) / s, (oy + 50) / s

        def visible(b):
            return not (b[2] < wx0 or b[0] > wx1 or b[3] < wy0 or b[1] > wy1)

        rs = self.result.stats
        eps = rs["eps"]
        notes = []
        show_res = self.v_l_result.get()
        focus = self.focus
        accuracy = focus is not None and focus["key"] == "accuracy"
        gone = self._gone()
        orig = [o for o in self.orig_cache if id(o[1]) not in gone and visible(o[0])]
        res = [rc for rc in self.res_cache if rc["cid"] not in gone]
        # 1. tolerance band (layer, or while showing the point of largest distance)
        band = self.v_l_band.get()
        if band or accuracy:
            wpx = 2.0 * eps * s
            uu = f" {self._units()}".rstrip()
            if wpx >= 1.0:
                for b, pts, closed in orig:
                    self._line(self._screen_pts(pts, ox, oy, s, closed), W, H, fill=CV_BAND,
                               width=min(wpx, 6000.0), capstyle="round", joinstyle="round")
                if band and not accuracy:
                    notes.append(f"green band = ±{fmt_num(eps)}{uu} tolerance ({wpx:.0f} px wide)")
            elif band:
                notes.append(f"the ±{fmt_num(eps)}{uu} band is thinner than a pixel here: zoom in to see it")
        # 2. original (dashed); polylines deleted by hand while showing them from the report
        if self.v_l_orig.get() or accuracy:
            for b, pts, closed in orig:
                self._line(self._screen_pts(pts, ox, oy, s, closed), W, H, fill=CV_ORIG, width=1,
                           dash=(4, 3))
        if focus is not None and focus["key"] == "deleted" and self.active is not None:
            for L, pts, closed in self.active.dropped:
                if visible(bbox_of(pts)):
                    self._line(self._screen_pts(pts, ox, oy, s, closed), W, H, fill=CV_BAD, width=2,
                               dash=(5, 3))
        # 3. selection halo
        for kind, ci in self.selected:
            if kind == "res" and show_res and ci in self.item_of:
                rc = self.res_cache[self.item_of[ci]]
                self._line(self._screen_pts(rc["poly"], ox, oy, s, rc["closed"]), W, H, fill=CV_SELECT,
                           width=7, capstyle="round", joinstyle="round")
            elif kind == "orig" and ci < len(self.orig_cache):
                b, pts, closed = self.orig_cache[ci]
                self._line(self._screen_pts(pts, ox, oy, s, closed), W, H, fill=CV_SELECT, width=4)
        # 4. result
        if show_res:
            by_dev = self.v_colorby.get() == "deviation"
            per_seg = sum(len(rc["segs"]) for rc in res) <= 40000
            for rc in res:
                if not visible(rc["bbox"]):
                    continue
                if per_seg:
                    for (x1, y1, x2, y2, arc, dev) in rc["segs"]:
                        coords = ([ox + x1 * s, oy - y1 * s, ox + x2 * s, oy - y2 * s] if arc is None
                                  else self._arc_coords(arc, ox, oy, s))
                        col = ramp_color(dev) if by_dev else (CV_LINE if arc is None else CV_ARC)
                        self._line(coords, W, H, fill=col, width=2, capstyle="round")
                else:
                    self._line(self._screen_pts(rc["poly"], ox, oy, s, rc["closed"]), W, H,
                               fill=ramp_color(rc["it"]["maxdev"] / eps) if by_dev else CV_LINE, width=2)
            if self.v_vertices.get():
                budget = 25000
                for rc in res:
                    if not visible(rc["bbox"]):
                        continue
                    for x, y in zip(rc["x"], rc["y"]):
                        X = ox + x * s
                        Y = oy - y * s
                        if -5 <= X <= W + 5 and -5 <= Y <= H + 5:
                            c.create_rectangle(X - 2, Y - 2, X + 2, Y + 2, outline=CV_VERTEX, fill=CV_BG)
                            budget -= 1
                    if budget <= 0:
                        notes.append("too many vertices to show: zoom in")
                        break
        # 5. issues
        if self.v_l_issues.get():
            for kind, (x, y) in self.issues:
                X = ox + x * s
                Y = oy - y * s
                if not (-12 <= X <= W + 12 and -12 <= Y <= H + 12):
                    continue
                if kind == "open end":
                    c.create_oval(X - 6, Y - 6, X + 6, Y + 6, outline=CV_BAD, width=2)
                elif kind == "crossing not fixed":
                    c.create_line(X - 6, Y - 6, X + 6, Y + 6, fill=CV_BAD, width=2)
                    c.create_line(X - 6, Y + 6, X + 6, Y - 6, fill=CV_BAD, width=2)
                else:
                    c.create_polygon(X, Y - 7, X + 7, Y, X, Y + 7, X - 7, Y, outline=CV_INFO, fill="",
                                     width=2)
        # 6. point of largest distance (band layer) and the place shown from the report
        ml = rs.get("maxloc")
        if band and not accuracy and ml and rs["maxdev"] > 0:
            X = ox + ml[0] * s
            Y = oy - ml[1] * s
            if -20 <= X <= W + 20 and -20 <= Y <= H + 20:
                c.create_line(X - 8, Y, X + 8, Y, fill=CV_MAX, width=2)
                c.create_line(X, Y - 8, X, Y + 8, fill=CV_MAX, width=2)
                right = X > W - 190
                c.create_text(X - 12 if right else X + 12, Y - 10,
                              text=f"largest distance {fmt_num(rs['maxdev'])}", fill=CV_MAX,
                              anchor="se" if right else "sw", font=self.f_small)
        if focus and focus["key"] != "deleted":
            X = ox + focus["point"][0] * s
            Y = oy - focus["point"][1] * s
            if accuracy:
                c.create_line(X - 8, Y, X + 8, Y, fill=CV_MAX, width=2)
                c.create_line(X, Y - 8, X, Y + 8, fill=CV_MAX, width=2)
                right = X > W - 190
                c.create_text(X - 12 if right else X + 12, Y - 10,
                              text=f"largest distance {fmt_num(rs['maxdev'])}", fill=CV_MAX,
                              anchor="se" if right else "sw", font=self.f_small)
            c.create_oval(X - 18, Y - 18, X + 18, Y + 18, outline=CV_SELECT, width=1, dash=(3, 3))
        self._draw_scale_bar(W, H, s)
        if notes:
            t = c.create_text(W - 12, H - 12, text="   ·   ".join(notes), fill=CV_TEXT, anchor="se",
                              font=self.f_small)
            b = c.bbox(t)
            r = c.create_rectangle(b[0] - 8, b[1] - 4, b[2] + 8, b[3] + 4, fill="#23262e",
                                   outline="#2f333d")
            c.tag_lower(r, t)
        self._update_inspector()

    def _draw_scale_bar(self, W, H, s):
        c = self.canvas
        target = 120.0 / s
        p10 = 10 ** math.floor(math.log10(target))
        step = min((m * p10 for m in (1, 2, 5, 10)), key=lambda v: abs(v - target))
        L = step * s
        c.create_line(16, H - 18, 16 + L, H - 18, fill=CV_TEXT, width=2)
        c.create_line(16, H - 23, 16, H - 13, fill=CV_TEXT, width=2)
        c.create_line(16 + L, H - 23, 16 + L, H - 13, fill=CV_TEXT, width=2)
        c.create_text(16 + L / 2, H - 26, text=f"{fmt_num(step)} {self._units()}".strip(), fill=CV_TEXT,
                      anchor="s", font=self.f_small)

    def _update_inspector(self):
        u = self._units()
        uu = f" {u}" if u else ""
        text = INSPECT_HINT
        fo = self.focus
        if fo and self.result:
            k, i, n = fo["key"], fo["i"] + 1, fo["n"]
            nth = f" {i} of {n}" if n > 1 else ""
            eps = self.result.stats["eps"]
            size = f"{fmt_num(fo['size'])}{uu}" if fo.get("size") is not None else ""
            texts = {
                "accuracy": (f"Largest distance caused by simplifying: {fmt_num(self.result.stats['maxdev'])}"
                             f"{uu}. Dashed = original drawing, green band = ±{fmt_num(eps)}{uu} tolerance: "
                             f"the result always stays inside the band."),
                "gaps": (f"Gap{nth}: these two ends (red rings) are {size} apart and were not joined; the "
                         f"gap x is {self.v_join.get()}{uu}."),
                "crossings": f"Crossing{nth} created by simplifying.",
                "drawing_crossings": f"Crossing{nth} that is already in the original drawing (yellow diamond).",
                "short": f"Very short segment{nth}: {size} long.",
                "tiny": f"Tiny polyline{nth}: {size} long. Click it and press Del to delete it.",
                "deleted": (f"Deleted polyline{nth} (dashed red), {size} across. 'restore' in step 4 or "
                            f"Ctrl+Z brings deletions back."),
            }
            text = (texts.get(k, f"{fo['title']}{nth}.") +
                    ("   Click 'show' again for the next one." if n > 1 else "") +
                    "\nEsc = back to normal view")
            self.inspector.configure(text=text)
            return
        n_ch = len(self.active.chains) if self.active is not None else 0
        sel = [x for x in self.selected if x[1] < n_ch]
        if len(sel) == 1 and sel[0][0] == "res" and sel[0][1] in self.item_of:
            idx = self.item_of[sel[0][1]]
            rc = self.res_cache[idx]
            it = rc["it"]
            eps = self.result.stats["eps"]
            if it["closed"]:
                shape = "closed, " + ("hole" if it["depth"] % 2 else "outer outline")
                if it["depth"] > 1:
                    shape += f" (nesting level {it['depth']})"
            else:
                shape = "open"
            area = (f"  ·  area {fmt_num(abs(it['area']))}{uu}{'²' if u else ''}" if it["closed"] else "")
            text = (f"Polyline {idx + 1} of {len(self.res_cache)}  ·  layer {it['layer']}  ·  {shape}  ·  "
                    f"{plural(it['n_in'], 'vertex', 'vertices')} → {fmt_int(it['n_out'])}  ·  "
                    f"{plural(it['arcs'], 'arc')}\n"
                    f"Length {fmt_num(poly_length(rc['poly'], rc['closed']))}{uu}{area}  ·  max deviation "
                    f"{fmt_num(it['maxdev'])}{uu} ({100.0 * it['maxdev'] / eps if eps else 0:.0f}% of the "
                    f"band)        Del = delete  ·  Esc = clear selection")
        elif len(sel) == 1 and sel[0][0] == "orig" and sel[0][1] < len(self.orig_cache):
            ci = sel[0][1]
            b, pts, closed = self.orig_cache[ci]
            text = (f"Original polyline {ci + 1}  ·  layer {self.active.chains[ci][0]}  ·  "
                    f"{'closed' if closed else 'open'}  ·  {plural(len(pts), 'point')}  ·  length "
                    f"{fmt_num(poly_length(pts, closed))}{uu}\nDel = delete  ·  Esc = clear selection")
        elif len(sel) > 1:
            total = 0.0
            for kind, ci in sel:
                L, pts, closed = self.active.chains[ci]
                total += poly_length(pts, closed)
            text = (f"{len(sel)} polylines selected  ·  total length {fmt_num(total)}{uu}\n"
                    f"Del = delete them  ·  Shift+click = add or remove one  ·  Esc = clear selection")
        elif self.note:
            text = self.note + "\n" + INSPECT_HINT.split("\n")[0]
        self.inspector.configure(text=text)

    # ---------------------------------------------------------------- help
    def show_help(self):
        t = tk.Toplevel(self.root)
        t.title("Quick guide")
        t.configure(bg=UI_CARD)
        t.geometry(f"{self.px(660)}x{self.px(640)}")
        fr = ttk.Frame(t)
        fr.pack(fill="both", expand=True)
        txt = tk.Text(fr, wrap="word", relief="flat", bg=UI_CARD, padx=18, pady=14, font=self.f_base)
        sb = ttk.Scrollbar(fr, orient="vertical", command=txt.yview)
        txt.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        txt.pack(side="left", fill="both", expand=True)
        txt.insert("end", HELP_TEXT)
        txt.configure(state="disabled")
        ttk.Button(t, text="Close", command=t.destroy).pack(pady=8)


INSPECT_HINT = ("Click a polyline to inspect it  ·  Shift+click or Shift+drag = select several  ·  "
                "Del = delete\nWheel = zoom  ·  drag = pan  ·  double click = fit")

HELP_TEXT = f"""{APP_NAME} {__version__}

WHAT IT DOES
Outlines exported from 3D software often arrive as thousands of loose pieces.
This tool chains them into clean polylines, removes the vertices you do not need
and writes a light DXF that any CAD or CAM can open.

THE FIVE STEPS
1  Open: pick the layers to process. Curves are sampled finely, blocks are exploded.
2  Join: pieces whose endpoints are closer than the gap x become one polyline.
   "Suggest" proposes x from the gaps found in the drawing.
3  Simplify: the slider sets the tolerance (±). The result never leaves this band
   around the original: every removed vertex and every arc is checked.
   "Form tolerance limit ±" caps the slider: the result never moves more than that
   from the original.
   "Detect arcs" gives the biggest saving (splines become arcs too).
4  Check: a report card with a score out of 100 (100 = ready for CAD).
   Each check says in plain words what was found; warnings take points off.
   "show" zooms on the place in the drawing, the blue link next to it fixes the
   problem in one click (for example "join them" raises the gap x).
5  Export: DXF R12 polylines (read by virtually any CAD; many programs convert
   them to light polylines on opening), R12 lines + arcs (simple CAM) or
   R2010 light polylines (needs the ezdxf library: pip install ezdxf).
   Closed outlines get a consistent direction and holes can come first.

THE SCORE
Starts at 100. Points taken off:
  accuracy beyond the form tolerance  40
  crossings created by simplifying    30
  gaps that were not joined           5 each (max 30)
  crossings already in the drawing    2 each (max 10)
  very short segments                 1 each (max 10)
  tiny polylines (debris)             2 each (max 10)
90 or more = ready for CAD · 70 to 89 = usable, read the warnings · below 70 = needs attention.

VIEW
The layers above the drawing can be switched on and off; keep only what you need.
• Result: the simplified polylines (blue = lines, orange = arcs). "Colour by distance from
  the original" shows how much of the tolerance each piece uses (blue = none, orange = all).
• Original: the joined input, dashed.
• Tolerance band: the ± band (green) around the original and the point of largest
  distance; the result never leaves it. Also switched on in step 3 ("Show the band in
  the view"). When the band is thinner than a pixel, switching it on zooms on the point
  of largest distance.
• Issues: red ring = open end, red cross = crossing not fixed,
  yellow diamond = crossing already in the drawing.
When you press "show" on the Accuracy check, the view also draws the tolerance band
(green) around the original and marks the point of largest distance.
Wheel = zoom · drag = pan · double click or F = fit · click a polyline to inspect it ·
Esc = back to the normal view · Ctrl+O = open · Ctrl+S = save.

DELETING POLYLINES
Dirt on a scan or a stray piece of the export becomes a polyline of its own. Click it
(Shift+click adds or removes more, Shift+drag a box selects every polyline lying completely
inside it) and press Del or Backspace. Ctrl+Z undoes the last deletion.
Deleted polylines are left out of the result, of the checks in step 4 and of the saved
file. Step 4 lists them: "show" draws them dashed red, "restore them" brings them back.
A deletion stays when you change the tolerance or the gap x; it is undone only if the
piece becomes part of a larger polyline.

NOTES
• All lengths are in drawing units.
• Distances are measured exactly (Hausdorff distance) between the joined original and
  the result, arcs included; the Accuracy check also adds the endpoint snapping of step 2.
• Command line: python dxf_polyline_optimizer.py --help
"""


def launch_gui(path=None):
    if tk is None:
        print("Tkinter is not available in this Python installation.\n"
              "Install the Tk package for your Python (often called python3-tk), "
              "or use the command line (--help).")
        return 1
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk()
    App(root, path)
    root.mainloop()
    return 0


# =============================================================================
#  8. Entry point
# =============================================================================

_ASCII_FALLBACK = {"≤": "<=", "≥": ">=", "→": "->", "←": "<-", "−": "-", "–": "-", "—": "-",
                   "±": "+/-", "·": "-", "²": "^2", "×": "x", "…": "...", "°": " deg", "∞": "inf",
                   "✓": "OK", "✕": "x", "⚠": "!", "▸": ">", "◂": "<", "▾": "v"}


def _ascii_fallback(err):
    if not isinstance(err, UnicodeEncodeError):
        raise err
    bad = err.object[err.start:err.end]
    return "".join(_ASCII_FALLBACK.get(ch, "?") for ch in bad), err.end


def _safe_console():
    """Some consoles and pipes (for example on Windows when the output is
    redirected) use a code page without symbols such as ≤, → or −: print those
    as plain ASCII instead of stopping with an encoding error."""
    try:
        codecs.register_error("dxfopt_ascii", _ascii_fallback)
    except Exception:
        return
    for stream in (sys.stdout, sys.stderr):
        if stream is not None and hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(errors="dxfopt_ascii")
            except Exception:
                pass


def main(argv=None):
    _safe_console()
    ap = argparse.ArgumentParser(
        prog="dxf_polyline_optimizer",
        description="Join fragmented DXF outlines into polylines and simplify them inside a "
                    "guaranteed tolerance band. Without -o the graphical interface opens.")
    ap.add_argument("input", nargs="?", help="input DXF file")
    ap.add_argument("-o", "--output", help="output DXF file (batch mode, no GUI)")
    g = ap.add_argument_group("join")
    g.add_argument("--join", type=float, default=None, metavar="X",
                   help="join endpoints closer than X (default: suggested automatically)")
    g.add_argument("--layers", default=None, help="comma separated layers to process (default: all)")
    g.add_argument("--mix-layers", action="store_true", help="also join pieces on different layers")
    g.add_argument("--keep-duplicates", action="store_true", help="do not remove duplicate pieces")
    g.add_argument("--no-smart-junctions", action="store_true", help="end polylines at T/X junctions")
    g.add_argument("--no-points", action="store_true", help="do not link POINT entities")
    g.add_argument("--points", choices=["near", "file"], default="near", help="how POINTs are linked")
    g.add_argument("--min-fragment", type=float, default=0.0, metavar="L",
                   help="discard polylines shorter than L")
    g = ap.add_argument_group("simplify")
    g.add_argument("--tol", "--eps", type=float, default=None, dest="tol",
                   help="tolerance band ± (default: 1e-4 of the drawing size)")
    g.add_argument("--method", "--algo", choices=["dp", "vw", "none"], default="dp", dest="method")
    g.add_argument("--no-arcs", action="store_true", help="do not detect arcs")
    g.add_argument("--corner", type=float, default=30.0, help="keep corners sharper than N degrees (0 = off)")
    g.add_argument("--min-seg", type=float, default=0.0, metavar="L",
                   help="merge segments shorter than L (inside the band)")
    g.add_argument("--max-radius", type=float, default=0.0, help="largest arc radius (0 = auto)")
    g = ap.add_argument_group("check")
    g.add_argument("--limit", "--band", type=float, default=None, dest="limit", metavar="T",
                   help="form tolerance ±T: the result never deviates more than T from the original")
    g.add_argument("--no-fix-crossings", action="store_true",
                   help="do not fix crossings created by the simplification")
    g = ap.add_argument_group("input / output")
    g.add_argument("--plane", choices=["auto", "xy", "xz", "yz"], default="auto")
    g.add_argument("--sampling", "--precision", type=float, default=None, dest="sampling",
                   help="chord error used to read curves (default auto)")
    g.add_argument("--format", choices=["r12", "r12lines", "r2010"], default="r12",
                   help="r12: polylines with arcs (default); r12lines: separate lines and arcs; "
                        "r2010: light polylines (needs ezdxf)")
    g.add_argument("--orient", choices=["outer-ccw", "outer-cw", "keep"], default="outer-ccw",
                   help="direction of closed outlines")
    g.add_argument("--no-inner-first", action="store_true", help="keep the original order of outlines")
    g.add_argument("--out-layer", default=None, help="write everything on this layer")
    g.add_argument("--reference", action="store_true",
                   help="also write the joined original on layer ORIGINAL_REFERENCE")
    ap.add_argument("--version", action="version", version=f"{APP_NAME} {__version__}")
    a = ap.parse_args(argv)
    if a.output:
        if not a.input:
            ap.error("an input file is required")
        try:
            return run_batch(a)
        except (DXFError, OSError) as ex:
            print(f"Error: {ex}", file=sys.stderr)
            return 2
    return launch_gui(a.input)


if __name__ == "__main__":
    sys.exit(main())
