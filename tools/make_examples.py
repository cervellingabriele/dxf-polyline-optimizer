"""Regenerate the example drawings in examples/ (Python standard library only).

Usage: python tools/make_examples.py examples
"""
import math
import os
import random
import sys


def num(v):
    s = f"{v:.10f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "", "-") else s


class R12Writer:
    """Tiny DXF R12 writer: LINE, POINT, CIRCLE, ARC, POLYLINE (2D/3D), BLOCK/INSERT."""

    def __init__(self):
        self.entities = []
        self.blocks = []
        self.layers = {"0": 7}

    def _xyz(self, out, code, p):
        out.append(f"{code:>3}\n{num(p[0])}\n{code + 10:>3}\n{num(p[1])}\n{code + 20:>3}\n"
                   f"{num(p[2] if len(p) > 2 else 0.0)}\n")

    def _head(self, out, typ, layer, extrusion=None):
        self.layers.setdefault(layer, 7)
        out.append(f"  0\n{typ}\n  8\n{layer}\n")
        if extrusion:
            self._xyz(out, 210, extrusion)

    def line(self, a, b, layer="0", out=None):
        out = self.entities if out is None else out
        self._head(out, "LINE", layer)
        self._xyz(out, 10, a)
        self._xyz(out, 11, b)

    def point(self, p, layer="0"):
        self._head(self.entities, "POINT", layer)
        self._xyz(self.entities, 10, p)

    def circle(self, c, r, layer="0", extrusion=None, out=None):
        out = self.entities if out is None else out
        self._head(out, "CIRCLE", layer, extrusion)
        self._xyz(out, 10, c)
        out.append(f" 40\n{num(r)}\n")

    def arc(self, c, r, a0, a1, layer="0", extrusion=None, out=None):
        out = self.entities if out is None else out
        self._head(out, "ARC", layer, extrusion)
        self._xyz(out, 10, c)
        out.append(f" 40\n{num(r)}\n 50\n{num(a0)}\n 51\n{num(a1)}\n")

    def polyline(self, verts, closed=False, layer="0", extrusion=None, three_d=False):
        """verts: (x, y, bulge) for 2D, (x, y, z) for 3D."""
        out = self.entities
        self._head(out, "POLYLINE", layer, extrusion)
        out.append(f" 66\n1\n 10\n0\n 20\n0\n 30\n0\n 70\n{(1 if closed else 0) | (8 if three_d else 0)}\n")
        for v in verts:
            out.append(f"  0\nVERTEX\n  8\n{layer}\n")
            if three_d:
                self._xyz(out, 10, v)
                out.append(" 70\n32\n")
            else:
                self._xyz(out, 10, (v[0], v[1], 0.0))
                if v[2]:
                    out.append(f" 42\n{num(v[2])}\n")
        out.append(f"  0\nSEQEND\n  8\n{layer}\n")

    def block(self, name, base, layer="0"):
        body = []
        self.blocks.append((name, base, layer, body))
        return body

    def insert(self, name, at, sx=1.0, sy=1.0, rot=0.0, layer="0", extrusion=None):
        self._head(self.entities, "INSERT", layer, extrusion)
        self.entities.append(f"  2\n{name}\n")
        self._xyz(self.entities, 10, at)
        self.entities.append(f" 41\n{num(sx)}\n 42\n{num(sy)}\n 43\n1\n 50\n{num(rot)}\n")

    def save(self, path, colors=None):
        colors = colors or {}
        h = ["  0\nSECTION\n  2\nHEADER\n  9\n$ACADVER\n  1\nAC1009\n  0\nENDSEC\n",
             "  0\nSECTION\n  2\nTABLES\n",
             "  0\nTABLE\n  2\nLTYPE\n 70\n1\n  0\nLTYPE\n  2\nCONTINUOUS\n 70\n0\n  3\nSolid line\n"
             " 72\n65\n 73\n0\n 40\n0.0\n  0\nENDTAB\n",
             f"  0\nTABLE\n  2\nLAYER\n 70\n{len(self.layers)}\n"]
        for name in self.layers:
            h.append(f"  0\nLAYER\n  2\n{name}\n 70\n0\n 62\n{colors.get(name, 7)}\n  6\nCONTINUOUS\n")
        h.append("  0\nENDTAB\n  0\nENDSEC\n")
        if self.blocks:
            h.append("  0\nSECTION\n  2\nBLOCKS\n")
            for name, base, layer, body in self.blocks:
                h.append(f"  0\nBLOCK\n  8\n{layer}\n  2\n{name}\n 70\n0\n")
                self._xyz(h, 10, base)
                h.append(f"  3\n{name}\n")
                h.extend(body)
                h.append(f"  0\nENDBLK\n  8\n{layer}\n")
            h.append("  0\nENDSEC\n")
        with open(path, "w", encoding="ascii", newline="\r\n") as fh:
            fh.write("".join(h))
            fh.write("  0\nSECTION\n  2\nENTITIES\n")
            fh.write("".join(self.entities))
            fh.write("  0\nENDSEC\n  0\nEOF\n")


def tess_arc(cx, cy, r, a0, a1, step_deg):
    n = max(1, int(math.ceil(abs(a1 - a0) / math.radians(step_deg))))
    return [(cx + r * math.cos(a0 + (a1 - a0) * k / n), cy + r * math.sin(a0 + (a1 - a0) * k / n))
            for k in range(n + 1)]


def rounded_rect(x0, y0, w, h, r, step):
    pts = []
    for cx, cy, a, b in ((x0 + w - r, y0 + r, -90, 0), (x0 + w - r, y0 + h - r, 0, 90),
                         (x0 + r, y0 + h - r, 90, 180), (x0 + r, y0 + r, 180, 270)):
        pts.extend(tess_arc(cx, cy, r, math.radians(a), math.radians(b), step))
    pts.append(pts[0])
    return pts


def slot(cx, cy, L, r, step):
    pts = tess_arc(cx + L / 2, cy, r, -math.pi / 2, math.pi / 2, step)
    pts += tess_arc(cx - L / 2, cy, r, math.pi / 2, 3 * math.pi / 2, step)
    pts.append(pts[0])
    return pts


def explode_to_lines(dxf, pts, layer, gap=1e-3, dup_rate=0.05):
    """Like a careless export: every segment a separate LINE, long edges split,
    random order and direction, endpoints jittered, some duplicates."""
    segs = []
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if L > 5:
            k = int(L // 5)
            for i in range(k + 1):
                t0, t1 = i / (k + 1), (i + 1) / (k + 1)
                segs.append(((a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0),
                             (a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1)))
        else:
            segs.append((a, b))
    random.shuffle(segs)
    for a, b in segs:
        def jitter(p):
            return p[0] + random.uniform(-gap, gap), p[1] + random.uniform(-gap, gap)
        a2, b2 = jitter(a), jitter(b)
        if random.random() < 0.5:
            a2, b2 = b2, a2
        dxf.line(a2, b2, layer)
        if random.random() < dup_rate:
            dxf.line(b2, a2, layer)


def main(out):
    os.makedirs(out, exist_ok=True)
    random.seed(7)

    # 1. a part exported as 494 loose, jittered, partly duplicated LINEs
    d = R12Writer()
    explode_to_lines(d, rounded_rect(0, 0, 120, 70, 8, 3.0), "OUTLINE")
    explode_to_lines(d, tess_arc(30, 35, 10, 0, 2 * math.pi, 2.0), "HOLES")
    explode_to_lines(d, slot(80, 35, 30, 6, 4.0), "HOLES")
    d.line((0, 35), (120, 35), "HIDDEN")          # touches the outline, crosses hole and slot
    d.save(os.path.join(out, "fragmented_part.dxf"), {"HOLES": 3, "HIDDEN": 8})

    # 2. curves, object coordinate systems and blocks
    d = R12Writer()
    d.arc((10, 5), 4, 20, 160, "CURVES", extrusion=(0, 0, -1))      # mirrored arc
    d.circle((50, 0), 6, "CURVES")
    d.polyline([(0, -20, 0), (20, -20, 0.5), (30, -30, 0), (40, -20, -1), (50, -20, 0)], layer="CURVES")
    d.polyline([(60, -20, 0), (80, -20, 0.3), (80, -35, 0)], layer="CURVES", extrusion=(0, 0, -1))
    body = d.block("BRACKET", (1, 1))
    d.line((0, 0), (10, 0), "0", out=body)
    d.arc((10, 5), 5, -90, 90, "0", out=body)
    d.line((10, 10), (0, 10), "0", out=body)
    d.circle((5, 5), 2, "BLK", out=body)
    d.insert("BRACKET", (120, -40), 1.5, -1.5, 30, "CURVES")         # rotated and mirrored
    d.insert("BRACKET", (150, -40), 1, 1, -15, "CURVES", extrusion=(0, 0, -1))
    d.save(os.path.join(out, "entity_zoo.dxf"))

    # 3. outlines given as POINT entities
    d = R12Writer()
    pts = []
    for k in range(400):
        t = 2 * math.pi * k / 400
        pts.append((50 + 40 * math.cos(t) + random.gauss(0, 0.01), 30 + 20 * math.sin(t) + random.gauss(0, 0.01)))
    order = list(range(len(pts)))
    random.shuffle(order)
    for k in order:
        d.point(pts[k])
    for k in range(150):
        t = k / 149
        d.point((t * 100, -30 + 8 * math.sin(t * 2 * math.pi)))
    d.save(os.path.join(out, "point_outline.dxf"))

    # 4. an outline drawn on the XZ plane (3D polyline)
    d = R12Writer()
    d.polyline([(40 * math.cos(t), 5.0, 25 * math.sin(t)) for t in [2 * math.pi * k / 200 for k in range(200)]],
               closed=True, three_d=True)
    d.save(os.path.join(out, "xz_plane_outline.dxf"))

    # 5. a freeform outline exported as 6000 tiny lines
    d = R12Writer()
    n = 6000
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        r = 100 + 15 * math.cos(5 * t) + 4 * math.sin(13 * t)
        pts.append((r * math.cos(t), r * math.sin(t)))
    pts.append(pts[0])
    for a, b in zip(pts, pts[1:]):
        d.line(a, b)
    d.save(os.path.join(out, "flower_outline_6k.dxf"))

    # 6. a measured profile (2,400 noisy lines) with five specks of dirt on it
    d = R12Writer()
    n = 2400
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        r = 20 + 6 * math.cos(t) + 2 * math.cos(3 * t)
        pts.append((r * math.cos(t) + random.gauss(0, 0.002), r * math.sin(t) + random.gauss(0, 0.002)))
    pts.append(pts[0])
    for a, b in zip(pts, pts[1:]):
        d.line(a, b, "PROFILE")
    for cx, cy, rad, closed in ((10, 4, 0.6, True), (-8, -6, 0.35, True), (30, 12, 0.5, True),
                                (-14, 14, 0.45, False), (10.95, -18.97, 0.35, True)):
        speck = [(cx + rad * (0.7 + 0.6 * random.random()) * math.cos(2 * math.pi * j / 9),
                  cy + rad * (0.7 + 0.6 * random.random()) * math.sin(2 * math.pi * j / 9)) for j in range(9)]
        speck = speck + [speck[0]] if closed else speck[:6]
        for a, b in zip(speck, speck[1:]):
            d.line(a, b, "PROFILE")
    d.save(os.path.join(out, "profile_with_dirt.dxf"))
    print("examples written to", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "examples")
