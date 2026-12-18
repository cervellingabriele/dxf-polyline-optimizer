import math
import os
import tempfile
import unittest

from helpers import SegmentIndex, dpo, dxf_entities_text, example, load


def read_entities(entities, precision=1e-6):
    """Write a tiny DXF, read it back and return the extracted geometry."""
    with tempfile.TemporaryDirectory() as tmp:
        fn = os.path.join(tmp, "t.dxf")
        with open(fn, "w") as fh:
            fh.write(dxf_entities_text(entities))
        return dpo.extract_geometry(dpo.read_dxf(fn), "xy", precision)


def circle_through(p1, p2, p3):
    ax, ay = p1
    bx, by = p2[0] - ax, p2[1] - ay
    cx, cy = p3[0] - ax, p3[1] - ay
    d = 2 * (bx * cy - by * cx)
    ux = (cy * (bx * bx + by * by) - by * (cx * cx + cy * cy)) / d
    uy = (bx * (cx * cx + cy * cy) - cx * (bx * bx + by * by)) / d
    return ax + ux, ay + uy, math.hypot(ux, uy)


class ReaderTests(unittest.TestCase):
    def test_fragmented_part_is_read(self):
        doc, g = load("fragmented_part.dxf")
        self.assertEqual(g.counts, {"LINE": 494})
        self.assertEqual(set(g.layer_counts), {"OUTLINE", "HOLES", "HIDDEN"})
        self.assertEqual(g.plane, "XY")

    def test_arc_with_negative_extrusion_is_mirrored(self):
        # ARC centre (10, 5) r = 4 with extrusion (0, 0, -1): world centre (-10, 5)
        doc = dpo.read_dxf(example("entity_zoo.dxf"))
        d = dpo.DxfDocument()
        d.entities = [e for e in doc.entities if e.type == "ARC"][:1]
        pts = dpo.extract_geometry(d, "xy", 1e-6).pieces[0][1]
        for x, y in pts:
            self.assertAlmostEqual(math.hypot(x + 10, y - 5), 4.0, places=9)

    def test_block_is_scaled_rotated_and_mirrored(self):
        # circle (5, 5) r = 2 in block BRACKET (base 1, 1), inserted at (120, -40), 30 deg, scale (1.5, -1.5)
        doc, g = load("entity_zoo.dxf", "xy", 1e-6)
        a = math.radians(30)
        lx, ly = 4 * 1.5, 4 * -1.5
        cx, cy = 120 + lx * math.cos(a) - ly * math.sin(a), -40 + lx * math.sin(a) + ly * math.cos(a)
        circles = [pts for layer, pts, closed in g.pieces if layer == "BLK"]
        self.assertTrue(any(all(abs(math.hypot(x - cx, y - cy) - 3.0) < 1e-6 for x, y in pts)
                            for pts in circles))

    def test_light_polyline_with_bulge_and_negative_extrusion(self):
        g = read_entities([("LWPOLYLINE", [(8, "0"), (90, 3), (70, 0), (10, 60), (20, -20), (10, 80), (20, -20),
                                          (42, 0.3), (10, 80), (20, -35), (210, 0), (220, 0), (230, -1)])])
        pts = g.pieces[0][1]
        # in its own coordinate system the arc runs from (80,-20) to (80,-35) and bulges
        # 2.25 towards -x; the extrusion (0, 0, -1) mirrors x
        cx, cy, r = circle_through((-80, -20), (-80, -35), (-77.75, -27.5))
        arc = [p for p in pts if p[1] < -20 - 1e-9]
        self.assertGreater(len(arc), 3)
        for x, y in arc:
            self.assertAlmostEqual(math.hypot(x - cx, y - cy), r, places=6)
        self.assertEqual(pts[0], (-60.0, -20.0))

    def test_ellipse(self):
        g = read_entities([("ELLIPSE", [(8, "0"), (10, 80), (20, 0), (30, 0), (11, 10), (21, 4), (31, 0),
                                       (40, 0.4), (41, 0.3), (42, 4.0)])])
        a = math.hypot(10, 4)
        b = 0.4 * a
        ux, uy = 10 / a, 4 / a
        for x, y in g.pieces[0][1]:
            u = ((x - 80) * ux + y * uy) / a
            v = (-(x - 80) * uy + y * ux) / b
            self.assertAlmostEqual(u * u + v * v, 1.0, places=9)

    def test_rational_spline_quarter_circle(self):
        w = math.sqrt(0.5)
        tags = [(8, "0"), (70, 12), (71, 2), (72, 6), (73, 3)]
        tags += [(40, k) for k in (0, 0, 0, 1, 1, 1)]
        tags += [(41, k) for k in (1, w, 1)]
        for x, y in ((10, 0), (10, 10), (0, 10)):
            tags += [(10, x), (20, y), (30, 0)]
        pts = read_entities([("SPLINE", tags)]).pieces[0][1]
        for x, y in pts:
            self.assertAlmostEqual(math.hypot(x, y), 10.0, places=9)

    def test_cubic_spline_equals_bezier(self):
        P = [(0, 0), (10, 20), (30, -10), (40, 10)]
        tags = [(8, "0"), (70, 8), (71, 3), (72, 8), (73, 4)]
        tags += [(40, k) for k in (0, 0, 0, 0, 1, 1, 1, 1)]
        for x, y in P:
            tags += [(10, x), (20, y), (30, 0)]
        pts = read_entities([("SPLINE", tags)]).pieces[0][1]

        def bez(t):
            c = [(1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3]
            return sum(ci * p[0] for ci, p in zip(c, P)), sum(ci * p[1] for ci, p in zip(c, P))

        ref = SegmentIndex([[bez(k / 4000) for k in range(4001)]], 0.5)
        self.assertGreater(len(pts), 10)
        for p in pts:
            self.assertLess(ref.dist(p, 0.05), 1e-4)

    def test_fit_point_spline_passes_through_its_fit_points(self):
        fit = [(0, 30), (10, 40), (25, 32), (40, 45), (55, 30), (70, 38)]
        tags = [(8, "0"), (70, 8), (71, 3), (74, len(fit))]
        for x, y in fit:
            tags += [(11, x), (21, y), (31, 0)]
        pts = read_entities([("SPLINE", tags)]).pieces[0][1]
        for f in fit:
            self.assertLess(min(math.dist(f, p) for p in pts), 1e-9)

    def test_rejects_binary_and_garbage(self):
        with tempfile.TemporaryDirectory() as tmp:
            b = os.path.join(tmp, "binary.dxf")
            with open(b, "wb") as fh:
                fh.write(b"Binary DXF\r\n\x1a\x00" + b"\x00" * 64)
            with self.assertRaises(dpo.DXFError):
                dpo.read_dxf(b)
            t = os.path.join(tmp, "garbage.dxf")
            with open(t, "w") as fh:
                fh.write("hello\nworld\n")
            with self.assertRaises(dpo.DXFError):
                dpo.read_dxf(t)

    def test_r12_output_reads_back_identically(self):
        doc, g = load("fragmented_part.dxf")
        x, _ = dpo.suggest_join_tolerance(g)
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=x))
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.01))
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "out.dxf")
            dpo.write_output(out, "r12", r, j, doc.layers, doc.insunits, orient="keep", inner_first=False)
            back = dpo.read_dxf(out)
        polys = [e for e in back.entities if e.type == "POLYLINE"]
        self.assertEqual(len(polys), len(r.items))
        for e, it in zip(polys, r.items):
            verts = [dict((c, float(v)) for c, v in vt if c in (10, 20, 42)) for vt in e.vertices]
            self.assertEqual(len(verts), it["n_out"])
            for v, x0, y0, b0 in zip(verts, it["x"], it["y"], it["b"]):
                self.assertAlmostEqual(v[10], x0, places=9)
                self.assertAlmostEqual(v[20], y0, places=9)
                self.assertAlmostEqual(v.get(42, 0.0), b0, places=9)


if __name__ == "__main__":
    unittest.main()
