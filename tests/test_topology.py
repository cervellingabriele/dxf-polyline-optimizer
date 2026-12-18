import math
import os
import tempfile
import unittest

from helpers import c_shape, dpo, geometry


def join(pieces):
    return dpo.join_geometry(geometry(pieces), dpo.JoinOptions(tol=1e-6))


def rect(x, y, w, h, n=40):
    corners = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
    pts = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        pts += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
    return pts


def circle(cx, cy, r, n=120, ccw=True):
    pts = [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    return pts if ccw else pts[::-1]



class TopologyTests(unittest.TestCase):
    def test_crossings_already_in_the_drawing_are_kept(self):
        j = join([("0", rect(0, 0, 10, 10), True), ("0", rect(5, 5, 10, 10), True)])
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.05))
        self.assertEqual([it["n_out"] for it in r.items], [4, 4])
        self.assertEqual(len(r.stats["crossings_original"]), 2)
        self.assertFalse(r.stats["crossings_left"])

    def test_crossings_created_by_simplification_are_fixed(self):
        j = join([("0", c_shape(), True)])
        loose = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.15, arcs=False, fix_crossings=False))
        self.assertTrue(dpo.find_crossings(loose.items, 1e-4))          # the problem exists without the fix
        fixed = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.15, arcs=False))
        self.assertFalse(dpo.find_crossings(fixed.items, 1e-4))
        self.assertLessEqual(fixed.stats["maxdev"], 0.15)
        self.assertGreater(fixed.stats["crossings_fixed"], 0)

    def test_nested_outlines_and_export_order(self):
        j = join([("0", rect(0, 0, 100, 50)[::-1], True),       # outer, drawn clockwise on purpose
                  ("0", circle(25, 25, 15), True),                # hole
                  ("0", circle(25, 25, 8, ccw=False), True),      # island inside the hole
                  ("0", circle(25, 25, 3), True),                 # hole of the island
                  ("0", circle(75, 25, 10), True),                # second hole
                  ("0", [(110, 0), (120, 10)], False)])           # open line
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.01))
        self.assertEqual(sorted(it["depth"] for it in r.items if it["closed"]), [0, 1, 1, 2, 3])
        self.assertEqual((r.stats["outer"], r.stats["holes"]), (2, 3))
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "ordered.dxf")
            dpo.write_output(out, "r12", r, orient="outer_ccw", inner_first=True)
            back = dpo.read_dxf(out)
        seq = []
        for e in back.entities:
            verts = [dict((c, float(v)) for c, v in vt if c in (10, 20, 42)) for vt in e.vertices]
            closed = bool(int(dict(e.tags).get(70, "0")) & 1)
            item = {"x": [v[10] for v in verts], "y": [v[20] for v in verts],
                    "b": [v.get(42, 0.0) for v in verts], "closed": closed}
            seq.append((closed, dpo._signed_area(dpo.item_polygon(item, 0.01)) if closed else 0.0))
        self.assertFalse(seq[0][0])                                   # open geometry first
        areas = [a for c, a in seq if c]
        self.assertTrue(areas[0] < 0 < areas[1] and areas[2] < 0 and areas[3] < 0)   # deepest first
        self.assertGreater(areas[-1], 4000)                           # outer outline last, counter-clockwise


if __name__ == "__main__":
    unittest.main()
