import math
import unittest

from helpers import dpo, geometry, hausdorff, load


class FragmentedPart(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        doc, cls.g = load("fragmented_part.dxf")
        cls.x, _ = dpo.suggest_join_tolerance(cls.g)
        cls.j = dpo.join_geometry(cls.g, dpo.JoinOptions(tol=cls.x))

    def test_join(self):
        s = self.j.stats
        self.assertEqual((s["closed"], s["open"]), (3, 1))     # outline, hole, slot + a hidden line
        self.assertGreater(s["duplicates"], 0)
        self.assertLess(s["max_snap"], 0.005)

    def test_suggested_gap(self):
        x, why = dpo.suggest_join_tolerance(self.g)
        self.assertTrue(0.002 < x < 0.05)
        self.assertIn("Suggested", why)

    def test_simplification_reaches_the_minimum(self):
        r = dpo.simplify_all(self.j.chains, dpo.SimplifyOptions(eps=0.01))
        # rounded rectangle 8 + circle 2 + slot 4 + line 2
        self.assertLessEqual(r.stats["n_out"], 17)
        self.assertGreaterEqual(r.stats["arcs"], 8)
        self.assertEqual((r.stats["outer"], r.stats["holes"]), (1, 2))

    def test_result_never_leaves_the_band(self):
        for method in ("dp", "vw"):
            for eps in (0.002, 0.01, 0.05):
                for arcs in (True, False):
                    with self.subTest(method=method, eps=eps, arcs=arcs):
                        r = dpo.simplify_all(self.j.chains, dpo.SimplifyOptions(
                            eps=eps, algorithm=method, arcs=arcs, min_segment=True, min_segment_len=3.0))
                        self.assertLessEqual(r.stats["maxdev"], eps)
                        self.assertLessEqual(hausdorff(self.j.chains, r.items, eps), eps * (1 + 1e-6) + 1e-9)

    def test_form_limit_caps_the_tolerance(self):
        r = dpo.simplify_all(self.j.chains, dpo.SimplifyOptions(eps=1.0, band_locked=True, band=0.02))
        self.assertEqual(r.stats["eps"], 0.02)
        self.assertLessEqual(r.stats["maxdev"], 0.02)


class SmallCases(unittest.TestCase):
    @staticmethod
    def chain(pts, closed=True):
        return dpo.join_geometry(geometry([("0", pts, closed)]), dpo.JoinOptions(tol=1e-6))

    def test_short_segments_are_merged_only_inside_the_band(self):
        sq = [(0, 0.01), (0.01, 0), (9.99, 0), (10, 0.01), (10, 9.99), (9.99, 10), (0.01, 10), (0, 9.99)]
        j = self.chain(sq)
        for eps, expected in ((0.001, 8), (0.02, 4)):
            r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=eps, protect_corners=False, arcs=False,
                                                               min_segment=True, min_segment_len=0.1))
            self.assertEqual(r.items[0]["n_out"], expected)
            self.assertLessEqual(r.stats["maxdev"], eps)

    def test_circle_becomes_two_arcs(self):
        circle = [(10 * math.cos(2 * math.pi * k / 97), 10 * math.sin(2 * math.pi * k / 97)) for k in range(97)]
        j = self.chain(circle)
        for method in ("dp", "vw", "none"):
            it = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.02, algorithm=method)).items[0]
            self.assertEqual((it["n_out"], it["arcs"], it["closed"]), (2, 2, True))

    def test_sharp_corners_stay_exact(self):
        pts = [(0, 0), (50, 0), (50, 20)]
        pts += [(40 + 10 * math.cos(math.radians(3 * k)), 20 + 10 * math.sin(math.radians(3 * k)))
                for k in range(1, 31)]
        pts += [(0, 30)]
        it = dpo.simplify_all(self.chain(pts).chains, dpo.SimplifyOptions(eps=0.5)).items[0]
        verts = list(zip(it["x"], it["y"]))
        for corner in ((0, 0), (50, 0), (0, 30)):
            self.assertTrue(any(math.dist(corner, v) < 1e-9 for v in verts))
        self.assertEqual(it["arcs"], 1)


class ExampleFiles(unittest.TestCase):
    def test_points_are_linked_into_polylines(self):
        doc, g = load("point_outline.dxf")
        x, _ = dpo.suggest_join_tolerance(g)
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=x))
        self.assertEqual((j.stats["closed"], j.stats["open"]), (1, 1))

    def test_outline_on_the_xz_plane_is_detected(self):
        doc, g = load("xz_plane_outline.dxf")
        self.assertEqual(g.plane, "XZ")
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=1e-6))
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.01))
        self.assertEqual(r.stats["closed"], 1)
        self.assertLessEqual(r.stats["maxdev"], 0.01)

    def test_suggested_gap_never_collapses_short_pieces(self):
        doc, g = load("profile_with_dirt.dxf")       # 0.05 long lines plus an open speck of dirt
        x, why = dpo.suggest_join_tolerance(g)
        self.assertLess(x, 0.025)
        self.assertIn("collapse", why)
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=x))
        self.assertEqual(len(j.chains), 6)           # the profile and five specks
        self.assertEqual(max(len(pts) for _, pts, _ in j.chains), 2400)

    def test_report_fails_when_joining_distorts_the_drawing(self):
        doc, g = load("profile_with_dirt.dxf")
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=0.5))   # far above the length of the lines
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.01))
        acc = next(it for it in dpo.quality_report(g, j, r)["items"] if it["key"] == "accuracy")
        self.assertEqual((acc["status"], acc["penalty"]), ("fail", 40))
        self.assertIn("distorted", acc["text"])

    def test_freeform_outline_becomes_light(self):
        doc, g = load("flower_outline_6k.dxf")
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=1e-6))
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.01))
        self.assertEqual(r.stats["n_in"], 6000)
        self.assertLess(r.stats["n_out"], 200)
        self.assertGreater(r.stats["arcs"], 50)
        self.assertLessEqual(hausdorff(j.chains, r.items, 0.01), 0.01 * (1 + 1e-6))


if __name__ == "__main__":
    unittest.main()
