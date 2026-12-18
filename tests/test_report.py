"""The report card of step 4: score, checks and one-click fixes."""
import unittest

from helpers import c_shape, dpo, geometry, load


def run(geom, x, min_fragment=0.0, **simp):
    j = dpo.join_geometry(geom, dpo.JoinOptions(tol=x, min_fragment=min_fragment))
    r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(**simp))
    return j, r, dpo.quality_report(geom, j, r, "mm")


def item(rep, key):
    return next((it for it in rep["items"] if it["key"] == key), None)


class ReportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        doc, cls.g = load("fragmented_part.dxf")
        cls.x, _ = dpo.suggest_join_tolerance(cls.g)

    def test_clean_part_is_ready_for_cad(self):
        j, r, rep = run(self.g, self.x, eps=0.01)
        self.assertEqual((rep["score"], rep["label"]), (92, "Ready for CAD"))
        self.assertEqual(item(rep, "accuracy")["status"], "ok")
        self.assertEqual(item(rep, "gaps")["status"], "ok")              # the hidden line is meant to be open
        self.assertEqual(item(rep, "drawing_crossings")["penalty"], 8)  # it crosses the hole and the slot
        self.assertTrue(rep["text"].startswith("Quality score 92/100"))

    def test_unjoined_gaps_are_found_and_fixed_in_one_click(self):
        j, r, rep = run(self.g, 0.0003, eps=0.01)
        gaps = item(rep, "gaps")
        self.assertEqual((gaps["status"], gaps["penalty"]), ("warn", 30))
        self.assertLess(rep["score"], 70)
        kind, new_x = gaps["fix"]
        self.assertEqual(kind, "join_x")
        self.assertGreater(new_x, max(gaps["sizes"]))
        j, r, rep = run(self.g, new_x, eps=0.01)                         # what the 'join them' link does
        self.assertEqual(item(rep, "gaps")["status"], "ok")
        self.assertGreaterEqual(rep["score"], 90)

    def test_form_tolerance_tighter_than_the_joining_fails(self):
        j, r, rep = run(self.g, self.x, eps=0.01, band_locked=True, band=0.0005)
        acc = item(rep, "accuracy")
        self.assertEqual((acc["status"], acc["penalty"]), ("fail", 40))
        self.assertIn("lower the gap x", acc["text"])

    def test_score_is_never_negative(self):
        j, r, rep = run(self.g, 0.0003, eps=0.01, band_locked=True, band=0.00001)
        self.assertTrue(0 <= rep["score"] <= 100)

    def test_crossings_created_with_repair_off_offer_the_repair(self):
        g = geometry([("0", c_shape(), True)])
        j, r, rep = run(g, 1e-6, eps=0.15, arcs=False, fix_crossings=False)
        cr = item(rep, "crossings")
        self.assertEqual((cr["status"], cr["penalty"], cr["fix"]), ("fail", 30, ("fix_crossings", True)))
        j, r, rep = run(g, 1e-6, eps=0.15, arcs=False, fix_crossings=True)
        self.assertEqual(item(rep, "crossings")["status"], "ok")

    def test_short_segments_and_debris(self):
        big = [(0, 0), (100, 0), (100, 50), (0.004, 50), (0, 49.996)]          # one 0.006 long corner cut
        dots = [[(30 + k * 5, 20), (30.1 + k * 5, 20), (30.1 + k * 5, 20.1)] for k in range(3)]
        g = geometry([("0", big, True)] + [("0", d, True) for d in dots])
        j, r, rep = run(g, 1e-6, eps=0.001, protect_corners=False)
        short = item(rep, "short")
        self.assertEqual((short["status"], short["fix"][0]), ("warn", "min_seg"))
        tiny = item(rep, "tiny")
        self.assertEqual((tiny["status"], len(tiny["points"]), tiny["fix"][0]), ("warn", 3, "min_fragment"))
        j, r, rep = run(g, 1e-6, min_fragment=tiny["fix"][1], eps=0.001, protect_corners=False)
        self.assertIsNone(item(rep, "tiny"))
        self.assertEqual(r.stats["polylines"], 1)


if __name__ == "__main__":
    unittest.main()
