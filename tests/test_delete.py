"""Polylines deleted by hand in the view (spurious pieces, dirt on a scan)."""
import unittest

from helpers import dpo, geometry, load


def chains_of(j):
    return [(pts, closed) for _, pts, closed in j.chains]


class DeleteByHand(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.doc, cls.g = load("fragmented_part.dxf")
        cls.x, _ = dpo.suggest_join_tolerance(cls.g)
        cls.j = dpo.join_geometry(cls.g, dpo.JoinOptions(tol=cls.x))
        cls.line = [(pts, closed) for _, pts, closed in cls.j.chains if not closed]   # the hidden line

    def test_deleted_polyline_leaves_the_result_and_the_checks(self):
        r = dpo.simplify_all(self.j.chains, dpo.SimplifyOptions(eps=0.01))
        self.assertEqual(dpo.quality_report(self.g, self.j, r)["score"], 92)   # it crosses hole and slot
        a = dpo.drop_chains(self.j, self.line, 2 * self.x)
        self.assertEqual((len(a.chains), len(a.dropped), a.stats["open"], a.stats["deleted"]), (3, 1, 0, 1))
        r = dpo.simplify_all(a.chains, dpo.SimplifyOptions(eps=0.01))
        rep = dpo.quality_report(self.g, a, r)
        self.assertEqual((rep["score"], r.stats["polylines"]), (100, 3))
        row = next(it for it in rep["items"] if it["key"] == "deleted")
        self.assertEqual((row["status"], row["fix"], len(row["points"])), ("info", ("restore", True), 1))
        self.assertIn("Deleted by hand", rep["text"])
        self.assertEqual(len(self.j.chains), 4)                       # the join result is not changed

    def test_deletion_survives_a_new_gap_and_a_finer_sampling(self):
        for x, prec in ((self.x * 3, None), (self.x / 2, None), (self.x, self.g.diag * 2e-6)):
            with self.subTest(x=x, prec=prec):
                g = dpo.extract_geometry(self.doc, "auto", prec)
                j = dpo.join_geometry(g, dpo.JoinOptions(tol=x))
                a = dpo.drop_chains(j, self.line, 2 * max(x, self.x) + g.precision)
                self.assertEqual((len(a.chains), len(a.dropped)), (3, 1))

    def test_an_outline_touching_a_deleted_piece_is_kept(self):
        square = [(0, 0), (10, 0), (10, 10), (0, 10)]
        dirt = [(10, 5), (10.4, 5.1), (10.6, 4.8)]                    # starts on the square
        j = dpo.join_geometry(geometry([("0", square, True), ("0", dirt, False)]), dpo.JoinOptions(tol=0.01))
        self.assertEqual(len(j.chains), 2)
        a = dpo.drop_chains(j, [(dirt, False)], 0.02)
        self.assertEqual([c[2] for c in a.chains], [True])           # only the square is left
        b = dpo.drop_chains(j, [(square, True)], 0.02)
        self.assertEqual([c[2] for c in b.chains], [False])          # and the other way round

    def test_pieces_of_a_deleted_polyline_stay_deleted_with_a_smaller_gap(self):
        a = [(0, 0), (1, 0.2), (2, 0)]
        b = [(2.05, 0), (3, 0.3), (4, 0)]                              # 0.05 gap
        g = geometry([("0", a, False), ("0", b, False), ("0", [(0, 5), (4, 5)], False)])
        big = dpo.join_geometry(g, dpo.JoinOptions(tol=0.1))
        self.assertEqual(len(big.chains), 2)
        deleted = [(pts, closed) for pts, closed in chains_of(big) if pts[0][1] < 1]
        small = dpo.join_geometry(g, dpo.JoinOptions(tol=0.01))
        self.assertEqual(len(small.chains), 3)
        left = dpo.drop_chains(small, deleted, 2 * 0.1)
        self.assertEqual([pts[0][1] for _, pts, _ in left.chains], [5])

    def test_dirt_on_a_measured_profile(self):
        doc, g = load("profile_with_dirt.dxf")
        x, _ = dpo.suggest_join_tolerance(g)
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=x))
        dirt = [(pts, closed) for _, pts, closed in j.chains if len(pts) < 100]
        self.assertEqual(len(dirt), 5)
        a = dpo.drop_chains(j, dirt, 2 * x + g.precision)
        r = dpo.simplify_all(a.chains, dpo.SimplifyOptions(eps=0.01))
        rep = dpo.quality_report(g, a, r)
        self.assertEqual((r.stats["outer"], r.stats["holes"], r.stats["polylines"]), (1, 0, 1))
        self.assertEqual(rep["score"], 100)
        self.assertEqual(len(next(it for it in rep["items"] if it["key"] == "deleted")["points"]), 5)

    def test_nothing_to_drop(self):
        self.assertIs(dpo.drop_chains(self.j, [], 1.0), self.j)
        self.assertIs(dpo.drop_chains(self.j, [([(1e6, 1e6), (1e6 + 1, 1e6)], False)], 0.01), self.j)


if __name__ == "__main__":
    unittest.main()
