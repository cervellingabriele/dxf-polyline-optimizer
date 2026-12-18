"""Cross-checks against the open-source ezdxf library, used here as an
independent reader. The tests are skipped when ezdxf is not installed."""
import os
import tempfile
import unittest

from helpers import EXAMPLES, SegmentIndex, dpo, example

try:
    import ezdxf
    from ezdxf.disassemble import recursive_decompose
except ImportError:  # optional
    ezdxf = None


def reference_polylines(fn):
    """The drawing as polylines, as ezdxf reads and flattens it."""
    doc = ezdxf.readfile(fn)
    ents = []
    for e in recursive_decompose(doc.modelspace()):
        if e.dxftype() in ("LWPOLYLINE", "POLYLINE") and not (e.dxftype() == "POLYLINE" and e.is_3d_polyline):
            ents.extend(e.virtual_entities())
        else:
            ents.append(e)
    polys = []
    for e in ents:
        t = e.dxftype()
        if t == "SPLINE":
            polys.append([(v.x, v.y) for v in e.construction_tool().flattening(1e-4, segments=8)])
        elif t in ("ARC", "CIRCLE", "ELLIPSE"):
            polys.append([(v.x, v.y) for v in e.flattening(1e-4)])
        elif t == "LINE":
            polys.append([(e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)])
    return polys


def curves_drawing(path):
    """A modern DXF with splines, an ellipse and light polylines, as 3D software exports them."""
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    msp.add_ellipse((80, 0), major_axis=(10, 4), ratio=0.4, start_param=0.3, end_param=4.0)
    msp.add_spline([(0, 30), (10, 40), (25, 32), (40, 45), (55, 30), (70, 38)])          # fit points
    msp.add_open_spline([(0, 60), (10, 75), (30, 55), (45, 80), (60, 60), (75, 70)], degree=3)
    msp.add_rational_spline([(90, 30), (100, 50), (120, 30)], weights=[1, 0.6, 1], degree=2)
    msp.add_lwpolyline([(0, -20, 0), (20, -20, 0.5), (30, -30, 0), (40, -20, -1), (50, -20, 0)], format="xyb")
    msp.add_lwpolyline([(60, -20, 0), (80, -20, 0.3), (80, -35, 0)], format="xyb",
                       dxfattribs={"extrusion": (0, 0, -1)})
    doc.saveas(path)


@unittest.skipUnless(ezdxf, "ezdxf is not installed")
class EzdxfCrossCheck(unittest.TestCase):
    def assert_same_geometry(self, fn):
        g = dpo.extract_geometry(dpo.read_dxf(fn), "auto", 1e-4)
        mine = [pts + ([pts[0]] if closed else []) for _, pts, closed in g.pieces]
        ref = reference_polylines(fn)
        i_ref, i_mine = SegmentIndex(ref, 0.5), SegmentIndex(mine, 0.5)
        self.assertLess(max(i_ref.dist(p, 0.01) for P in mine for p in P), 3e-4)
        self.assertLess(max(i_mine.dist(p, 0.01) for P in ref for p in P), 3e-4)

    def test_blocks_and_coordinate_systems_match(self):
        self.assert_same_geometry(example("entity_zoo.dxf"))

    def test_splines_ellipses_and_light_polylines_match(self):
        with tempfile.TemporaryDirectory() as tmp:
            fn = os.path.join(tmp, "curves.dxf")
            curves_drawing(fn)
            self.assert_same_geometry(fn)

    def test_example_files_pass_the_audit(self):
        for name in sorted(os.listdir(EXAMPLES)):
            if name.lower().endswith(".dxf"):
                with self.subTest(name=name):
                    d = ezdxf.readfile(example(name))
                    self.assertFalse(d.audit().has_errors)

    def test_outputs_pass_the_audit(self):
        doc = dpo.read_dxf(example("fragmented_part.dxf"))
        g = dpo.extract_geometry(doc)
        x, _ = dpo.suggest_join_tolerance(g)
        j = dpo.join_geometry(g, dpo.JoinOptions(tol=x))
        r = dpo.simplify_all(j.chains, dpo.SimplifyOptions(eps=0.01))
        with tempfile.TemporaryDirectory() as tmp:
            for fmt in ("r12", "r12lines", "r2010"):
                with self.subTest(fmt=fmt):
                    out = os.path.join(tmp, f"out_{fmt}.dxf")
                    dpo.write_output(out, fmt, r, j, doc.layers, doc.insunits, include_reference=True)
                    d = ezdxf.readfile(out)
                    self.assertFalse(d.audit().has_errors)
                    self.assertGreater(len(list(d.modelspace())), 0)


if __name__ == "__main__":
    unittest.main()
