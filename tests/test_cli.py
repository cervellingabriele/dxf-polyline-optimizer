import contextlib
import io
import os
import tempfile
import unittest

from helpers import dpo, example


def run_cli(args):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        rc = dpo.main(args)
    return rc, out.getvalue(), err.getvalue()


class CommandLine(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name

    def read(self, name):
        with open(os.path.join(self.tmp, name)) as fh:
            return fh.read()

    def test_batch_mode_writes_a_dxf(self):
        out = os.path.join(self.tmp, "out.dxf")
        rc, text, _ = run_cli([example("fragmented_part.dxf"), "-o", out, "--limit", "0.05", "--reference"])
        self.assertEqual(rc, 0)
        for words in ("Simplify", "form tolerance", "OK", "Quality score 92/100"):
            self.assertIn(words, text)
        dxf = self.read("out.dxf")
        self.assertIn("POLYLINE", dxf)
        self.assertIn("ORIGINAL_REFERENCE", dxf)

    def test_lines_and_arcs_format(self):
        out = os.path.join(self.tmp, "lines.dxf")
        rc, _, _ = run_cli([example("fragmented_part.dxf"), "-o", out, "--format", "r12lines"])
        self.assertEqual(rc, 0)
        dxf = self.read("lines.dxf")
        self.assertIn("\nARC\n", dxf)
        self.assertIn("\nLINE\n", dxf)
        self.assertNotIn("POLYLINE", dxf)

    def test_r2010_uses_ezdxf_or_falls_back_to_r12(self):
        out = os.path.join(self.tmp, "r2010.dxf")
        rc, text, _ = run_cli([example("entity_zoo.dxf"), "-o", out, "--format", "r2010"])
        self.assertEqual(rc, 0)
        dxf = self.read("r2010.dxf")
        if dpo.ezdxf_available():
            self.assertIn("LWPOLYLINE", dxf)
        else:
            self.assertIn("POLYLINE", dxf)
            self.assertIn("R12 instead", text)

    def test_console_without_unicode_symbols(self):
        """Redirected output on some systems uses a code page without ≤ or →."""
        raw = io.BytesIO()
        stream = io.TextIOWrapper(raw, encoding="cp1252")
        with contextlib.redirect_stdout(stream):
            rc = dpo.main([example("fragmented_part.dxf"), "-o", os.path.join(self.tmp, "cp.dxf"),
                           "--limit", "0.05"])
            stream.flush()
        text = raw.getvalue().decode("cp1252")
        self.assertEqual(rc, 0)
        self.assertIn("gaps <= ", text)
        self.assertIn("470 -> 16 vertices", text)
        self.assertIn("Quality score 92/100", text)

    def test_missing_file_is_reported(self):
        rc, _, err = run_cli([os.path.join(self.tmp, "nope.dxf"), "-o", os.path.join(self.tmp, "x.dxf")])
        self.assertEqual(rc, 2)
        self.assertIn("Error", err)


if __name__ == "__main__":
    unittest.main()
