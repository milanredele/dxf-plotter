"""Tests for dxfplot7475.py.

Run from the repository root:

    python3 -m unittest discover -s tests -v

Needs ezdxf and pyserial (requirements.txt). The serial tests talk to a fake
plotter on a pseudo-terminal and are skipped on non-POSIX systems.
"""

from __future__ import annotations

import errno
import io
import os
import re
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / "dxfplot7475.py"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import dxfplot7475 as dp  # noqa: E402

POSIX = os.name == "posix"
if POSIX:
    from fakeplotter import FakePlotter  # noqa: E402


# --------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------

def make_dxf(path: Path) -> None:
    """A 625 x 350 mm test drawing: bigger than A3, so it needs 2 x 2 sheets.
    Has a closed polyline, a circle, an arc and a fan of lines."""
    import ezdxf
    doc = ezdxf.new()
    msp = doc.modelspace()
    msp.add_lwpolyline([(0, 0), (600, 0), (600, 350), (0, 350)], close=True)
    msp.add_circle((300, 175), 120)
    msp.add_arc((100, 100), 60, 0, 270)
    for x in range(0, 600, 25):
        msp.add_line((x, 0), (x + 50, 350))
    doc.saveas(path)


def make_ruler_dxf(path: Path) -> None:
    """One 100 mm horizontal line and one 50 mm vertical line."""
    import ezdxf
    doc = ezdxf.new()
    msp = doc.modelspace()
    msp.add_line((10, 10), (110, 10))
    msp.add_line((10, 20), (10, 70))
    doc.saveas(path)


def run_script(*args: str, stdin: str = "", timeout: float = 120) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        input=stdin, capture_output=True, text=True, timeout=timeout, cwd=ROOT,
    )


def commands(hpgl: str) -> list[str]:
    return [c for c in hpgl.replace("\n", "").split(";") if c]


def coords(cmd: str) -> list[tuple[int, int]]:
    nums = [int(n) for n in re.findall(r"-?\d+", cmd[2:])]
    return list(zip(nums[0::2], nums[1::2]))


class TempDirTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)

    def tearDown(self) -> None:
        self._tmp.cleanup()


# --------------------------------------------------------------------------
# Pure functions
# --------------------------------------------------------------------------

class GeometryTests(unittest.TestCase):
    def test_clip_segment_inside_unchanged(self):
        self.assertEqual(dp.clip_segment(1, 1, 5, 5, 0, 0, 10, 10), (1, 1, 5, 5))

    def test_clip_segment_crossing(self):
        x0, y0, x1, y1 = dp.clip_segment(-5, 5, 15, 5, 0, 0, 10, 10)
        self.assertAlmostEqual(x0, 0)
        self.assertAlmostEqual(x1, 10)
        self.assertEqual((y0, y1), (5, 5))

    def test_clip_segment_outside(self):
        self.assertIsNone(dp.clip_segment(-5, -5, -1, -1, 0, 0, 10, 10))

    def test_clip_polyline_keeps_runs_continuous(self):
        win = dp.BBox(0, 0, 10, 10)
        out = dp.clip_polyline([(2, 2), (5, 2), (5, 5), (2, 5)], win)
        self.assertEqual(len(out), 1, "an inside polyline must stay one stroke")
        out = dp.clip_polyline([(2, 2), (20, 2), (20, 5), (2, 5)], win)
        self.assertEqual(len(out), 2, "leaving and re-entering gives two strokes")

    def test_tile_count(self):
        self.assertEqual(dp.tile_count(100, 200, 10), 1)
        self.assertEqual(dp.tile_count(390, 200, 10), 2)
        self.assertEqual(dp.tile_count(391, 200, 10), 3)

    def test_parse_scale(self):
        self.assertAlmostEqual(dp.parse_scale("1:50"), 0.02)
        self.assertAlmostEqual(dp.parse_scale("0.5"), 0.5)

    def test_order_for_pen_does_not_lose_polylines(self):
        pls = [[(i, 0), (i, 1)] for i in range(20)]
        ordered = dp.order_for_pen([list(p) for p in pls])
        self.assertEqual(len(ordered), len(pls))
        self.assertEqual(sorted(map(sorted, ordered)), sorted(map(sorted, pls)))


class SplitTests(unittest.TestCase):
    def test_split_never_cuts_a_command(self):
        hpgl = "".join(f"PD{i},{i},{i+1},{i+1};" for i in range(500))
        chunks = dp.Plotter._split(hpgl.encode(), 200)
        self.assertEqual(b"".join(chunks).decode(), hpgl)
        for c in chunks:
            self.assertTrue(c.endswith(b";"))
            self.assertLessEqual(len(c), 200)


class HpglTests(unittest.TestCase):
    def test_test_square_is_100mm(self):
        cmds = commands(dp.test_square_hpgl(100))
        pts = [p for c in cmds if c[:2] in ("PU", "PD") for p in coords(c)]
        xs = {x for x, _ in pts}
        ys = {y for _, y in pts}
        self.assertEqual(max(xs) - min(xs), 4000)   # 100 mm * 40 units/mm
        self.assertEqual(max(ys) - min(ys), 4000)
        self.assertNotIn("SC", "".join(cmds))

    def test_long_polyline_split_into_small_pd(self):
        pl = [(float(i), float(i % 7)) for i in range(200)]
        tile = dp.Tile(0, 0, dp.BBox(0, 0, 300, 200), [pl])
        cmds = commands(dp.to_hpgl(tile, 2.0, 1, None, False, "A3"))
        pd = [c for c in cmds if c.startswith("PD")]
        self.assertTrue(pd)
        for c in pd:
            self.assertLessEqual(len(coords(c)), 12)


# --------------------------------------------------------------------------
# Whole script, dry run
# --------------------------------------------------------------------------

class DryRunTests(TempDirTest):
    def test_plan(self):
        dxf = self.tmp / "t.dxf"
        make_dxf(dxf)
        r = run_script(str(dxf), "--plan")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("625.0 x 350.0 mm", r.stdout)   # the last fan line ends at x=625
        self.assertRegex(r.stdout, r"A3 .* 2 x 2 +4")

    def test_dry_run_writes_valid_tiles(self):
        dxf = self.tmp / "t.dxf"
        make_dxf(dxf)
        out = self.tmp / "tiles"
        r = run_script(str(dxf), "--paper", "A3", "--dry-run", "-o", str(out))
        self.assertEqual(r.returncode, 0, r.stderr)
        files = sorted(out.glob("tile_*.hpgl"))
        self.assertEqual([f.name for f in files],
                         ["tile_r1c1.hpgl", "tile_r1c2.hpgl",
                          "tile_r2c1.hpgl", "tile_r2c2.hpgl"])
        lim_x, lim_y = dp.HARD_CLIP["A3"]
        for f in files:
            cmds = commands(f.read_text())
            self.assertEqual(cmds[0], "IN")
            self.assertEqual(cmds[-2:], ["PU", "SP0"])
            self.assertFalse(any(c.startswith("SC") for c in cmds), "SC breaks 1:1")
            for c in cmds:
                if c[:2] in ("PU", "PD"):
                    if c[:2] == "PD":
                        self.assertLessEqual(len(coords(c)), 12)
                    for x, y in coords(c):
                        self.assertTrue(0 <= x <= lim_x and 0 <= y <= lim_y,
                                        f"{f.name}: {x},{y} outside A3 hard clip")

    def test_one_to_one_scale(self):
        dxf = self.tmp / "ruler.dxf"
        make_ruler_dxf(dxf)
        out = self.tmp / "tiles"
        r = run_script(str(dxf), "--paper", "A4", "--dry-run", "--no-registration",
                       "--no-join", "-o", str(out))
        self.assertEqual(r.returncode, 0, r.stderr)
        cmds = commands((out / "tile_r1c1.hpgl").read_text())
        strokes = []
        for a, b in zip(cmds, cmds[1:]):
            if a.startswith("PU") and b.startswith("PD"):
                (x0, y0), (x1, y1) = coords(a)[0], coords(b)[-1]
                strokes.append((abs(x1 - x0), abs(y1 - y0)))
        self.assertIn((4000, 0), strokes, "100 mm line must be 4000 plotter units")
        self.assertIn((0, 2000), strokes, "50 mm line must be 2000 plotter units")

    def test_port_auto_is_not_resolved_in_dry_run(self):
        dxf = self.tmp / "t.dxf"
        make_dxf(dxf)
        r = run_script(str(dxf), "--paper", "A3", "--dry-run", "--port", "auto",
                       "-o", str(self.tmp / "tiles"))
        self.assertEqual(r.returncode, 0, r.stderr)


# --------------------------------------------------------------------------
# Port discovery and error messages
# --------------------------------------------------------------------------

class PortTests(unittest.TestCase):
    def test_resolve_port_passes_names_through(self):
        self.assertEqual(dp.resolve_port("/dev/ttyUSB3"), "/dev/ttyUSB3")

    def test_resolve_port_auto_single(self):
        with mock.patch.object(dp, "find_ports", return_value=[
                ("/dev/ttyUSB0", "FT232R [0403:6001]", True),
                ("/dev/ttyS0", "", False)]):
            with redirect_stdout(io.StringIO()):
                self.assertEqual(dp.resolve_port("auto"), "/dev/ttyUSB0")

    def test_resolve_port_auto_none(self):
        with mock.patch.object(dp, "find_ports", return_value=[("/dev/ttyS0", "", False)]):
            with self.assertRaises(SystemExit) as cm:
                dp.resolve_port("auto")
        self.assertIn("no USB serial adapter", str(cm.exception))

    def test_resolve_port_auto_several(self):
        with mock.patch.object(dp, "find_ports", return_value=[
                ("/dev/ttyUSB0", "", True), ("/dev/ttyUSB1", "", True)]):
            with self.assertRaises(SystemExit) as cm:
                dp.resolve_port("auto")
        self.assertIn("/dev/ttyUSB1", str(cm.exception))

    def test_open_error_hints(self):
        self.assertIn("--list-ports", dp.open_error_hint("/dev/x", errno.ENOENT))
        self.assertIn("in use", dp.open_error_hint("/dev/x", errno.EBUSY))
        self.assertIn("permission denied", dp.open_error_hint("/dev/x", errno.EACCES))

    def test_list_ports_runs(self):
        r = run_script("--list-ports")
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_missing_device(self):
        r = run_script("--test-square", "--port", "/dev/no-such-plotter-device")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("no such device", r.stderr)

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux only")
    def test_macos_name_rejected_on_linux(self):
        r = run_script("--test-square", "--port", "/dev/cu.usbserial-X")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("macOS device name", r.stderr)


# --------------------------------------------------------------------------
# Talking to a (fake) plotter
# --------------------------------------------------------------------------

@unittest.skipUnless(POSIX, "needs a pseudo-terminal")
class SerialTests(TempDirTest):
    def test_test_square_over_serial(self):
        with FakePlotter() as fp:
            r = run_script("--test-square", "--port", fp.port)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(commands(fp.hpgl), commands(dp.test_square_hpgl()) + ["PU", "SP0"])
        self.assertGreater(fp.esc_b_queries, 0)
        self.assertFalse(fp.overflowed)

    def test_full_plot_matches_dry_run_and_never_overflows(self):
        dxf = self.tmp / "t.dxf"
        make_dxf(dxf)
        out = self.tmp / "tiles"
        r = run_script(str(dxf), "--paper", "A3", "--dry-run", "-o", str(out))
        self.assertEqual(r.returncode, 0, r.stderr)
        expected = []
        for f in sorted(out.glob("tile_*.hpgl")):
            expected += commands(f.read_text())

        # Slow drain so the handshake actually has to hold the sender back.
        with FakePlotter(drain_bytes_per_s=1500) as fp:
            r = run_script(str(dxf), "--paper", "A3", "--port", fp.port,
                           stdin="\n" * 4)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("All sheets plotted", r.stdout)
        self.assertFalse(fp.overflowed, "sender overran the 1 KB plotter buffer")
        # close() parks the pen once more at the very end
        self.assertEqual(commands(fp.hpgl), expected + ["PU", "SP0"])

    def test_falls_back_to_timed_pacing_without_esc_b(self):
        with FakePlotter(answer_esc_b=False) as fp:
            r = run_script("--test-square", "--port", fp.port, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("did not answer ESC.B", r.stderr)
        self.assertEqual(commands(fp.hpgl), commands(dp.test_square_hpgl()) + ["PU", "SP0"])

    def test_busy_port_fails_cleanly(self):
        import serial
        with FakePlotter() as fp:
            holder = serial.Serial(fp.port, exclusive=True)
            try:
                r = run_script("--test-square", "--port", fp.port)
            finally:
                holder.close()
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("in use by another program", r.stderr)


if __name__ == "__main__":
    unittest.main()
