#!/usr/bin/env python3
"""
dxfplot7475 - tile a DXF drawing across A3/A4 sheets and plot it at 1:1
on an HP 7475A pen plotter over a USB-to-serial adapter (macOS/Linux).

Pipeline:
  DXF -> paths -> bounding box -> pick scale -> flatten at that scale
      -> join chains -> tile grid -> clip per tile
      -> HP-GL (plotter units, no SC scaling, so 1:1 is exact)
      -> serial send with ESC.B buffer-space handshaking

Dependencies:  pip3 install ezdxf pyserial
Optional:      matplotlib + fonttools  (lets ezdxf stroke TEXT/MTEXT)

Examples:
  # Inspect only: how many sheets, on A3 vs A4?
  python3 dxfplot7475.py drawing.dxf --plan

  # Write .hpgl files to disk without touching the plotter
  python3 dxfplot7475.py drawing.dxf --paper A3 --dry-run -o tiles/

  # Which serial ports look like a USB-serial adapter?
  python3 dxfplot7475.py --list-ports

  # Plot for real (macOS / Linux / let the script pick the only adapter)
  python3 dxfplot7475.py drawing.dxf --paper A3 --port /dev/cu.usbserial-A5XK3RJT
  python3 dxfplot7475.py drawing.dxf --paper A3 --port /dev/ttyUSB0
  python3 dxfplot7475.py drawing.dxf --paper A3 --port auto

  # Check the scale before wasting paper
  python3 dxfplot7475.py --test-square --port /dev/cu.usbserial-A5XK3RJT

  # Shrink the whole drawing onto one A3, or use a fixed architectural ratio
  python3 dxfplot7475.py drawing.dxf --paper A3 --fit --dry-run -o tiles/
  python3 dxfplot7475.py drawing.dxf --paper A3 --scale 1:50 --dry-run -o tiles/
"""

from __future__ import annotations

import argparse
import errno
import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Sequence

# --------------------------------------------------------------------------
# Plotter constants
# --------------------------------------------------------------------------

# The 7475A works in "plotter units" of 0.025 mm. This is exact, and because we
# never issue an SC (scale) command, 1 mm of drawing == 40 plotter units == 1 mm
# of ink. That is the whole basis of the 1:1 guarantee here.
UNITS_PER_MM = 40.0

# Hard-clip limits from the HP 7475A manual, in plotter units, landscape.
# These are smaller than the physical sheet -- the pen carriage cannot reach
# the edges. Anything outside is silently dropped by the plotter, so we tile
# against these numbers rather than 420x297 / 297x210.
HARD_CLIP = {
    "A4": (11040, 7721),    # 276.00 x 193.03 mm
    "A3": (16158, 11040),   # 403.95 x 276.00 mm
}

BUFFER_BYTES = 1024         # 7475A I/O buffer
ESC = b"\x1b"

# --------------------------------------------------------------------------
# Geometry helpers
# --------------------------------------------------------------------------

Point = tuple[float, float]
Polyline = list[Point]


@dataclass
class BBox:
    minx: float
    miny: float
    maxx: float
    maxy: float

    @property
    def width(self) -> float:
        return self.maxx - self.minx

    @property
    def height(self) -> float:
        return self.maxy - self.miny


def bbox_of(polylines: Sequence[Polyline]) -> BBox:
    xs_min = ys_min = float("inf")
    xs_max = ys_max = float("-inf")
    for pl in polylines:
        for x, y in pl:
            if x < xs_min:
                xs_min = x
            if x > xs_max:
                xs_max = x
            if y < ys_min:
                ys_min = y
            if y > ys_max:
                ys_max = y
    if xs_min == float("inf"):
        raise ValueError("no geometry found in drawing")
    return BBox(xs_min, ys_min, xs_max, ys_max)


def clip_segment(
    x0: float, y0: float, x1: float, y1: float,
    xmin: float, ymin: float, xmax: float, ymax: float,
) -> tuple[float, float, float, float] | None:
    """Liang-Barsky clip of one segment to an axis-aligned rectangle."""
    dx = x1 - x0
    dy = y1 - y0
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - xmin), (dx, xmax - x0), (-dy, y0 - ymin), (dy, ymax - y0)):
        if p == 0.0:
            if q < 0.0:
                return None          # parallel and outside
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return None
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return None
                if r < t1:
                    t1 = r
    return (x0 + t0 * dx, y0 + t0 * dy, x0 + t1 * dx, y0 + t1 * dy)


def clip_polyline(pl: Polyline, win: BBox) -> list[Polyline]:
    """Clip a polyline to a window, stitching consecutive surviving segments
    back into continuous runs so the pen does not lift unnecessarily."""
    out: list[Polyline] = []
    current: Polyline = []
    eps = 1e-9

    for (x0, y0), (x1, y1) in zip(pl, pl[1:]):
        seg = clip_segment(x0, y0, x1, y1, win.minx, win.miny, win.maxx, win.maxy)
        if seg is None:
            if len(current) > 1:
                out.append(current)
            current = []
            continue
        cx0, cy0, cx1, cy1 = seg
        if current and abs(current[-1][0] - cx0) < eps and abs(current[-1][1] - cy0) < eps:
            current.append((cx1, cy1))
        else:
            if len(current) > 1:
                out.append(current)
            current = [(cx0, cy0), (cx1, cy1)]

    if len(current) > 1:
        out.append(current)
    return out


def join_polylines(polylines: list[Polyline], tol: float = 0.01) -> list[Polyline]:
    """Merge polylines whose endpoints coincide into continuous chains.

    Exploded DXF geometry arrives as thousands of separate two-point LINEs
    that share endpoints. Drawn as-is, every junction costs a PU/PD pair:
    a solenoid actuation, a pause, and on a fibre-tip pen a small blob of
    ink. Chaining them removes almost all of those lifts.

    `tol` is in mm. Endpoints are bucketed into a grid of that size and
    candidates are confirmed with a real distance test, so this stays
    linear-ish rather than quadratic. At a T-junction the choice of branch
    is arbitrary, which is fine -- it is still one continuous stroke."""
    if not polylines:
        return []
    cell = max(tol, 1e-9)

    def key(pt: Point) -> tuple[int, int]:
        return (int(math.floor(pt[0] / cell)), int(math.floor(pt[1] / cell)))

    ends: dict[tuple[int, int], list[tuple[int, int]]] = {}
    for i, pl in enumerate(polylines):
        for which, pt in ((0, pl[0]), (1, pl[-1])):
            ends.setdefault(key(pt), []).append((i, which))

    used = [False] * len(polylines)

    def find(pt: Point) -> tuple[int, int] | None:
        kx, ky = key(pt)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for i, which in ends.get((kx + dx, ky + dy), ()):
                    if used[i]:
                        continue
                    q = polylines[i][0] if which == 0 else polylines[i][-1]
                    if abs(q[0] - pt[0]) <= tol and abs(q[1] - pt[1]) <= tol:
                        return i, which
        return None

    out: list[Polyline] = []
    for i, pl in enumerate(polylines):
        if used[i]:
            continue
        used[i] = True
        chain: Polyline = list(pl)

        while True:                      # extend past the tail
            hit = find(chain[-1])
            if hit is None:
                break
            j, which = hit
            used[j] = True
            seg = polylines[j] if which == 0 else polylines[j][::-1]
            chain.extend(seg[1:])

        while True:                      # extend past the head
            hit = find(chain[0])
            if hit is None:
                break
            j, which = hit
            used[j] = True
            seg = polylines[j][::-1] if which == 0 else list(polylines[j])
            chain = seg[:-1] + chain

        out.append(chain)
    return out


def pen_up_travel(polylines: Sequence[Polyline], start: Point = (0.0, 0.0)) -> float:
    """Total distance the pen moves while lifted, including the trip from
    `start` to the first stroke."""
    total = 0.0
    cur = start
    for pl in polylines:
        total += math.hypot(pl[0][0] - cur[0], pl[0][1] - cur[1])
        cur = pl[-1]
    return total


def pen_down_length(polylines: Sequence[Polyline]) -> float:
    """Total inked distance."""
    total = 0.0
    for pl in polylines:
        for (x0, y0), (x1, y1) in zip(pl, pl[1:]):
            total += math.hypot(x1 - x0, y1 - y0)
    return total


def order_for_pen(polylines: list[Polyline],
                  start: Point | None = None) -> list[Polyline]:
    """Greedy nearest-neighbour ordering, allowing polylines to be drawn
    backwards. Cuts pen-up travel a lot on typical drawings; cheap enough
    for the few thousand polylines a single sheet holds."""
    if not polylines:
        return []
    remaining = list(polylines)

    if start is None:
        ordered = [remaining.pop(0)]
    else:
        # Begin near the plotter's origin corner rather than at whichever
        # polyline happened to come first out of the DXF.
        best_i, best_rev, best_d = 0, False, float("inf")
        for i, pl in enumerate(remaining):
            for rev, pt in ((False, pl[0]), (True, pl[-1])):
                d = (pt[0] - start[0]) ** 2 + (pt[1] - start[1]) ** 2
                if d < best_d:
                    best_d, best_i, best_rev = d, i, rev
        first = remaining.pop(best_i)
        ordered = [first[::-1] if best_rev else first]
    cur = ordered[0][-1]

    while remaining:
        best_i = 0
        best_d = float("inf")
        best_rev = False
        for i, pl in enumerate(remaining):
            for rev, pt in ((False, pl[0]), (True, pl[-1])):
                d = (pt[0] - cur[0]) ** 2 + (pt[1] - cur[1]) ** 2
                if d < best_d:
                    best_d, best_i, best_rev = d, i, rev
        pl = remaining.pop(best_i)
        if best_rev:
            pl = pl[::-1]
        ordered.append(pl)
        cur = pl[-1]
    return ordered


# --------------------------------------------------------------------------
# DXF loading
# --------------------------------------------------------------------------

def load_dxf(path: str, unit_scale: float,
             include_text: bool) -> tuple[list, dict[str, int]]:
    """Decompose model space into ezdxf Path objects, resolving blocks.

    Nothing is flattened here. Curves stay as curves until the final output
    scale is known, so the flattening tolerance can be expressed in mm of
    ink rather than mm of drawing. Returns (paths, skipped-type counts)."""
    try:
        import ezdxf
        from ezdxf import disassemble
        from ezdxf.path import make_path
    except ImportError:
        sys.exit("ezdxf is required:  pip3 install ezdxf")

    try:
        doc = ezdxf.readfile(path)
    except IOError:
        sys.exit(f"cannot open {path}")
    except ezdxf.DXFStructureError:
        sys.exit(f"{path} is not a valid DXF")

    text2path = None
    if include_text:
        try:
            from ezdxf.addons import text2path as _t2p
            text2path = _t2p
        except ImportError:
            pass

    paths: list = []
    skipped: dict[str, int] = {}

    msp = doc.modelspace()
    for entity in disassemble.recursive_decompose(msp):
        dxftype = entity.dxftype()

        if dxftype in ("TEXT", "MTEXT", "ATTRIB"):
            if text2path is None:
                skipped[dxftype] = skipped.get(dxftype, 0) + 1
                continue
            try:
                paths.extend(text2path.make_paths_from_entity(entity))
            except Exception:
                skipped[dxftype] = skipped.get(dxftype, 0) + 1
            continue

        try:
            paths.append(make_path(entity))
        except Exception:
            skipped[dxftype] = skipped.get(dxftype, 0) + 1

    return paths, skipped


def paths_bbox(paths: list, unit_scale: float) -> BBox:
    """Bounding box of unflattened paths, in mm. Exact for Bezier curves,
    so a fit factor derived from it can never be too generous."""
    from ezdxf.path import bbox as _pbbox
    ext = _pbbox(paths, fast=False)
    if not ext.has_data:
        raise ValueError("no geometry found in drawing")
    return BBox(ext.extmin.x * unit_scale, ext.extmin.y * unit_scale,
                ext.extmax.x * unit_scale, ext.extmax.y * unit_scale)


def flatten_paths(paths: list, sagitta: float,
                  total_scale: float) -> list[Polyline]:
    """Approximate curves with line segments and convert to mm.

    `total_scale` folds the DXF unit conversion together with the plot
    scale, so `sagitta` is a deviation in millimetres on the finished
    sheet. Plotting at 1:50 therefore emits fifty times fewer points for
    the same visible smoothness, instead of over-tessellating."""
    f = max(total_scale, 1e-12)
    distance = sagitta / f          # tolerance expressed in drawing units
    polylines: list[Polyline] = []
    for p in paths:
        subs = p.sub_paths() if hasattr(p, "sub_paths") else [p]
        for sp in subs:
            pts = [(v.x * f, v.y * f) for v in sp.flattening(distance=distance)]
            if len(pts) > 1:
                polylines.append(pts)
    return polylines


# --------------------------------------------------------------------------
# Tiling
# --------------------------------------------------------------------------

@dataclass
class Tile:
    col: int
    row: int
    window: BBox          # in drawing coordinates (mm)
    polylines: list[Polyline]
    draw_mm: float = 0.0        # inked distance
    up_raw_mm: float = 0.0      # pen-up travel before ordering
    up_opt_mm: float = 0.0      # pen-up travel after ordering


def usable_page_mm(paper: str, margin_mm: float) -> tuple[float, float]:
    ux, uy = HARD_CLIP[paper]
    return (ux / UNITS_PER_MM - 2 * margin_mm,
            uy / UNITS_PER_MM - 2 * margin_mm)


def tile_count(extent: float, page: float, overlap: float) -> int:
    if extent <= page + 1e-9:
        return 1
    step = page - overlap
    if step <= 0:
        raise ValueError("overlap is larger than the page")
    return math.ceil((extent - overlap) / step)


def parse_scale(text: str) -> float:
    """Accept '1:50', '1/50' or a bare factor like '0.02'."""
    s = text.strip().lower().replace("/", ":")
    try:
        if ":" in s:
            num, den = s.split(":", 1)
            f = float(num) / float(den)
        else:
            f = float(s)
    except (ValueError, ZeroDivisionError):
        raise ValueError(f"cannot read a scale from {text!r}; "
                         "use forms like 1:50 or 0.02")
    if f <= 0:
        raise ValueError("scale must be positive")
    return f


def scale_str(f: float) -> str:
    """Human-readable ratio: 0.02 -> '1:50', 2.0 -> '2:1'."""
    if abs(f - 1.0) < 1e-12:
        return "1:1"
    if f < 1.0:
        d = 1.0 / f
        return f"1:{d:.0f}" if abs(d - round(d)) < 0.05 else f"1:{d:.2f}"
    return f"{f:.0f}:1" if abs(f - round(f)) < 0.05 else f"{f:.2f}:1"


def scale_polylines(polylines: list[Polyline], f: float) -> list[Polyline]:
    if f == 1.0:
        return polylines
    return [[(x * f, y * f) for x, y in pl] for pl in polylines]


def fit_factor(bb: BBox, paper: str, margin: float) -> float:
    """Largest factor that puts the whole drawing on one sheet."""
    pw, ph = usable_page_mm(paper, margin)
    if bb.width <= 0 or bb.height <= 0:
        raise ValueError("drawing has zero extent in one axis")
    return min(pw / bb.width, ph / bb.height)


def centred_window(bb: BBox, paper: str, margin: float) -> BBox:
    """A single page-sized window with the drawing centred in it. Passing
    this to build_tiles yields exactly one tile with even slack."""
    pw, ph = usable_page_mm(paper, margin)
    dx = (pw - bb.width) / 2.0
    dy = (ph - bb.height) / 2.0
    return BBox(bb.minx - dx, bb.miny - dy, bb.maxx + dx, bb.maxy + dy)


def build_tiles(polylines: list[Polyline], bb: BBox, paper: str,
                overlap: float, margin: float) -> list[Tile]:
    pw, ph = usable_page_mm(paper, margin)
    ncols = tile_count(bb.width, pw, overlap)
    nrows = tile_count(bb.height, ph, overlap)
    step_x = pw - overlap
    step_y = ph - overlap

    tiles: list[Tile] = []
    for row in range(nrows):
        for col in range(ncols):
            ox = bb.minx + col * step_x
            oy = bb.miny + row * step_y
            win = BBox(ox, oy, ox + pw, oy + ph)
            clipped: list[Polyline] = []
            for pl in polylines:
                clipped.extend(clip_polyline(pl, win))

            # The pen parks at the origin corner of the plot area, which in
            # drawing coordinates is the bottom-left of the tile window.
            home = (win.minx, win.miny)
            raw = pen_up_travel(clipped, home)
            ordered = order_for_pen(clipped, home)
            tiles.append(Tile(col, row, win, ordered,
                              draw_mm=pen_down_length(ordered),
                              up_raw_mm=raw,
                              up_opt_mm=pen_up_travel(ordered, home)))
    return tiles


# --------------------------------------------------------------------------
# HP-GL generation
# --------------------------------------------------------------------------

def to_hpgl(tile: Tile, margin: float, pen: int, speed: int | None,
            registration: bool, paper: str) -> str:
    """Emit HP-GL for one tile. No SC command is issued, so user units are
    plotter units and the scale is fixed at 1:1 by construction."""
    parts: list[str] = ["IN;", f"SP{pen};"]
    if speed:
        parts.append(f"VS{speed};")

    def dev(x: float, y: float) -> tuple[int, int]:
        # drawing mm -> tile-local mm -> plotter units, offset by the margin
        return (round((x - tile.window.minx + margin) * UNITS_PER_MM),
                round((y - tile.window.miny + margin) * UNITS_PER_MM))

    if registration:
        # 10 mm corner ticks just inside the usable area: align tiles on these
        # rather than on the trimmed sheet edge.
        pw, ph = usable_page_mm(paper, margin)
        m = margin * UNITS_PER_MM
        w = pw * UNITS_PER_MM
        h = ph * UNITS_PER_MM
        t = 10 * UNITS_PER_MM
        for cx, cy, dx, dy in ((m, m, 1, 1), (m + w, m, -1, 1),
                               (m, m + h, 1, -1), (m + w, m + h, -1, -1)):
            parts.append(f"PU{round(cx + dx * t)},{round(cy)};PD{round(cx)},{round(cy)};"
                         f"PD{round(cx)},{round(cy + dy * t)};PU;")

    # A long polyline must not become one enormous PD command: a single command
    # bigger than the 1 KB buffer can never be accepted and the send would
    # deadlock. Splitting a PD into several PDs is semantically identical,
    # since the pen stays down and each one resumes from the current position.
    PTS_PER_PD = 12

    for pl in tile.polylines:
        x, y = dev(*pl[0])
        parts.append(f"PU{x},{y};")
        rest = [dev(px, py) for px, py in pl[1:]]
        for i in range(0, len(rest), PTS_PER_PD):
            group = rest[i:i + PTS_PER_PD]
            parts.append("PD" + ",".join(f"{a},{b}" for a, b in group) + ";")

    parts.append("PU;SP0;")
    return "\n".join(parts) + "\n"


def test_square_hpgl(size_mm: float = 100.0, pen: int = 1) -> str:
    """A square of known size plus a diagonal, for verifying scale with a ruler."""
    o = round(20 * UNITS_PER_MM)
    s = round(size_mm * UNITS_PER_MM)
    return (
        "IN;SP{p};\n"
        "PU{o},{o};PD{a},{o};PD{a},{a};PD{o},{a};PD{o},{o};\n"
        "PD{a},{a};PU;SP0;\n"
    ).format(p=pen, o=o, a=o + s)


# --------------------------------------------------------------------------
# Serial output with buffer handshaking
# --------------------------------------------------------------------------

IS_MAC = sys.platform == "darwin"
IS_LINUX = sys.platform.startswith("linux")


def _by_id_aliases() -> dict[str, str]:
    """Linux: map /dev/ttyUSB0 -> /dev/serial/by-id/usb-FTDI_...-if00-port0.
    The by-id name stays the same across replugging and reboots, unlike the
    ttyUSBn number, so it is the better thing to put in a shell alias."""
    out: dict[str, str] = {}
    base = "/dev/serial/by-id"
    if not os.path.isdir(base):
        return out
    for name in sorted(os.listdir(base)):
        link = os.path.join(base, name)
        out[os.path.realpath(link)] = link
    return out


def find_ports() -> list[tuple[str, str, bool]]:
    """(device, description, is_usb) for every serial port, USB adapters first."""
    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is required:  pip3 install pyserial")
    found: list[tuple[str, str, bool]] = []
    for p in list_ports.comports():
        dev = p.device
        if IS_MAC:
            # Always talk to the callout device; skip the built-in pseudo ports.
            if dev.startswith("/dev/tty."):
                dev = "/dev/cu." + dev[len("/dev/tty."):]
            if "Bluetooth" in dev or "debug-console" in dev:
                continue
        is_usb = p.vid is not None
        desc = p.description if p.description and p.description != "n/a" else ""
        if is_usb:
            desc += f"  [{p.vid:04x}:{p.pid:04x}]"
        found.append((dev, desc.strip(), is_usb))
    found.sort(key=lambda t: (not t[2], t[0]))
    return found


def no_adapter_hint() -> str:
    if IS_LINUX:
        return ("Check `dmesg | tail` after plugging the adapter in. If it shows "
                "the device being attached and then disconnected, brltty has "
                "claimed it (common with CH340/CH341 adapters): "
                "`sudo apt remove brltty`, then replug.")
    if IS_MAC:
        return ("Prolific/CH340 adapters may need the vendor driver; FTDI works "
                "out of the box. Check System Information > USB.")
    return ""


def list_ports_report() -> None:
    ports = find_ports()
    aliases = _by_id_aliases() if IS_LINUX else {}
    if not ports:
        print("No serial ports found.")
        hint = no_adapter_hint()
        if hint:
            print(hint)
        return
    print("Serial ports (USB adapters marked *):")
    for dev, desc, usb in ports:
        print(f"  {'*' if usb else ' '} {dev:<24} {desc}")
        if dev in aliases:
            print(f"      stable name: {aliases[dev]}")


def resolve_port(port: str) -> str:
    """Turn 'auto' into the one USB-serial adapter present; pass anything else
    through unchanged."""
    if port.lower() != "auto":
        return port
    usb = [dev for dev, _desc, is_usb in find_ports() if is_usb]
    if len(usb) == 1:
        print(f"--port auto: using {usb[0]}")
        return usb[0]
    if not usb:
        sys.exit("--port auto: no USB serial adapter found. " + no_adapter_hint())
    sys.exit("--port auto: more than one USB serial adapter, pick one with "
             "--port:\n  " + "\n  ".join(usb))


def open_error_hint(port: str, err_no: int | None) -> str:
    """Explain the usual reasons an open() fails, per platform."""
    if err_no == errno.ENOENT:
        return ("no such device. Run with --list-ports to see what is attached. "
                + no_adapter_hint())
    if err_no in (errno.EACCES, errno.EPERM):
        if IS_LINUX:
            group = "dialout"
            try:
                import grp
                group = grp.getgrgid(os.stat(port).st_gid).gr_name
            except (OSError, KeyError, ImportError):
                pass
            return (f"permission denied. Serial devices belong to the "
                    f"'{group}' group. Add yourself once with\n"
                    f"    sudo usermod -aG {group} $USER\n"
                    f"then log out and back in (or run `newgrp {group}`).")
        return "permission denied."
    if err_no in (errno.EBUSY, errno.EAGAIN, errno.EWOULDBLOCK):
        msg = ("the port is in use by another program (screen, minicom, a "
               "second dxfplot7475 run).")
        if IS_LINUX:
            msg += (" ModemManager probes new USB-serial devices and can hold "
                    "them for a few seconds; if this keeps happening, "
                    "`sudo systemctl stop ModemManager` or wait and retry.")
        return msg
    return ""


class Plotter:
    """Talks to the 7475A. The plotter has a ~1 KB buffer and no flow control
    you can rely on by default, so before every chunk we ask it how much room
    is left (ESC.B) and wait if the answer is too small. This is the difference
    between a clean plot and two seconds of drawing followed by garbage."""

    def __init__(self, port: str, baud: int = 9600, xonxoff: bool = False,
                 rtscts: bool = False, verbose: bool = False):
        try:
            import serial
        except ImportError:
            sys.exit("pyserial is required:  pip3 install pyserial")
        if port.startswith("/dev/tty.") and IS_MAC:
            print("warning: on macOS use the /dev/cu.* device, not /dev/tty.* -- "
                  "the tty device blocks waiting for carrier detect.", file=sys.stderr)
        if port.startswith("/dev/cu.") and IS_LINUX:
            sys.exit(f"{port} is a macOS device name. On Linux the adapter is "
                     "usually /dev/ttyUSB0 or /dev/ttyACM0; see --list-ports.")
        try:
            self.ser = serial.Serial(
                port=port, baudrate=baud, bytesize=8,
                parity=serial.PARITY_NONE, stopbits=1,
                xonxoff=xonxoff, rtscts=rtscts, timeout=2, write_timeout=30,
                # POSIX: take an flock on the device so a second run (or a
                # well-behaved terminal program) cannot interleave bytes.
                exclusive=True if os.name == "posix" else None,
            )
        except serial.SerialException as e:
            err_no = e.errno
            if err_no is None and isinstance(e.__context__, OSError):
                err_no = e.__context__.errno
            hint = open_error_hint(port, err_no)
            sys.exit(f"cannot open {port}: {hint or e}")
        self.verbose = verbose
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.ser.write(ESC + b".(")      # wake / enable remote mode
        self.ser.flush()
        time.sleep(0.2)

    def buffer_free(self, timeout: float = 3.0) -> int | None:
        """ESC.B -> plotter replies with free buffer bytes as ASCII, CR-terminated."""
        self.ser.reset_input_buffer()
        self.ser.write(ESC + b".B")
        self.ser.flush()
        resp = bytearray()
        deadline = time.time() + timeout
        while time.time() < deadline:
            c = self.ser.read(1)
            if not c:
                continue
            if c in b"\r\n":
                break
            if c.isdigit():
                resp += c
        if not resp:
            return None
        try:
            return int(resp)
        except ValueError:
            return None

    def send(self, hpgl: str, chunk_size: int = 200,
             progress: bool = True) -> None:
        data = hpgl.encode("ascii")
        chunks = self._split(data, chunk_size)
        total = len(chunks)
        handshake_ok = True

        for i, chunk in enumerate(chunks, 1):
            if handshake_ok:
                waited = 0.0
                while True:
                    free = self.buffer_free()
                    if free is None:
                        # No reply: fall back to pacing by transmission time.
                        print("\nnote: plotter did not answer ESC.B; falling back to "
                              "timed pacing. If output is corrupted, enable "
                              "--xonxoff and set the plotter DIP switches to match.",
                              file=sys.stderr)
                        handshake_ok = False
                        break
                    if free >= len(chunk) + 32:
                        break
                    time.sleep(0.05)
                    waited += 0.05
                    if waited > 120:
                        raise RuntimeError("plotter buffer never drained -- out of "
                                           "paper, pen jam, or paused?")
            self.ser.write(chunk)
            self.ser.flush()
            if not handshake_ok:
                # 9600 baud 8-N-1 => ~960 bytes/s; sleep a little longer than
                # the transmit time so the buffer keeps up.
                time.sleep(len(chunk) / 700.0)
            if progress:
                pct = 100 * i / total
                sys.stdout.write(f"\r    sending {pct:5.1f}%  ({i}/{total} chunks)")
                sys.stdout.flush()
        if progress:
            sys.stdout.write("\r    sending 100.0%  -- waiting for pen to finish\n")
            sys.stdout.flush()
        self.wait_idle()

    @staticmethod
    def _split(data: bytes, size: int) -> list[bytes]:
        """Split on ';' boundaries so a command is never cut in half."""
        chunks: list[bytes] = []
        buf = bytearray()
        for part in data.split(b";"):
            piece = part + b";"
            if len(buf) + len(piece) > size and buf:
                chunks.append(bytes(buf))
                buf = bytearray()
            buf += piece
        if buf:
            chunks.append(bytes(buf).rstrip(b";") + b";")
        return chunks

    def wait_idle(self, timeout: float = 600.0) -> None:
        """Poll until the buffer is empty and the pen has stopped."""
        deadline = time.time() + timeout
        stable = 0
        while time.time() < deadline:
            free = self.buffer_free()
            if free is None:
                time.sleep(2.0)
                return
            if free >= BUFFER_BYTES - 8:
                stable += 1
                if stable >= 3:
                    return
            else:
                stable = 0
            time.sleep(0.3)

    def close(self) -> None:
        try:
            self.ser.write(b"PU;SP0;")
            self.ser.flush()
            time.sleep(0.2)
        finally:
            self.ser.close()


# --------------------------------------------------------------------------
# Reporting
# --------------------------------------------------------------------------

def print_plan(bb: BBox, overlap: float, margin: float) -> None:
    print(f"\nDrawing extents : {bb.width:.1f} x {bb.height:.1f} mm")
    print(f"                  X {bb.minx:.1f} .. {bb.maxx:.1f}   "
          f"Y {bb.miny:.1f} .. {bb.maxy:.1f}")
    print(f"Overlap         : {overlap:.1f} mm    Margin: {margin:.1f} mm\n")
    print("  paper   usable area        grid      sheets")
    print("  " + "-" * 46)
    for paper in ("A3", "A4"):
        pw, ph = usable_page_mm(paper, margin)
        c = tile_count(bb.width, pw, overlap)
        r = tile_count(bb.height, ph, overlap)
        print(f"  {paper:<6}  {pw:6.1f} x {ph:5.1f} mm   {c} x {r}     {c * r}")
    print()


def print_grid(tiles: list[Tile], paper: str) -> None:
    ncols = max(t.col for t in tiles) + 1
    nrows = max(t.row for t in tiles) + 1
    counts = {(t.col, t.row): len(t.polylines) for t in tiles}
    print(f"Sheet layout on {paper} ({ncols} x {nrows}), as seen on the drawing:\n")
    for row in range(nrows - 1, -1, -1):     # top row printed first
        cells = []
        for col in range(ncols):
            n = counts.get((col, row), 0)
            label = f"r{row+1}c{col+1}"
            cells.append(f"[{label:>6} {n:5d} ]" if n else f"[{label:>6}  empty]")
        print("  " + " ".join(cells))
    print("\n  (numbers are polylines per sheet; empty sheets are skipped)\n")


def print_travel_report(tiles: list[Tile]) -> None:
    """Show what the ordering pass bought, per sheet and overall."""
    if not tiles:
        return
    print("Pen movement per sheet (metres):\n")
    print(f"  {'sheet':<8} {'strokes':>8} {'inked':>9} "
          f"{'up raw':>9} {'up opt':>9} {'saved':>7}")
    print("  " + "-" * 54)

    t_draw = t_raw = t_opt = 0.0
    t_lifts = 0
    for t in sorted(tiles, key=lambda t: (t.row, t.col)):
        saved = (1 - t.up_opt_mm / t.up_raw_mm) * 100 if t.up_raw_mm else 0.0
        lifts = len(t.polylines)
        print(f"  r{t.row+1}c{t.col+1:<5} {lifts:8d} "
              f"{t.draw_mm/1000:9.1f} {t.up_raw_mm/1000:9.1f} "
              f"{t.up_opt_mm/1000:9.1f} {saved:6.0f}%")
        t_draw += t.draw_mm
        t_raw += t.up_raw_mm
        t_opt += t.up_opt_mm
        t_lifts += lifts

    saved = (1 - t_opt / t_raw) * 100 if t_raw else 0.0
    print("  " + "-" * 54)
    print(f"  {'total':<8} {t_lifts:8d} {t_draw/1000:9.1f} "
          f"{t_raw/1000:9.1f} {t_opt/1000:9.1f} {saved:6.0f}%")

    # Rough wall-clock guess. Pen-up moves run at the carriage maximum on a
    # 7475A regardless of VS; pen-down uses the selected speed. Both numbers
    # ignore acceleration, so treat this as a lower bound.
    up_speed = 40.0          # cm/s, carriage maximum
    down_speed = 20.0        # cm/s, a reasonable default
    secs = (t_draw / 10 / down_speed) + (t_opt / 10 / up_speed)
    print(f"\n  Ballpark drawing time at {down_speed:.0f} cm/s pen-down: "
          f"{secs/60:.0f} min across {len(tiles)} sheet(s), excluding "
          f"paper changes.\n")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Tile a DXF across A3/A4 sheets and plot it 1:1 on an HP 7475A.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("dxf", nargs="?", help="input DXF file")
    ap.add_argument("--paper", choices=["A3", "A4"],
                    help="sheet size (prompted if omitted)")
    ap.add_argument("--port",
                    help="serial device: /dev/cu.usbserial-XXXX on macOS, "
                         "/dev/ttyUSB0 or /dev/serial/by-id/... on Linux, or "
                         "'auto' to use the only USB serial adapter attached")
    ap.add_argument("--list-ports", action="store_true",
                    help="list serial ports and exit")
    ap.add_argument("--baud", type=int, default=9600,
                    help="must match the plotter DIP switches (default 9600)")
    ap.add_argument("--pen", type=int, default=1, help="carousel pen 1-6 (default 1)")
    ap.add_argument("--speed", type=int, default=None,
                    help="pen speed cm/s, e.g. 20; slower is cleaner on film")
    ap.add_argument("--overlap", type=float, default=10.0,
                    help="overlap between sheets in mm (default 10)")
    ap.add_argument("--margin", type=float, default=2.0,
                    help="extra inset from the hard-clip limit in mm (default 2)")
    ap.add_argument("--sagitta", type=float, default=0.1,
                    help="max curve deviation in mm measured on the finished "
                         "sheet, applied after scaling (default 0.1)")
    ap.add_argument("--unit-scale", type=float, default=1.0,
                    help="multiply DXF units to get mm: 10 for cm, 25.4 for inch")
    ap.add_argument("--fit", action="store_true",
                    help="scale the drawing down to a single sheet of --paper "
                         "(breaks the 1:1 guarantee)")
    ap.add_argument("--scale", metavar="RATIO",
                    help="plot at an explicit scale, e.g. 1:50 or 0.02")
    ap.add_argument("--no-join", action="store_true",
                    help="do not chain polylines that share endpoints")
    ap.add_argument("--join-tol", type=float, default=0.01,
                    help="endpoint match tolerance in mm (default 0.01)")
    ap.add_argument("--no-text", action="store_true",
                    help="skip TEXT/MTEXT instead of stroking it")
    ap.add_argument("--no-registration", action="store_true",
                    help="omit the corner alignment ticks")
    ap.add_argument("--plan", action="store_true",
                    help="report sheet counts and exit")
    ap.add_argument("--dry-run", action="store_true",
                    help="write .hpgl files instead of plotting")
    ap.add_argument("-o", "--outdir", default=".", help="output dir for --dry-run")
    ap.add_argument("--only", help="plot a subset, e.g. r1c2,r2c1")
    ap.add_argument("--test-square", action="store_true",
                    help="plot a 100 mm calibration square and exit")
    ap.add_argument("--xonxoff", action="store_true",
                    help="also enable software flow control")
    ap.add_argument("--rtscts", action="store_true",
                    help="hardware flow control (needs a full handshake cable)")
    args = ap.parse_args(argv)

    if args.list_ports:
        list_ports_report()
        return 0
    if args.port and not args.dry_run:
        args.port = resolve_port(args.port)

    # --- calibration mode -------------------------------------------------
    if args.test_square:
        hpgl = test_square_hpgl(pen=args.pen)
        if args.dry_run or not args.port:
            path = os.path.join(args.outdir, "test_square.hpgl")
            with open(path, "w") as fh:
                fh.write(hpgl)
            print(f"wrote {path}")
            return 0
        p = Plotter(args.port, args.baud, args.xonxoff, args.rtscts)
        try:
            p.send(hpgl)
        finally:
            p.close()
        print("Measure the square with a steel rule. It must be 100.0 mm on both "
              "axes.\nIf it is not, the DXF units are wrong -- use --unit-scale.")
        return 0

    if not args.dxf:
        ap.error("a DXF file is required (or use --test-square)")

    # --- load -------------------------------------------------------------
    print(f"Reading {args.dxf} ...")
    paths, skipped = load_dxf(args.dxf, args.unit_scale,
                              include_text=not args.no_text)
    print(f"  {len(paths)} paths")
    if skipped:
        detail = ", ".join(f"{k} x{v}" for k, v in sorted(skipped.items()))
        print(f"  skipped (not strokeable): {detail}")
        if any(k in skipped for k in ("TEXT", "MTEXT", "ATTRIB")):
            print("  -> install matplotlib and fonttools to stroke text, or "
                  "EXPLODE it to geometry in AutoCAD first")
    if not paths:
        sys.exit("no geometry found in drawing")

    # Measure before flattening: the fit factor must be known before the
    # tolerance can be chosen, and this bbox is exact for curves.
    bb = paths_bbox(paths, args.unit_scale)

    # --- choose paper -----------------------------------------------------
    # Needed up front when fitting, since the fit factor depends on it.
    def choose_paper() -> str | None:
        if args.paper:
            return args.paper
        while True:
            choice = input("Plot on [A3/A4] (q to quit)? ").strip().upper()
            if choice in ("A3", "A4"):
                return choice
            if choice in ("Q", "QUIT"):
                return None

    paper = None
    factor = 1.0

    if args.fit and args.scale:
        ap.error("--fit and --scale are mutually exclusive")

    if args.fit:
        paper = choose_paper()
        if paper is None:
            return 0
        factor = fit_factor(bb, paper, args.margin)
    elif args.scale:
        try:
            factor = parse_scale(args.scale)
        except ValueError as exc:
            ap.error(str(exc))

    if factor != 1.0:
        print(f"\nScaling {scale_str(factor)}  (x{factor:.6g})")
        print(f"  {bb.width:.1f} x {bb.height:.1f} mm  ->  "
              f"{bb.width*factor:.1f} x {bb.height*factor:.1f} mm")
        print("  NOT 1:1 -- do not measure off this print.")

    # --- flatten at the final scale ---------------------------------------
    total_scale = args.unit_scale * factor
    polylines = flatten_paths(paths, args.sagitta, total_scale)
    if not polylines:
        sys.exit("no strokeable geometry after flattening")
    total_pts = sum(len(p) for p in polylines)
    print(f"\n  {len(polylines)} polylines, {total_pts} points "
          f"(curve tolerance {args.sagitta:g} mm on the sheet)")

    if not args.no_join:
        before = len(polylines)
        polylines = join_polylines(polylines, args.join_tol)
        saved = before - len(polylines)
        print(f"  joined into {len(polylines)} chains "
              f"({saved} pen lifts removed, {100*saved/before:.0f}%)")

    bb = bbox_of(polylines)

    print_plan(bb, args.overlap, args.margin)
    if args.plan:
        return 0

    if paper is None:
        paper = choose_paper()
        if paper is None:
            return 0

    # --- tile -------------------------------------------------------------
    pw, ph = usable_page_mm(paper, args.margin)
    place = bb
    if bb.width <= pw + 1e-9 and bb.height <= ph + 1e-9:
        # Single sheet: centre it rather than jamming it into the corner.
        place = centred_window(bb, paper, args.margin)
    tiles = build_tiles(polylines, place, paper, args.overlap, args.margin)
    tiles = [t for t in tiles if t.polylines]
    print_grid(tiles, paper)
    print_travel_report(tiles)

    if args.only:
        wanted = {s.strip().lower() for s in args.only.split(",")}
        tiles = [t for t in tiles if f"r{t.row+1}c{t.col+1}" in wanted]
        if not tiles:
            sys.exit("--only matched no sheets")
        print(f"Restricted to {len(tiles)} sheet(s).\n")

    def name(t: Tile) -> str:
        return f"r{t.row+1}c{t.col+1}"

    # --- dry run ----------------------------------------------------------
    if args.dry_run or not args.port:
        os.makedirs(args.outdir, exist_ok=True)
        for t in tiles:
            hpgl = to_hpgl(t, args.margin, args.pen, args.speed,
                           not args.no_registration, paper)
            path = os.path.join(args.outdir, f"tile_{name(t)}.hpgl")
            with open(path, "w") as fh:
                fh.write(hpgl)
            print(f"  wrote {path}  ({len(hpgl)} bytes)")
        if not args.port:
            print("\nNo --port given, so nothing was sent to the plotter.")
        return 0

    # --- plot -------------------------------------------------------------
    print(f"Opening {args.port} at {args.baud} baud ...")
    plotter = Plotter(args.port, args.baud, args.xonxoff, args.rtscts)
    free = plotter.buffer_free()
    print(f"  plotter buffer reports {free} bytes free"
          if free is not None else
          "  plotter did not answer ESC.B -- check cable, baud rate and DIP switches")

    try:
        for i, t in enumerate(tiles, 1):
            print(f"\nSheet {i}/{len(tiles)}  [{name(t)}]  "
                  f"{len(t.polylines)} polylines")
            input(f"  Load a {paper} sheet, then press Enter (Ctrl-C to stop) ")
            hpgl = to_hpgl(t, args.margin, args.pen, args.speed,
                           not args.no_registration, paper)
            plotter.send(hpgl)
            print(f"  sheet {name(t)} done")
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        plotter.close()

    if factor != 1.0:
        print(f"\nDone. Plotted at {scale_str(factor)} -- dimensions taken off "
              "this sheet with a rule will be wrong.")
    elif len(tiles) == 1:
        print("\nDone. Single sheet at 1:1.")
    else:
        print("\nAll sheets plotted. Trim to the corner ticks and align tiles "
              "on the drawing content within the overlap band, not on the "
              "sheet edges.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
