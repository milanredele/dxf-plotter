# dxf-plotter

`dxfplot7475.py` takes an AutoCAD DXF drawing, splits it across A3 or A4 sheets, and plots it on an **HP 7475A** pen plotter over a USB-to-serial adapter. By default the output is **exactly 1:1**: 1 mm in the drawing is 1 mm of ink.

macOS can't drive the 7475A straight from AutoCAD. This script covers both steps, generating HP-GL and sending it over serial with proper buffer handshaking. It runs on **macOS and Linux**.

```
DXF -> paths -> bounding box -> pick scale -> flatten at that scale
    -> join chains -> tile grid -> clip per tile
    -> HP-GL (plotter units, no SC scaling, so 1:1 is exact)
    -> serial send with ESC.B buffer-space handshaking
```

## Setup

Requires Python 3.10+ (developed on Homebrew Python 3.14 on macOS).

```sh
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

On Linux, you need two things first:

```sh
sudo apt install python3-venv          # Debian/Ubuntu; other distros ship venv with python3
sudo usermod -aG dialout $USER         # serial port access (group is "uucp" on Arch); log out and in
```

Then plug in the adapter and check that it shows up:

```sh
python3 dxfplot7475.py --list-ports
```

To plot TEXT/MTEXT as strokes, also install `matplotlib` and `fonttools`. Without them, text entities are skipped and counted in the load report. You can also EXPLODE text to geometry in AutoCAD before exporting.

## Usage

```sh
# Inspect only: drawing extents and sheet counts on A3 vs A4
python3 dxfplot7475.py drawing.dxf --plan

# Write one .hpgl file per sheet without touching the plotter
python3 dxfplot7475.py drawing.dxf --paper A3 --dry-run -o tiles/

# Check the scale with a 100 mm calibration square before using paper
python3 dxfplot7475.py --test-square --port /dev/cu.usbserial-XXXX

# Plot for real (prompts you to load each sheet)
python3 dxfplot7475.py drawing.dxf --paper A3 --port /dev/cu.usbserial-XXXX   # macOS
python3 dxfplot7475.py drawing.dxf --paper A3 --port /dev/ttyUSB0             # Linux
python3 dxfplot7475.py drawing.dxf --paper A3 --port auto                     # the only USB adapter attached

# Re-plot only some sheets
python3 dxfplot7475.py drawing.dxf --paper A3 --port /dev/cu.usbserial-XXXX --only r1c2,r2c1

# Not 1:1: shrink onto a single sheet, or use a fixed architectural ratio
python3 dxfplot7475.py drawing.dxf --paper A3 --fit --dry-run -o tiles/
python3 dxfplot7475.py drawing.dxf --paper A3 --scale 1:50 --dry-run -o tiles/
```

If you run without `--port`, the script writes `.hpgl` files and sends nothing. If you leave out `--paper`, it asks you to choose after showing the plan.

Sheets are named `rRcC` (row, column), and row 1 is the bottom of the drawing. Before plotting, the script prints the sheet grid with a polyline count for each sheet and a pen-travel report showing pen-up versus pen-down distance. Empty sheets are skipped.

### Options

| Option | Default | Meaning |
|---|---|---|
| `--paper A3\|A4` | prompt | Sheet size |
| `--port DEV` | none | Serial device: `/dev/cu.*` on macOS, `/dev/ttyUSB0` or `/dev/serial/by-id/...` on Linux, or `auto` |
| `--list-ports` | | List serial ports, USB adapters first, and exit |
| `--baud N` | 9600 | Must match the plotter's DIP switches |
| `--pen N` | 1 | Carousel pen, 1–6 |
| `--speed N` | plotter default | Pen speed in cm/s; slower gives cleaner lines on film |
| `--overlap MM` | 10 | Overlap between neighbouring sheets |
| `--margin MM` | 2 | Extra inset inside the hard-clip limit |
| `--sagitta MM` | 0.1 | Maximum curve deviation, measured on the finished sheet |
| `--unit-scale F` | 1 | Multiplier from DXF units to mm (10 = cm, 25.4 = inch) |
| `--fit` | off | Scale down to a single sheet (no longer 1:1) |
| `--scale RATIO` | 1:1 | Explicit scale, e.g. `1:50` or `0.02` |
| `--no-join` | off | Don't chain polylines that share endpoints |
| `--join-tol MM` | 0.01 | Distance within which endpoints count as matching |
| `--no-text` | off | Skip TEXT/MTEXT |
| `--no-registration` | off | Leave out the corner alignment ticks |
| `--plan` | | Print sheet counts and exit |
| `--dry-run`, `-o DIR` | `.` | Write `.hpgl` files to DIR instead of plotting |
| `--only LIST` | all | Plot only these sheets, e.g. `r1c2,r2c1` |
| `--test-square` | | Plot a 100 mm calibration square and exit |
| `--xonxoff` / `--rtscts` | off | Software / hardware flow control |

## How it stays 1:1

- The 7475A works in plotter units of 0.025 mm, so 40 units equal 1 mm. The script never sends an `SC` (scale) command, which means user units are plotter units and the scale is fixed by construction.
- Curves are flattened **after** scaling. That way `--sagitta` is a real tolerance in mm on paper, and point counts stay low at small scales.
- Tiles are sized against the 7475A's **hard-clip limits**, not the nominal sheet size. On A3 the usable area is about 404 × 276 mm, not 420 × 297 mm, and the plotter silently drops anything beyond it.

## Plotter and serial notes

- **macOS:** use `/dev/cu.usbserial-*`, not `/dev/tty.*`. The tty device blocks while it waits for carrier detect.
- **Linux:** the adapter shows up as `/dev/ttyUSB0` (FTDI, Prolific, CH340) or `/dev/ttyACM0`. The number can change when you replug, so the `/dev/serial/by-id/...` name that `--list-ports` shows is the stable one to use in scripts.
  - *Permission denied:* add yourself to the group that owns the device (`dialout` on Debian/Ubuntu/Fedora, `uucp` on Arch), then log out and back in.
  - *Adapter appears and disappears straight away:* brltty, a braille display daemon, has claimed it. This is common with CH340 adapters on Ubuntu. Run `sudo apt remove brltty` and replug.
  - *Port busy right after plugging in:* ModemManager probes new serial devices for a few seconds. Wait and retry, or run `sudo systemctl stop ModemManager`.
- **One program at a time:** the port is opened exclusively, so a second run or an open `screen`/`minicom` session fails cleanly instead of mixing bytes into the plot.
- **Buffer:** the 7475A has a 1 KB buffer. Before each chunk the script asks how much space is free (`ESC.B`) and waits if there isn't enough. If the plotter doesn't answer, the script falls back to timed pacing. If output is then garbled, enable `--xonxoff` and set the DIP switches to match.
- **Long polylines:** they're split into `PD` commands of at most 12 points each. A single command larger than the buffer could never be accepted, and the send would hang.
- **Paper-size DIP switch:** if it's set wrong, the plotter can silently clip output. Run `--test-square` and measure the result.

## Assembling the sheets

Each sheet has 10 mm corner ticks just inside the usable area. Trim to the ticks, then line sheets up on the **drawing content inside the overlap band**, not on the sheet edges. The roller grip moves the paper by about 1 mm from sheet to sheet, so trimmed edges aren't a reliable reference.

## Troubleshooting

- **Odd scale:** plot `--test-square` and measure it with a steel rule. If the square is right but the drawing isn't, the DXF units are wrong; use `--unit-scale`.
- **Extents are huge, or there are far too many sheets:** usually a few stray entities far from the real drawing, not a units problem. Find them in AutoCAD (QSELECT, or WBLOCK only what you need) and remove them.
- **Pen moves but no ink, or the plotter ends up in the carousel holding a pen:** this is a mechanical pen-grab problem, not a serial one. Check the HP-GL for stray `SP` commands and test pen pickup from the front panel. Also check pen body compatibility, carousel seating, dried ink, and the claw spring.

## Testing

```sh
python3 -m unittest discover -s tests -v
```

The tests use only the standard library on top of `requirements.txt`, and take about 20 seconds. They cover:

- **Geometry and HP-GL:** clipping, tiling, scale parsing, `PD` commands of at most 12 points, no `SC`, everything inside the hard-clip area, and true 1:1. A 100 mm line in the DXF must come out as exactly 4000 plotter units.
- **The whole script in dry-run mode** on a generated 2 × 2-sheet drawing.
- **Port handling:** `--port auto`, `--list-ports`, and the open-error messages.
- **Serial sending** to `tests/fakeplotter.py`, a simulated 7475A on a pseudo-terminal. It answers `ESC.B` from a 1 KB buffer that drains like a drawing pen and flags any overrun. The tests check that a full multi-sheet plot arrives byte-for-byte identical to the dry-run output without overflowing the buffer. They also check the timed-pacing fallback when `ESC.B` gets no answer, and that a busy port fails cleanly.

The serial tests need a POSIX system (macOS or Linux) and are skipped elsewhere. No plotter is needed.

## Known issues

- The `HARD_CLIP` values are slightly larger than the limits given in the service manual. With very small `--margin` values, this can cause silent clipping at the sheet edges.
