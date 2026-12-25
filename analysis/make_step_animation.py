"""
Animation of the measured 0 -> 25 deg step responses (P, PI, PID).

Every frame is drawn from the logged hardware data in data/closed_loop/.
The drums turn by the measured output angle; nothing is simulated.

Usage:
    python analysis/make_step_animation.py
Requires: numpy, cairocffi, ffmpeg on the PATH
Output: images/step_response_animation.gif (and .mp4)
"""

import math
import subprocess
from pathlib import Path

import cairocffi as cairo
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "closed_loop"
OUT_GIF = ROOT / "images" / "step_response_animation.gif"
OUT_MP4 = ROOT / "images" / "step_response_animation.mp4"

W, H, FPS = 960, 540, 30
T_END, T_HOLD = 6.0, 1.5
TARGET = 25.0
RUNS = [  # file, label, gains, colour
    ("P.txt", "P", "Kp = 12", (0x25, 0x7d, 0xe0)),
    ("PI.txt", "PI", "Kp = 12, Ki = 4", (0xf4, 0x72, 0x30)),
    ("PID.txt", "PID", "Kp = 16, Ki = 4, Kd = 0.8", (0x00, 0xb8, 0x94)),
]
INK, INK2, GRID = (0x19, 0x19, 0x19), (0x66, 0x66, 0x66), (0xe6, 0xe6, 0xe6)


def rgb(c):
    return tuple(v / 255 for v in c)


def load(name):
    t, y = [], []
    reading = False
    for line in open(DATA / name):
        line = line.strip()
        if line.startswith("time_ms,"):
            reading = True
            continue
        if reading:
            if not line or line.startswith("STOP"):
                break
            v = line.split(",")
            t.append(float(v[0]) / 1000)
            y.append(float(v[3]))
    return np.array(t), np.array(y)


def text(cr, x, y, s, size, colour=INK, bold=False, align="left"):
    cr.select_font_face("DejaVu Sans", cairo.FONT_SLANT_NORMAL,
                        cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
    cr.set_font_size(size)
    w = cr.text_extents(s)[4]
    dx = {"left": 0, "center": -w / 2, "right": -w}[align]
    cr.set_source_rgb(*rgb(colour))
    cr.move_to(x + dx, y)
    cr.show_text(s)


def polar(cx, cy, r, deg):
    """deg = 0 points straight up, positive turns clockwise."""
    a = math.radians(deg - 90)
    return cx + r * math.cos(a), cy + r * math.sin(a)


def drum(cr, cx, cy, angle, colour, label, gains):
    r = 82
    # fixed scale: 0 and target marks
    cr.set_line_width(1.5)
    for deg in range(0, 40, 5):
        x1, y1 = polar(cx, cy, r + 6, deg)
        x2, y2 = polar(cx, cy, r + (14 if deg % 25 == 0 else 10), deg)
        cr.set_source_rgb(*rgb(INK2))
        cr.move_to(x1, y1); cr.line_to(x2, y2); cr.stroke()
    cr.set_dash([5, 4])
    cr.set_source_rgb(*rgb(INK2))
    x1, y1 = polar(cx, cy, 20, TARGET)
    x2, y2 = polar(cx, cy, r + 22, TARGET)
    cr.move_to(x1, y1); cr.line_to(x2, y2); cr.stroke()
    cr.set_dash([])
    tx, ty = polar(cx, cy, r + 30, TARGET)
    text(cr, tx - 4, ty, "25°", 11, INK2)
    # rotating drum sector
    a0, a1 = math.radians(angle - 90 - 75), math.radians(angle - 90 + 75)
    cr.move_to(cx, cy)
    cr.arc(cx, cy, r, a0, a1)
    cr.close_path()
    cr.set_source_rgb(0.95, 0.95, 0.95); cr.fill_preserve()
    cr.set_source_rgb(0.72, 0.72, 0.72); cr.set_line_width(1.5); cr.stroke()
    # pointer
    x2, y2 = polar(cx, cy, r + 2, angle)
    cr.set_source_rgb(*rgb(colour)); cr.set_line_width(4)
    cr.set_line_cap(cairo.LINE_CAP_ROUND)
    cr.move_to(cx, cy); cr.line_to(x2, y2); cr.stroke()
    cr.arc(cx, cy, 7, 0, 2 * math.pi); cr.fill()
    # labels
    text(cr, cx, cy + 40, label, 18, INK, True, "center")
    text(cr, cx, cy + 60, gains, 12, INK2, False, "center")
    text(cr, cx, cy + 86, f"{angle:5.1f}°", 20, INK, True, "center")


def frame(t, runs):
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    cr = cairo.Context(surf)
    cr.set_source_rgb(1, 1, 1); cr.paint()
    text(cr, 40, 44, "Measured step response, 0° → 25°", 22, INK, True)
    text(cr, 40, 68, "Drawn from the hardware logs in data/closed_loop (50 ms samples)", 13, INK2)
    text(cr, W - 40, 44, f"t = {t:4.2f} s", 20, INK, True, "right")

    for k, (tt, yy, label, gains, colour) in enumerate(runs):
        ang = float(np.interp(t, tt, yy))
        drum(cr, 170 + k * 310, 200, ang, colour, label, gains)

    # plot
    x0, x1, y0, y1 = 90, W - 40, 505, 385
    sx = lambda v: x0 + (x1 - x0) * v / T_END
    sy = lambda v: y0 - (y0 - y1) * v / 30.0
    cr.set_line_width(1)
    for v in (0, 10, 20, 30):
        cr.set_source_rgb(*rgb(GRID)); cr.move_to(x0, sy(v)); cr.line_to(x1, sy(v)); cr.stroke()
        text(cr, x0 - 10, sy(v) + 4, str(v), 11, INK2, align="right")
    for v in range(0, 7):
        text(cr, sx(v), y0 + 18, str(v), 11, INK2, align="center")
    text(cr, (x0 + x1) / 2, y0 + 34, "Time (s)", 11, INK2, align="center")
    cr.save(); cr.translate(48, (y0 + y1) / 2); cr.rotate(-math.pi / 2)
    text(cr, 0, 0, "Angle (°)", 11, INK2, align="center"); cr.restore()
    cr.set_dash([5, 4]); cr.set_source_rgb(*rgb(INK2))
    cr.move_to(x0, sy(TARGET)); cr.line_to(x1, sy(TARGET)); cr.stroke(); cr.set_dash([])
    text(cr, x1, sy(TARGET) - 6, "Target 25°", 11, INK2, align="right")
    for tt, yy, label, gains, colour in runs:
        m = tt <= t
        if m.sum() < 1:
            continue
        ts = np.append(tt[m], t)
        ys = np.append(yy[m], np.interp(t, tt, yy))
        cr.set_source_rgb(*rgb(colour)); cr.set_line_width(2.5)
        cr.set_line_join(cairo.LINE_JOIN_ROUND)
        cr.move_to(sx(ts[0]), sy(ys[0]))
        for a, b in zip(ts[1:], ys[1:]):
            cr.line_to(sx(a), sy(b))
        cr.stroke()
        cr.arc(sx(ts[-1]), sy(ys[-1]), 4, 0, 2 * math.pi); cr.fill()
    surf.flush()
    buf = np.frombuffer(surf.get_data(), np.uint8).reshape(H, surf.get_stride() // 4, 4)[:, :W]
    return buf[:, :, [2, 1, 0]].copy()  # BGRx -> RGB


def main():
    runs = []
    for name, label, gains, colour in RUNS:
        t, y = load(name)
        runs.append((t, y, label, gains, colour))
    n = int((T_END + T_HOLD) * FPS)
    times = [min(i / FPS, T_END) for i in range(n)]

    tmp = OUT_MP4.with_name("_tmp_animation.mp4")
    enc = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset",
         "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(tmp)],
        stdin=subprocess.PIPE)
    for t in times:
        enc.stdin.write(frame(t, runs).tobytes())
    enc.stdin.close()
    if enc.wait() != 0:
        raise SystemExit("ffmpeg failed")
    tmp.replace(OUT_MP4)

    # GIF for the README (GitHub plays GIFs inline)
    subprocess.run(
        ["ffmpeg", "-y", "-loglevel", "error", "-i", str(OUT_MP4), "-vf",
         "fps=15,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64[p];"
         "[b][p]paletteuse=dither=none", str(OUT_GIF)], check=True)
    print(f"Saved {OUT_MP4.relative_to(ROOT)} and {OUT_GIF.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
