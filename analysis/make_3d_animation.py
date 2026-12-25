"""
3D animation of the capstan drive, driven by a measured PID step response.

The geometry is the CAD assembly (cad/stl/capstan_assembly.stl). The drum
turns by the measured output angle from data/closed_loop/PID.txt, and the
drive shaft turns the opposite way, about 6 times faster (drum rim radius
120 mm / shaft radius 20 mm). The cable is not in the CAD model.

Usage:
    gcc -O3 -march=native -ffast-math -o analysis/render_capstan analysis/render_capstan.c -lm
    python analysis/make_3d_animation.py
Requires: numpy, trimesh, cairocffi, ffmpeg on the PATH
Output: images/capstan_3d_animation.gif (and .mp4)
"""

import math
import struct
import subprocess
import tempfile
from pathlib import Path

import cairocffi as cairo
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent.parent
STL = ROOT / "cad" / "stl" / "capstan_assembly.stl"
LOG = ROOT / "data" / "closed_loop" / "PID.txt"
RENDER = ROOT / "analysis" / "render_capstan"
OUT_MP4 = ROOT / "images" / "capstan_3d_animation.mp4"
OUT_GIF = ROOT / "images" / "capstan_3d_animation.gif"

W, H, FPS = 960, 540, 30
VW = 600                      # width of the 3D view
T_PRE, T_LOG, T_POST = 0.6, 6.0, 1.4
RATIO = 120.0 / 20.0          # drum rim radius / drive shaft radius
DRUM_AXIS = np.array([-141.2, 68.0])
TARGET = 25.0
INK, INK2, GRID = (0.10, 0.10, 0.10), (0.40, 0.40, 0.40), (0.88, 0.88, 0.88)
PID_COL = (0x00 / 255, 0xb8 / 255, 0x94 / 255)

# component index -> colour / motion group (found by splitting the assembly)
COLOURS = {0: "#ececec", 3: "#f0f0f0", 4: "#f0f0f0", 5: "#f0f0f0", 1: "#2a2a2a",
           2: "#2a2a2a", 7: "#2a2a2a", 17: "#2a2a2a", 26: "#b4b9be", 6: "#dedede",
           25: "#2e2e2e"}
GROUPS = {3: 1, 4: 1, 5: 1, 6: 2}   # 1 = drum, 2 = drive shaft


def export_mesh(path):
    comps = trimesh.load(STL, process=True).split(only_watertight=False)
    with open(path, "wb") as f:
        tris, meta = [], []
        for i, c in enumerate(comps):
            cen = c.bounds.mean(0)
            if i in COLOURS:
                col = COLOURS[i]
            elif (c.extents.max() <= 25 and cen[0] < -45
                  and np.hypot(*(cen[1:] - DRUM_AXIS)) < 10):
                col = "#b39448"  # potentiometer
            else:
                col = "#70757a"  # screws and small parts
            rgb = [int(col[k:k + 2], 16) for k in (1, 3, 5)]
            t = c.triangles.astype(np.float32).reshape(-1, 9)
            tris.append(t)
            meta.append(np.tile(np.array([GROUPS.get(i, 0), *rgb], np.uint8), (len(t), 1)))
        tris, meta = np.vstack(tris), np.vstack(meta)
        f.write(struct.pack("i", len(tris)))
        rec = np.zeros(len(tris), dtype=[("v", "<f4", 9), ("m", "u1", 4)])
        rec["v"], rec["m"] = tris, meta
        f.write(rec.tobytes())


def load_log():
    t, y = [], []
    reading = False
    for line in open(LOG):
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
    cr.set_source_rgb(*colour)
    cr.move_to(x - {"left": 0, "center": w / 2, "right": w}[align], y)
    cr.show_text(s)


def compose(view, t_log, ang, tt, yy):
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    data = np.ndarray((H, surf.get_stride() // 4, 4), np.uint8, surf.get_data())
    data[:, :, 0], data[:, :, 1], data[:, :, 2] = 249, 247, 246  # #f6f7f9 (BGRx)
    data[:, :VW, 0], data[:, :VW, 1], data[:, :VW, 2] = view[:, :, 2], view[:, :, 1], view[:, :, 0]
    surf.mark_dirty()
    cr = cairo.Context(surf)
    text(cr, 28, 40, "Capstan drive · PID step 0° → 25°", 20, INK, True)
    text(cr, 28, 62, "3D model from the CAD files, motion from the hardware log", 12, INK2)

    px = VW + 20
    text(cr, px, 130, "Output angle", 13, INK2)
    text(cr, px, 178, f"{ang:5.1f}°", 44, INK, True)
    text(cr, px, 206, f"Target {TARGET:.0f}°   ·   t = {t_log:4.2f} s", 13, INK2)
    text(cr, px, 232, "Kp = 16, Ki = 4, Kd = 0.8", 13, INK2)

    x0, x1, y0, y1 = px + 28, W - 24, 470, 300
    sx = lambda v: x0 + (x1 - x0) * v / T_LOG
    sy = lambda v: y0 - (y0 - y1) * v / 30.0
    cr.set_line_width(1)
    for v in (0, 10, 20, 30):
        cr.set_source_rgb(*GRID); cr.move_to(x0, sy(v)); cr.line_to(x1, sy(v)); cr.stroke()
        text(cr, x0 - 8, sy(v) + 4, str(v), 10, INK2, align="right")
    for v in range(0, 7, 2):
        text(cr, sx(v), y0 + 16, str(v), 10, INK2, align="center")
    text(cr, (x0 + x1) / 2, y0 + 32, "Time (s)", 10, INK2, align="center")
    cr.set_dash([5, 4]); cr.set_source_rgb(*INK2)
    cr.move_to(x0, sy(TARGET)); cr.line_to(x1, sy(TARGET)); cr.stroke(); cr.set_dash([])
    text(cr, x1, sy(TARGET) - 6, "Target", 10, INK2, align="right")
    m = tt <= t_log
    if m.any():
        ts, ys = np.append(tt[m], t_log), np.append(yy[m], ang)
        cr.set_source_rgb(*PID_COL); cr.set_line_width(2.5)
        cr.move_to(sx(ts[0]), sy(ys[0]))
        for a, b in zip(ts[1:], ys[1:]):
            cr.line_to(sx(a), sy(b))
        cr.stroke()
        cr.arc(sx(ts[-1]), sy(ys[-1]), 4, 0, 2 * math.pi); cr.fill()
    surf.flush()
    return data[:, :W, [2, 1, 0]].copy()


def main():
    tt, yy = load_log()
    n = int((T_PRE + T_LOG + T_POST) * FPS)
    tmp = Path(tempfile.mkdtemp())
    export_mesh(tmp / "mesh.bin")

    rows, logs = [], []
    target = np.array([-40.0, -122.0, 40.0])
    base = np.array([-400.0, -260.0, 260.0]) - target
    for i in range(n):
        t = i / FPS
        t_log = min(max(t - T_PRE, 0.0), T_LOG)
        ang = float(np.interp(t_log, tt, yy))
        yaw = math.radians(-14 + 28 * t / (n / FPS))  # slow orbit about the vertical axis
        c, s = math.cos(yaw), math.sin(yaw)
        off = np.array([c * base[0] + s * base[2], base[1], -s * base[0] + c * base[2]]) * 1.08
        eye = target + off
        rows.append(f"{ang:.4f} {-RATIO * ang:.4f} {eye[0]:.3f} {eye[1]:.3f} {eye[2]:.3f}")
        logs.append((t_log, ang))
    (tmp / "frames.txt").write_text("\n".join(rows) + "\n")

    ren = subprocess.Popen([str(RENDER), str(tmp / "mesh.bin"), str(VW), str(H),
                            str(tmp / "frames.txt")], stdout=subprocess.PIPE)
    out_tmp = OUT_MP4.with_name("_tmp_3d.mp4")
    enc = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset",
         "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
         str(out_tmp)], stdin=subprocess.PIPE)
    for t_log, ang in logs:
        raw = ren.stdout.read(VW * H * 3)
        view = np.frombuffer(raw, np.uint8).reshape(H, VW, 3)
        enc.stdin.write(compose(view, t_log, ang, tt, yy).tobytes())
    enc.stdin.close()
    if enc.wait() != 0 or ren.wait() != 0:
        raise SystemExit("rendering failed")
    out_tmp.replace(OUT_MP4)
    subprocess.run(
        ["ffmpeg", "-y", "-loglevel", "error", "-i", str(OUT_MP4), "-vf",
         "fps=15,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];"
         "[b][p]paletteuse=dither=bayer:bayer_scale=4", str(OUT_GIF)], check=True)
    print(f"Saved {OUT_MP4.relative_to(ROOT)} and {OUT_GIF.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
