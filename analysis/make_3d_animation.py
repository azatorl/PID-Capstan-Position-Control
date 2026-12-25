"""
3D animation of the capstan drive, driven by a measured PID step response.

The geometry is the CAD assembly (cad/stl/capstan_assembly.stl). The drum
turns by the measured output angle from data/closed_loop/PID.txt, and the
drive shaft turns the opposite way, about 10 times faster (rope radius on
the drum / rope radius in the shaft grooves). The cable is not in the CAD
model, so it is added here from the measured groove and rim geometry.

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
RATIO = (120.0 + 2.4) / (10.0 + 2.4)  # rope radius on drum / in shaft grooves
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


# --- cable -----------------------------------------------------------------
# Measured from the CAD model: drum rim radius 120 mm over x = -40..20 and
# angles -139.5..-20 deg (0 deg = +y, -90 deg points at the shaft); drive shaft
# grooves with 10 mm root radius, 15 mm outer radius and a 5.63 mm pitch.
DRUM_YZ = np.array([-141.2, 68.0])
SHAFT_YZ = np.array([-141.2, -67.9])
ROPE_R = 2.4
R_DRUM = 120.0 + ROPE_R            # rope centre on the drum rim
R_SHAFT = 10.0 + ROPE_R            # rope centre in the shaft grooves
PITCH, TURNS = 5.63, 4
GROOVE_X0 = -12.52                  # groove root: x + PITCH*phi/2pi = GROOVE_X0 (shaft at rest)
END_A, END_B = -132.0, -27.0        # rope ends fixed on the drum (deg, at rest)
WHITE, RED = (242, 242, 240), (200, 50, 45)


def cable_path(theta, rho):
    """Cable centre line for drum rotation theta and shaft rotation rho (deg).

    The wraps stay in the shaft grooves, so they shift along the shaft as it
    turns; the rope ends stay where they are fixed on the drum.
    """
    def helix_x(phi_deg):
        return GROOVE_X0 - PITCH * np.radians(phi_deg - rho) / (2 * np.pi)

    x1, x1_rest = helix_x(90.0), GROOVE_X0 - PITCH * 0.25
    x2, x2_rest = x1 + TURNS * PITCH, x1_rest + TURNS * PITCH
    pts = []
    a = np.linspace(END_A + theta, -90.0, 60)
    xs = np.linspace(x1_rest, x1, len(a))
    pts += [(x, DRUM_YZ[0] + R_DRUM * np.cos(np.radians(t)), DRUM_YZ[1] + R_DRUM * np.sin(np.radians(t)))
            for x, t in zip(xs, a)]
    phi = np.linspace(90.0, 90.0 - 360.0 * TURNS, 48 * TURNS + 1)
    pts += [(helix_x(t), SHAFT_YZ[0] + R_SHAFT * np.cos(np.radians(t)),
             SHAFT_YZ[1] + R_SHAFT * np.sin(np.radians(t))) for t in phi]
    a = np.linspace(-90.0, END_B + theta, 60)
    xs = np.linspace(x2, x2_rest, len(a))
    pts += [(x, DRUM_YZ[0] + R_DRUM * np.cos(np.radians(t)), DRUM_YZ[1] + R_DRUM * np.sin(np.radians(t)))
            for x, t in zip(xs, a)]
    return np.array(pts, dtype=np.float64)


def cable_triangles(theta, sides=10):
    """Tube around the cable path; the red flecks move with the cable feed."""
    p = cable_path(theta, -RATIO * theta)
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    keep = np.r_[True, seg > 1e-6]
    p = p[keep]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = s - R_DRUM * np.radians(theta)     # rope moves as the drum turns
    tan = np.gradient(p, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    nrm = np.cross(tan[0], [1.0, 0, 0])
    if np.linalg.norm(nrm) < 1e-3:
        nrm = np.cross(tan[0], [0, 1.0, 0])
    nrm /= np.linalg.norm(nrm)
    rings = []
    for k in range(len(p)):                # parallel transport frame
        nrm = nrm - tan[k] * np.dot(nrm, tan[k])
        nrm /= np.linalg.norm(nrm)
        b = np.cross(tan[k], nrm)
        ang = np.linspace(0, 2 * np.pi, sides, endpoint=False)
        rings.append(p[k] + ROPE_R * (np.outer(np.cos(ang), nrm) + np.outer(np.sin(ang), b)))
    rings = np.array(rings)
    tris, cols = [], []
    for k in range(len(p) - 1):
        for j in range(sides):
            j2 = (j + 1) % sides
            a, b_, c, d = rings[k, j], rings[k, j2], rings[k + 1, j2], rings[k + 1, j]
            # braided look: diagonal red flecks that travel along the rope
            u = (s[k] + 1.2 * j) % 7.0
            col = RED if u < 1.4 else WHITE
            tris += [np.r_[a, b_, c], np.r_[a, c, d]]
            cols += [col, col]
    rec = np.zeros(len(tris), dtype=[("v", "<f4", 9), ("m", "u1", 4)])
    rec["v"] = np.array(tris)
    rec["m"] = np.array([(0, *c) for c in cols], np.uint8)
    return rec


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
    target = np.array([-38.0, -85.0, 10.0])
    dist, elev = 505.0, math.radians(28)
    for i in range(n):
        t = i / FPS
        t_log = min(max(t - T_PRE, 0.0), T_LOG)
        ang = float(np.interp(t_log, tt, yy))
        yaw = math.radians(205 + 40 * t / (n / FPS))  # slow orbit; keeps the cable in view
        eye = target + dist * np.array([-math.cos(elev) * math.cos(yaw), -math.sin(elev),
                                        math.cos(elev) * math.sin(yaw)])
        rows.append(f"{ang:.4f} {-RATIO * ang:.4f} {eye[0]:.3f} {eye[1]:.3f} {eye[2]:.3f} "
                    f"{target[0]:.3f} {target[1]:.3f} {target[2]:.3f}")
        logs.append((t_log, ang))
    (tmp / "frames.txt").write_text("\n".join(rows) + "\n")
    with open(tmp / "cable.bin", "wb") as f:
        for t_log, ang in logs:
            rec = cable_triangles(ang)
            f.write(struct.pack("i", len(rec)))
            f.write(rec.tobytes())

    ren = subprocess.Popen([str(RENDER), str(tmp / "mesh.bin"), str(VW), str(H),
                            str(tmp / "frames.txt"), str(tmp / "cable.bin")],
                           stdout=subprocess.PIPE)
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
         "fps=12,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];"
         "[b][p]paletteuse=dither=bayer:bayer_scale=4", str(OUT_GIF)], check=True)
    print(f"Saved {OUT_MP4.relative_to(ROOT)} and {OUT_GIF.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
