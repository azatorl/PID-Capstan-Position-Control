"""
Motor system identification from the open-loop test logs.

The open-loop tests drive the motor with alternating +/- PWM steps
(ILERI = forward, GERI = reverse, BEKLE = wait) and log the encoder count
every 10 ms. For each step the motor speed is computed from the encoder,
then a first-order model is identified:

    w(s) / V(s) = K / (tau*s + 1)

Two methods are used:
  1. 63.2 % method: tau is the time at which the speed reaches 63.2 % of
     its steady-state value (the manual method used in the course).
  2. Least-squares fit of w(t) = K*V*(1 - exp(-t/tau)) to the average step.

Usage:
    python analysis/identify_motor.py
Requires: numpy, matplotlib
"""

import csv
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
LOG = ROOT / "data" / "open_loop" / "open_loop_test_1.csv"
FIG = ROOT / "images" / "motor_identification.png"
STEP_LEN = 88  # samples per step used for averaging (0.88 s at 10 ms)


def load(path):
    rows = [r for r in csv.reader(open(path)) if r and r[0][:1].isdigit()]
    t = np.array([float(r[0]) for r in rows]) / 1000.0
    state = [r[1] for r in rows]
    volt = np.array([float(r[3]) for r in rows])
    enc = np.array([float(r[4]) for r in rows])
    return t, state, volt, enc


def drive_steps(state):
    """Return (start, end) index pairs of every forward/reverse step."""
    steps, i, n = [], 0, len(state)
    while i < n:
        j = i
        while j < n and state[j] == state[i]:
            j += 1
        if state[i] in ("ILERI", "GERI"):
            steps.append((max(i - 1, 0), j))  # include the last rest sample
        i = j
    return steps


def main():
    t, state, volt, enc = load(LOG)
    taus, speeds, volts = [], [], []
    for a, b in drive_steps(state):
        tt = t[a:b] - t[a]
        w = np.diff(enc[a:b]) / np.diff(tt)  # counts/s
        ts = tt[1:]
        sign = np.sign(np.mean(w[len(w) // 2:]))
        w = sign * w
        w_ss = np.mean(w[len(w) // 2:])
        taus.append(ts[np.argmax(w >= 0.632 * w_ss)])
        if len(w) >= STEP_LEN:
            speeds.append(w[:STEP_LEN])
            volts.append(abs(volt[a + 1]))

    taus = np.array(taus)
    v = float(np.mean(volts))
    w_avg = np.mean(speeds, axis=0)
    t_avg = np.arange(1, STEP_LEN + 1) * 0.01

    # Least-squares fit over a tau grid; for a given tau the gain is linear.
    best = None
    for tau in np.linspace(0.02, 0.2, 1801):
        basis = v * (1 - np.exp(-t_avg / tau))
        k = float(basis @ w_avg / (basis @ basis))
        err = float(np.sum((w_avg - k * basis) ** 2))
        if best is None or err < best[0]:
            best = (err, tau, k)
    _, tau_fit, k_fit = best

    print(f"Steps analysed           : {len(taus)}")
    print(f"Step voltage             : {v:.2f} V")
    print(f"tau, 63.2 % method       : {np.median(taus):.3f} s (median), "
          f"{taus.mean():.3f} +/- {taus.std():.3f} s")
    print(f"tau, least-squares fit   : {tau_fit:.3f} s")
    print(f"K (encoder), fit         : {k_fit:.1f} counts/(s*V)")

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11,
                         "axes.edgecolor": "#cccccc", "axes.labelcolor": "#666666",
                         "xtick.color": "#666666", "ytick.color": "#666666"})
    fig, ax = plt.subplots(figsize=(9, 4.6))
    ax.plot(t_avg, w_avg, color="#257de0", lw=2, label=f"Measured (average of {len(speeds)} steps)")
    ax.plot(t_avg, k_fit * v * (1 - np.exp(-t_avg / tau_fit)), color="#f47230", lw=2,
            ls=(0, (5, 3)), label=f"First-order fit, \u03c4 = {tau_fit:.3f} s")
    w63 = 0.632 * k_fit * v
    ax.axhline(w63, color="#999999", lw=1, ls=":")
    ax.axvline(tau_fit, color="#999999", lw=1, ls=":")
    ax.annotate("63.2 %", (tau_fit, w63), xytext=(8, -16), textcoords="offset points",
                color="#191919", fontsize=10)
    ax.set_xlabel("Time from step (s)")
    ax.set_ylabel("Motor speed (encoder counts/s)")
    ax.set_xlim(0, t_avg[-1])
    ax.set_ylim(0, None)
    ax.grid(axis="y", color="#eeeeee")
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, loc="lower right", labelcolor="#191919")
    fig.suptitle(f"Open-loop step response at {v:.2f} V", x=0.1, ha="left",
                 fontsize=14, color="#191919")
    fig.savefig(FIG, dpi=150, bbox_inches="tight", facecolor="white")
    print(f"Figure saved to {FIG.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
