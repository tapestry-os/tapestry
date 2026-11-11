"""
plot_paper.py — The architecture paper's CP-versus-AP partition figure.

Usage
─────
    python plot_paper.py DIR OUT.png

DIR holds ap_*.csv and cp_*.csv from seeded runs of the `default` scenario
(reproduce_fig.sh makes them).  Each panel shows the mean over runs of the
fleet-mean value, with a band of one standard deviation across runs; plot.py,
by contrast, plots one or more single runs with a band across elements.

Times are shifted by the orchestrator's 1.3 s start-up (0.3 s broker bind +
1.0 s element start, main.py) so the partition is at 5 s and the heal at 15 s.
Shading marks the interval in which CP elements are degraded.  The numbers the
paper quotes are printed to stdout.
"""
import glob
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OFFSET, BIN, PART, HEAL = 1.3, 0.2, 5.0, 15.0
AP_C, CP_C = "#2a78d6", "#eb6834"
INK, MUTED, GRID = "#1f1f1e", "#6b6a64", "#e4e3de"

def per_run(path):
    d = pd.read_csv(path)
    d["t"] = ((d.wall_time_s - OFFSET) / BIN).round() * BIN
    d = d[(d.t >= 0) & (d.t <= 25)]
    g = d.groupby("t")
    return pd.DataFrame({
        "degraded": g.degraded.mean(),
        "err": g.mean_position_error.mean(),
        "age": g.mean_age_ms.mean(),
        "sep": g.min_separation.mean(),
    })

def agg(paths):
    runs = [per_run(p) for p in paths]
    cat = pd.concat(runs, keys=range(len(runs)))
    g = cat.groupby(level=1)
    return g.mean(), g.std().fillna(0), runs

d = sys.argv[1]
ap_m, ap_s, ap_runs = agg(sorted(glob.glob(f"{d}/ap_*.csv")))
cp_m, cp_s, cp_runs = agg(sorted(glob.glob(f"{d}/cp_*.csv")))

# CP degraded window: where the run-mean degraded fraction exceeds half.
deg = cp_m.degraded
on = deg[deg > 0.5].index
win = (on.min(), on.max() + BIN) if len(on) else None

plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED,
                     "axes.labelcolor": INK, "xtick.color": MUTED,
                     "ytick.color": MUTED})
fig, axes = plt.subplots(4, 1, figsize=(6.5, 7.2), sharex=True)
panels = [("degraded", "Fraction degraded"),
          ("err", "Mean position error (units)"),
          ("age", "Mean entry age (ms)"),
          ("sep", "Minimum separation (units)")]
for ax, (col, ylabel) in zip(axes, panels, strict=True):
    if win:
        ax.axvspan(*win, color="#d6d5cf", alpha=0.6, lw=0, zorder=0)
    for x in (PART, HEAL):
        ax.axvline(x, color=MUTED, lw=1, ls="--", zorder=4)
    for m, s, c, lab in ((ap_m, ap_s, AP_C, "AP ($b=0$)"),
                         (cp_m, cp_s, CP_C, "CP ($b=1$)")):
        t = m.index.values
        ax.fill_between(t, m[col] - s[col], m[col] + s[col], color=c,
                        alpha=0.18, lw=0, zorder=2)
        ax.plot(t, m[col], color=c, lw=2, label=lab, zorder=3)
    ax.set_ylabel(ylabel)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.spines[["top", "right"]].set_visible(False)
axes[0].set_ylim(-0.05, 1.05)
top = axes[0]
top.text(PART, 1.12, "partition", ha="center", color=MUTED, fontsize=8,
         transform=top.get_xaxis_transform())
top.text(HEAL, 1.12, "heal", ha="center", color=MUTED, fontsize=8,
         transform=top.get_xaxis_transform())
if win:
    top.text(sum(win) / 2, 0.5, "CP degraded", ha="center", va="center",
             color=INK, fontsize=8)
axes[0].legend(loc="upper right", frameon=False)
axes[-1].set_xlabel("Time since scenario start (s)")
axes[-1].set_xlim(0, 25)
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=200)

# Numbers for the text.
def at(m, t):
    return m.loc[m.index[np.argmin(abs(m.index.values - t))]]
print(f"runs: AP {len(ap_runs)}, CP {len(cp_runs)}")
print("CP degraded window (run mean > 0.5):",
      tuple(round(float(x), 1) for x in win) if win else None)
for name, runs in (("AP", ap_runs), ("CP", cp_runs)):
    d_on = [r.degraded[r.degraded > 0.5].index for r in runs]
    starts = [round(float(x.min()), 1) for x in d_on if len(x)]
    ends = [round(float(x.max() + BIN), 1) for x in d_on if len(x)]
    e_heal = [at(r, HEAL - BIN).err for r in runs]
    zero = [r[(r.index > HEAL) & (r.err < 1e-6)].index.min() for r in runs]
    peak_p = [r[(r.index > PART) & (r.index < HEAL)].err.max() for r in runs]
    print(f"{name}: degraded start {starts} end {ends}")
    print(f"{name}: err just before heal mean {np.mean(e_heal):.2f} "
          f"range {min(e_heal):.2f}-{max(e_heal):.2f}; peak during partition "
          f"{np.mean(peak_p):.2f} ({min(peak_p):.2f}-{max(peak_p):.2f})")
    print(f"{name}: error zero after heal at {[round(float(z - HEAL), 1) for z in zero]} s")
if win:
    e_on = at(cp_m, win[0]).err
    e_off = at(cp_m, win[1] - BIN).err
    print(f"CP err at degrade start {e_on:.2f}, at degrade end {e_off:.2f}")
print("sep before partition %.1f, mid-partition after expiry %.1f" %
      (at(ap_m, 4.0).sep, at(ap_m, 13.0).sep))
