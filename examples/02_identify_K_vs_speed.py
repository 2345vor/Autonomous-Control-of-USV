# -*- coding: utf-8 -*-
"""Example 2: Identify yaw gain K versus speed from steady turning segments
(corresponds to paper Fig. 4).

Reproduces the 79-segment scatter and the linear fit
K(U) = k*U + b (paper: k ~= 0.0264 s^-1/(m/s), b ~= 0.034 s^-1).
"""
import numpy as np
import pandas as pd
from _bootstrap import DATA_DIR, OUT_DIR, plot_style
from usv_nomoto import load_trial, resample_trial, estimate_K_segments, fit_K_U

plt = plot_style()

trials = ["rudder_steps_20260629.csv", "rudder_steps_20260727.csv"]
seg_all = []
for name in trials:
    df = load_trial(DATA_DIR / name)
    tu, psi, r, U, d = resample_trial(df)
    seg = estimate_K_segments(tu, r, U, d)
    seg["trial"] = name
    seg_all.append(seg)
    print("%s: %d valid steady-turning segments" % (name, len(seg)))
seg = pd.concat(seg_all, ignore_index=True)

slope, intercept = fit_K_U(seg)
print("Total valid segments: %d (paper: 79)" % len(seg))
print("Linear fit: K = %.4f U %+.4f (paper: 0.0264 U + 0.034)"
      % (slope, intercept))
print("K at nominal speed U0 = 2.3 m/s: %.3f s^-1" % (slope * 2.3 + intercept))
print("Speed coverage: %.2f - %.2f m/s" % (seg.U.min(), seg.U.max()))

fig, ax = plt.subplots(figsize=(6.6, 4.4))
star = seg.sign > 0
port = seg.sign < 0
ax.scatter(seg.U[star], seg.K[star], s=36, marker="^", facecolor="white",
           edgecolor="#C0392B", lw=1.5, label="Starboard steps", zorder=4)
ax.scatter(seg.U[port], np.abs(seg.K[port]), s=36, marker="v",
           facecolor="white", edgecolor="#1F6FB2", lw=1.5,
           label="Port steps", zorder=4)
us = np.linspace(max(1.4, seg.U.min()), min(5.3, seg.U.max()), 50)
ax.plot(us, slope * us + intercept, color="#161616", ls=(0, (6, 3)), lw=2.0,
        label=r"Fit $K=%.3fU%+.3f$" % (slope, intercept))
ax.set_xlabel(r"Speed $U$ / (m/s)")
ax.set_ylabel(r"Yaw gain $K$ / s$^{-1}$")
ax.legend(frameon=False, fontsize=10.5)
fig.tight_layout()
fig.savefig(OUT_DIR / "example2_K_vs_speed.png", bbox_inches="tight",
            facecolor="white")
print("Figure saved: outputs/example2_K_vs_speed.png")
