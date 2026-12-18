﻿﻿﻿﻿﻿# -*- coding: utf-8 -*-
"""Example 5: feasible-reference LOS (FR-LOS) versus per-leg LOS.

The per-leg LOS aims a fixed look-ahead point along the current leg and
switches waypoints by an acceptance circle; near a near-right-angle corner the
commanded heading then jumps and a 4.3 deg/s rudder cuts the corner.  FR-LOS
replaces the reference by a fillet-arc path whose radius is limited by the
available leg lengths and by the identified minimum turning radius, and walks
the look-ahead point along the whole path (path-parametric LOS).

Reproduces the simulated corridor cross-track RMS reported in the paper
(paper Table 4 / Fig. 12): at the four FR-LOS voyage speeds, LOS =
16.8 / 16.3 / 17.6 / 26.2 m and FR-LOS = 9.2 / 12.2 / 14.0 / 20.7 m.
"""
import numpy as np
from _bootstrap import OUT_DIR, plot_style
from usv_nomoto import ClosedLoopSim

plt = plot_style()

WAYPOINTS_EN = [
    (0.0, 0.0),
    (302.78, -18.55),
    (288.36, -129.87),
    (158.60, -126.16),
    (72.09, -120.60),
    (-57.67, -124.31),
]

# tag, speed (m/s), entry course (deg), E0, N0, waypoints to reach,
# paper simulated LOS corridor RMS / m, paper simulated FR-LOS RMS / m
RUNS = [
    ("PP    750 r/min", 2.4093, 107.21, -32.64, 12.43, 6, 15.4, 8.8),
    ("FR-LOS 750 r/min", 2.3121, 110.03, -34.63, 1.86, 6, 16.8, 9.2),
    ("FR-LOS 1250 r/min", 2.7239, 47.95, -29.36, -18.52, 6, 16.3, 12.2),
    ("FR-LOS 1500 r/min", 2.7718, 27.92, -19.41, -27.87, 6, 17.6, 14.0),
    ("FR-LOS 2000 r/min", 3.1577, 26.07, -6.86, -33.43, 4, 26.2, 20.7),
]

print("%-16s %7s | %-22s | %-22s | %-12s" %
      ("run", "U (kn)", "LOS  rms/max", "FR-LOS rms/max", "paper LOS/FR"))
traces = {}
for tag, U, psi0, E0, N0, end_wp, p_los, p_fr in RUNS:
    ml, dfl = ClosedLoopSim("los", WAYPOINTS_EN, U, psi0, E0, N0, end_wp).run()
    mf, dff = ClosedLoopSim("frlos", WAYPOINTS_EN, U, psi0, E0, N0,
                            end_wp).run()
    traces[tag] = (dfl, dff)
    print("%-16s %7.2f | %6.1f / %6.1f (%4.0f s) | %6.1f / %6.1f (%4.0f s) | "
          "%4.1f / %4.1f"
          % (tag, U * 1.94384, ml["crms"], ml["ymax"], ml["task_t"],
             mf["crms"], mf["ymax"], mf["task_t"], p_los, p_fr))

wp = np.asarray(WAYPOINTS_EN)
fig, axes = plt.subplots(1, 2, figsize=(12.2, 5.0), sharex=True, sharey=True)
colors = ["#1F6FB2", "#2E86C1", "#2874A6", "#1A5276", "#0E2F44"]
for ax, law, key in [(axes[0], "LOS", 0), (axes[1], "FR-LOS", 1)]:
    ax.plot(wp[:, 0], wp[:, 1], color="black", ls=(0, (7, 3)), lw=2.0,
            label="Waypoint path")
    ax.scatter(wp[:, 0], wp[:, 1], marker="D", s=46, facecolor="white",
               edgecolor="#5B2C82", lw=1.5, zorder=5)
    for (tag, *_), color in zip(RUNS, colors):
        df = traces[tag][key]
        ax.plot(df.E, df.N, color=color, lw=1.8, label=tag)
    ax.set_title(law, fontsize=13)
    ax.set_xlabel("East / m")
    ax.set_aspect("equal")
axes[0].set_ylabel("North / m")
axes[1].legend(frameon=False, fontsize=9, loc="lower left")
fig.tight_layout()
fig.savefig(OUT_DIR / "example5_frlos_sim.png", bbox_inches="tight",
            facecolor="white")
print("Figure saved: outputs/example5_frlos_sim.png")
