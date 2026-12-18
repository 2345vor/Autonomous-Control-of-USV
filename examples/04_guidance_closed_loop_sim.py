﻿﻿﻿﻿﻿# -*- coding: utf-8 -*-
"""Example 4: Closed-loop guidance comparison on the identified model
(corresponds to paper Table 4 / Fig. 12, simulated columns).

The identified rate-limited Nomoto model is driven by a PI heading
autopilot and one of two guidance laws:
  pure pursuit (law="direct") - always aim at the current waypoint
           (bearing command jumps at leg switches and corners are cut);
  LOS    - leg-projection line-of-sight with L_d = 45 m, R_a = 35 m.
Each run starts from the measured corridor-entry state of the corresponding
sea-trial run (the four FR-LOS voyages at 750/1250/1500/2000 r/min, plus the
PP voyage at 750 r/min); a 5 deg equivalent disturbance rudder bias is
applied. Paper reference (simulated pure-pursuit corridor cross-track RMS at
the four FR-LOS voyage speeds): 19.3 / 27.0 / 25.5 / 34.8 m; the additional
PP-voyage entry run reproduces 18.3 m.
"""
import numpy as np
from _bootstrap import OUT_DIR, plot_style
from usv_nomoto import ClosedLoopSim

plt = plot_style()

# Six-waypoint polyline in local metric coordinates (E east, N north),
# origin at W1; only relative geometry, no geodetic information.
WAYPOINTS_EN = [
    (0.0, 0.0),
    (302.78, -18.55),
    (288.36, -129.87),
    (158.60, -126.16),
    (72.09, -120.60),
    (-57.67, -124.31),
]

# tag, engine rpm, speed (m/s), entry course (deg), E0, N0, waypoints reached
RUNS = [
    # tag, engine rpm, speed (m/s), entry course (deg), E0, N0,
    # waypoints reached, paper simulated PP corridor RMS / m
    ("PP    750 r/min", 750, 2.4093, 107.21, -32.64, 12.43, 6, 18.3),
    ("FR-LOS 750 r/min", 750, 2.3121, 110.03, -34.63, 1.86, 6, 19.3),
    ("FR-LOS 1250 r/min", 1250, 2.7239, 47.95, -29.36, -18.52, 6, 27.0),
    ("FR-LOS 1500 r/min", 1500, 2.7718, 27.92, -19.41, -27.87, 6, 25.5),
    ("FR-LOS 2000 r/min", 2000, 3.1577, 26.07, -6.86, -33.43, 4, 34.8),
]

results = []
print("%-15s %8s | %-26s | %-26s | paper PP" %
      ("run", "U (kn)", "PP RMS / done / t", "LOS RMS / done / t"))
traces = {}
for tag, rpm, U, psi0, E0, N0, end_wp, paper_pp in RUNS:
    md, dfd = ClosedLoopSim("direct", WAYPOINTS_EN, U, psi0, E0, N0,
                            end_wp).run()
    ml, dfl = ClosedLoopSim("los", WAYPOINTS_EN, U, psi0, E0, N0,
                            end_wp).run()
    results.append((tag, U, md, ml, paper_pp))
    traces[tag] = (dfd, dfl)
    print("%-15s %8.2f | %6.1f m / %5s / %6.0f s | %6.1f m / %5s / %6.0f s | "
          "%5.1f m" %
          (tag, U * 1.94384, md["crms"], md["done"], md["task_t"],
           ml["crms"], ml["done"], ml["task_t"], paper_pp))

# ---------------- trajectories: pure pursuit vs LOS ----------------
wp = np.asarray(WAYPOINTS_EN)
fig, axes = plt.subplots(1, 2, figsize=(12.2, 5.0), sharex=True, sharey=True)
colors = ["#1F6FB2", "#2E86C1", "#2874A6", "#1A5276", "#0E2F44"]
for ax, law, key in [(axes[0], "Pure pursuit", 0), (axes[1], "LOS", 1)]:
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
fig.savefig(OUT_DIR / "example4_guidance_sim.png", bbox_inches="tight",
            facecolor="white")
print("Figure saved: outputs/example4_guidance_sim.png")
