# -*- coding: utf-8 -*-
"""Example 1: Estimate the rudder slew-rate limit from a sea-trial reversal
(corresponds to paper Fig. 3).

Data: rudder_slew_20260904.csv is an approx. 28 s window of one full
+29 deg <-> -29 deg reversal. The slew rate is estimated from the
saturated ramp between the -19 deg and +19 deg crossings of the measured
rudder angle: v_bar = 38 deg / dt.
"""
import numpy as np
import pandas as pd
from _bootstrap import DATA_DIR, OUT_DIR, plot_style

plt = plot_style()

df = pd.read_csv(DATA_DIR / "rudder_slew_20260904.csv")
t = df["t_s"].to_numpy()
cmd = df["rudder_cmd_deg"].to_numpy()
act = df["rudder_actual_deg"].to_numpy()

# The rising -29 -> +29 ramp has a startup dead zone and a deceleration
# near saturation; the slew limit is the slope of its linear middle part.
drate = np.gradient(act, t)
ramp = (drate > 2.5) & (act > -14.0) & (act < 14.0)
ta, ya = t[ramp], act[ramp]
v_est, b_est = np.polyfit(ta, ya, 1)
# Crossing times of the fitted tangent at -19 deg / +19 deg (as in paper Fig. 3)
x_lo = (-19.0 - b_est) / v_est
x_hi = (19.0 - b_est) / v_est
full_reversal_s = 58.0 / v_est
print("Linear ramp fit over [-14, +14] deg, %d samples" % len(ta))
print("Estimated slew-rate limit v_bar = %.2f deg/s (paper: 4.3 deg/s)"
      % v_est)
print("Equivalent full +-29 deg reversal time = %.1f s (paper: ~14 s)"
      % full_reversal_s)

fig, ax = plt.subplots(figsize=(7.2, 4.0))
ax.plot(t, cmd, lw=1.8, color="#161616", label=r"Commanded $\delta_c$")
ax.plot(t, act, lw=2.2, color="#C0392B", label=r"Measured $\delta$")
ax.plot([x_lo, x_hi], [-19, 19], ls="--", lw=1.6, color="#1F6FB2",
        label=r"Fit slope $\bar v_\delta=%.2f\ ^\circ$/s" % v_est)
ax.axhline(0, color="#999999", lw=.7)
ax.set_xlabel("Time / s")
ax.set_ylabel(r"Rudder angle / ($^\circ$)")
ax.set_ylim(-35, 35)
ax.legend(frameon=False, loc="upper right")
fig.tight_layout()
fig.savefig(OUT_DIR / "example1_rudder_slew.png", bbox_inches="tight",
            facecolor="white")
print("Figure saved: outputs/example1_rudder_slew.png")
