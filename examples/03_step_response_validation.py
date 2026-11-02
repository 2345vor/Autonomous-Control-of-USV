# -*- coding: utf-8 -*-
"""Example 3: Validate the nominal Nomoto model on two independent rudder
step windows (corresponds to paper Fig. 5).

Windows (elapsed seconds of the 2026-07-27 trial):
  (a) +25 deg step at 7059 s, U ~= 2.34 m/s;
  (b) -25 deg step at 5667 s, U ~= 2.56 m/s.
The model steady yaw rate is 2.50 / -2.50 deg/s (K = 0.10 s^-1), matching
the paper text. Exact paper reference for the fit quality:
  (a) yaw-rate RMSE 0.77 deg/s, heading RMSE over 114 s = 4.3 deg;
  (b) yaw-rate RMSE 1.13 deg/s, heading RMSE = 7.4 deg.
The measured steady rates quoted in the paper prose (2.46 and -3.68 deg/s)
were taken from hand-selected late plateau intervals; the script reports the
robust median over the second half of each window instead.
"""
import numpy as np
from _bootstrap import DATA_DIR, OUT_DIR, plot_style
from ulv_nomoto import (load_trial, resample_trial, step_window_metrics,
                        K_NOMINAL, T_YAW_S)

plt = plot_style()

df = load_trial(DATA_DIR / "rudder_steps_20260727.csv")
tu, psi, r, U, d = resample_trial(df)

windows = [(7059, 7173, r"(a) Starboard $+25^\circ$, $U\approx2.34$ m/s"),
           (5667, 5755, r"(b) Port $-25^\circ$, $U\approx2.56$ m/s")]

fig, axes = plt.subplots(2, 2, figsize=(11.4, 6.4))
for col, (t0, t1, title) in enumerate(windows):
    m = step_window_metrics(tu, r, psi, d, t0, t1, K=K_NOMINAL, T=T_YAW_S)
    print(title)
    print("  steady r: measured %+.2f deg/s | model %+.2f deg/s"
          % (m["r_ss_obs"], m["r_ss_model"]))
    print("  yaw-rate RMSE = %.2f deg/s | heading RMSE = %.1f deg"
          % (m["r_rmse"], m["psi_rmse"]))

    a0 = axes[0, col]
    a0.plot(m["t"], m["r_obs"], lw=1.9, color="#C0392B",
            label=r"Sea trial $r$")
    a0.plot(m["t"], m["r_model"], ls=(0, (5, 2)), lw=1.9, color="#1F6FB2",
            label=r"Model $r$")
    a0.set_ylabel(r"$r$ / ($^\circ$/s)")
    a0.set_title(title, loc="left", fontweight="bold", fontsize=12, pad=5)
    a0.legend(frameon=False, loc="lower right", fontsize=10)
    axr = a0.twinx()
    axr.plot(m["t"], m["delta"], color="#5A5A5A", lw=1.3, alpha=.8)
    axr.set_ylabel(r"$\delta$ / ($^\circ$)")
    axr.set_ylim(-35, 35)
    axr.grid(False)

    a1 = axes[1, col]
    a1.plot(m["t"], m["psi_obs"], lw=1.9, color="#C0392B",
            label=r"Sea trial $\Delta\psi$")
    a1.plot(m["t"], m["psi_model"], ls=(0, (5, 2)), lw=1.9, color="#1F6FB2",
            label=r"Model $\Delta\psi$")
    a1.set_xlabel("Time / s")
    a1.set_ylabel(r"$\Delta\psi$ / ($^\circ$)")
    a1.legend(frameon=False, fontsize=10, loc="upper center")

fig.tight_layout(h_pad=1.4, w_pad=1.8)
fig.savefig(OUT_DIR / "example3_step_validation.png", bbox_inches="tight",
            facecolor="white")
print("Figure saved: outputs/example3_step_validation.png")
