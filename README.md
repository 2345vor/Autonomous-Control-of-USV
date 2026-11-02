<<<<<<< HEAD
# Autonomous Control of ULV

**Sea-trial identification of a rate-limited steering gear + first-order Nomoto
yaw model for a single-propeller, single-rudder slender-hull ULV, with
closed-loop guidance simulation (pure pursuit, LOS, and FR-LOS) on the
identified model.**

[English](README.md) | [中文说明](README_zh.md)

---

This repository accompanies the paper

> P. Liu, Y. Fan, X. Zhang, X. Sun, W. Jiao, and X. Zhou, "Autonomous Control of a Slender-Body Unmanned Latent Vehicle in the Sea-Air Critical State: Theory and Experiment," *IEEE Transactions on Industrial Electronics*, under review, 2026.

It releases the *minimum necessary subset* of the sea-trial data together with
the complete identification and simulation code, so that every quantitative
result used in the paper can be reproduced independently.

## Model

The identified model contains only a small set of physically meaningful
parameters:

* steering gear (slew-rate saturation):

  ```
  delta_dot = sat_{v_bar}( (delta_c - delta) / tau_c ),   v_bar = 4.3 deg/s
  ```

  with rudder hard limit `|delta| <= 29 deg` (a full ±29 deg reversal takes
  about 14 s);
* first-order Nomoto yaw dynamics:

  ```
  T * r_dot + r = K(U) * (delta + delta_d),     psi_dot = r
  K(U) = 0.0264 U + 0.034  (1/s, U in m/s),      T = 10 s
  ```

  identified from 79 steady turning segments (rudder steps of ±25 deg and
  others) over U = 1.7–5.0 m/s;
* guidance: pure pursuit (always aim at the current waypoint, zero
  look-ahead), per-leg LOS (fixed look-ahead on the current leg, acceptance
  circle switching), and **FR-LOS** (feasible-reference LOS) — a
  rate-feasibility bound fixes the admissible look-ahead window, and
  near-right-angle corners are replaced by fillet arcs whose radius adapts to
  the turn angle, adjacent leg lengths, and the identified minimum turning
  radius, with the look-ahead point walked along the whole path.
  The heading loop is a conditional-integral PI autopilot
  (`Kp = 0.6`, `Ki = 0.0035`, integral gated by error, yaw-rate, and
  actuator-lag hysteresis).

## Key reproduced results

| Quantity                             |                            This code |                              Paper |
| ------------------------------------ | -----------------------------------: | ---------------------------------: |
| Rudder slew-rate limit               | 4.33 deg/s (full reversal ≈ 13.4 s) |                 4.3 deg/s, ≈ 14 s |
| Valid steady turning segments        |                                   79 |                                 79 |
| K(U) fit                             |            `K = 0.0264 U + 0.0340` |           `K = 0.0264 U + 0.034` |
| K at U₀ = 2.3 m/s                   |                          0.095 s⁻¹ |                      ≈ 0.10 s⁻¹ |
| +25° step: yaw-rate / heading RMSE  |                   0.77 deg/s / 4.3° |                         0.77 / 4.3 |
| −25° step: yaw-rate / heading RMSE |                   1.13 deg/s / 7.4° |                         1.13 / 7.4 |
| PP corridor RMS (5 runs)             |   18.3 / 19.3 / 26.9 / 25.6 / 34.8 m | 18.5 / 19.4 / 27.2 / 25.8 / 35.3 m |
| LOS corridor RMS (5 runs)            |   15.4 / 16.8 / 16.3 / 17.6 / 26.2 m | 15.5 / 17.0 / 16.6 / 17.9 / 27.0 m |
| FR-LOS corridor RMS (LOS-entry runs) |           9.2 / 12.2 / 14.0 / 20.7 m |         9.4 / 12.4 / 14.3 / 21.3 m |

Small last-digit differences come from rounding of the measured
corridor-entry states used as initial conditions.

### K–speed identification

![K vs speed](figures/fig_K_vs_speed.png)

*Scatter and linear fit of the turning index K against speed from 79
steady-turning segments. The slope 0.0264 s⁻² and intercept 0.034 s⁻¹ are
used by the heading loop and the FR-LOS rate-feasibility bound.*

### Model validation on independent ±25° steps

![Step validation](figures/fig_step_validation.png)

*Measured (blue) vs. model (orange) yaw rate and heading on two independent
step responses not used for identification. The model is accurate for
medium/low-speed starboard turns; port-rudder asymmetry bounds the
uncertainty.*

### FR-LOS vs. LOS closed-loop comparison

![FR-LOS comparison](figures/fig_frlos_comparison.png)

*Simulated corridor cross-track error for LOS (top) and FR-LOS (bottom) at
four engine speeds. With the heading loop untouched, FR-LOS reduces the
corridor RMS by 20–45 % and the post-turn peak from 37–53 m to 19–42 m.*

## Repository layout

```
Autonomous-Control-of-ULV/
├── data/sea_trials/             # Reduced, anonymized sea-trial data (CSV)
│   ├── rudder_steps_20260629.csv
│   ├── rudder_steps_20260727.csv
│   └── rudder_slew_20260904.csv
├── src/ulv_nomoto/              # Library package (4 modules)
│   ├── model.py                 # K(U), slew-rate limiter, Nomoto yaw model
│   ├── identify.py              # Data preprocessing + segment extraction + K(U) fit + validation
│   ├── guidance.py              # Waypoint geometry, PP / LOS / FR-LOS, heading PI
│   └── simulation.py            # Closed-loop waypoint-following simulation
├── examples/                    # Reproduce the paper figures / table values
│   ├── 01_rudder_slew_rate.py
│   ├── 02_identify_K_vs_speed.py
│   ├── 03_step_response_validation.py
│   ├── 04_guidance_closed_loop_sim.py
│   └── 05_fr_los_comparison.py
├── figures/                     # Key reproduced figures (committed)
├── outputs/                     # Generated figures (created at runtime, ignored)
├── pyproject.toml
├── requirements.txt
└── LICENSE
```

## Data statement

Only the channels required for identification are released; **no position,
GNSS coordinate, waypoint coordinate or track information** is included in
the identification data.

| File                          |    Rows | Columns                                    | Content                                                                                    |
| ----------------------------- | ------: | ------------------------------------------ | ------------------------------------------------------------------------------------------ |
| `rudder_steps_20260629.csv` |  60,927 | `t_s, course_deg, speed_mps, rudder_deg` | Long rudder-step trials, 2026-06-29                                                        |
| `rudder_steps_20260727.csv` | 179,513 | same                                       | Long rudder-step trials, 2026-07-27 (also contains the two independent validation windows) |
| `rudder_slew_20260904.csv`  |   3,442 | `t_s, rudder_cmd_deg, rudder_actual_deg` | One full ±29 deg rudder reversal window                                                   |

Notes:

* Timestamps are elapsed seconds from the start of the released record
  (the original logger time had 1 s resolution, about 9 rows per second;
  this structure is preserved intentionally — see `resample_trial`).
* `course_deg` is GNSS course over ground; `speed_mps` is speed over ground.
* The waypoint polyline used in Examples 4 and 5 is given in **local,
  relative metric coordinates (E, N)** only; it is not derived from any
  geodetic position.

## Installation

```bash
# with pip (editable install)
pip install -e .

# or, without installing: install the dependencies and run examples directly
pip install -r requirements.txt
```

Python 3.9+ is required.

## Quick start

```bash
cd examples
python 01_rudder_slew_rate.py
python 02_identify_K_vs_speed.py
python 03_step_response_validation.py
python 04_guidance_closed_loop_sim.py
python 05_fr_los_comparison.py
```

The scripts run headless (matplotlib `Agg` backend) and write figures to
`outputs/`.

## Minimal API example

```python
from ulv_nomoto import (load_trial, resample_trial,
                        estimate_K_segments, fit_K_U)

tu, psi, r, U, d = resample_trial(load_trial(
    "data/sea_trials/rudder_steps_20260727.csv"))
segments = estimate_K_segments(tu, r, U, d)
slope, intercept = fit_K_U(segments)
print(slope, intercept)     # 0.0264..., 0.0340...
```

## Citation

If you use this code or data in academic work, please cite the companion paper:

```bibtex
@ARTICLE{Liu2026single,
  author  = {Liu, Peng and Fan, Yunsheng and Zhang, Xiaoning and Sun, Xiaojie and Jiao, Weijia and Zhou, Xinyu},
  journal = {IEEE Transactions on Industrial Electronics},
  title   = {Autonomous Control of a Slender-Body Unmanned Latent Vehicle in the Sea-Air Critical State: Theory and Experiment},
  year    = {2026},
  note    = {under review},
}
```

A related study on multi-ULV formation control from the same group is:

```bibtex
@ARTICLE{Fan2026muti,
  author  = {Fan, Yunsheng and Liu, Peng and Duan, Fugao and Sun, Xiaojie and Zhang, Xiaoning and An, Quan},
  journal = {Control Engineering Practice},
  title   = {A Practical Data-Driven Framework for Multi-ULV Formation Switching Control: Design and Experimental Validation},
  year    = {2026},
}
```

## License

Released under the [MIT License](LICENSE).
=======
# Autonomous-Control-of-ULV
Autonomous Control of ULV
>>>>>>> a25aff7d2e0406ba5205f3dee72269d432ef8cc9
