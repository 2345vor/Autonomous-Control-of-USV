# -*- coding: utf-8 -*-
"""Sea-trial data preprocessing and Nomoto parameter identification
(paper Chapter 3).

Pipeline:
  1. load_trial / resample_trial - load CSV, unwrap course, SG-smooth,
                                   differentiate yaw rate, resample to 0.11 s;
  2. find_steady_holds            - detect intervals of (almost) constant
                                    rudder command after a step;
  3. estimate_K_segments          - median yaw rate over the second half of
                                    each interval -> K_hat = r_ss / delta;
  4. fit_K_U                      - first-order fit of |K_hat| against speed U;
  5. fit_T_on_window              - grid-search the yaw time constant T on an
                                    independent step window.
The selection rules (>=25 s hold, |delta|>8 deg, U>1.5 m/s, |K| in
(0.03, 0.25)) reproduce the paper's 79 valid segments and the fit
K ~= 0.0264 U + 0.034.
"""
from __future__ import annotations

import numpy as np
import pandas as pd
from scipy.signal import savgol_filter

from .model import rate_limit, K_NOMINAL, T_YAW_S, SLEW_RATE_DPS


# ---------------------------------------------------------------------------
# Data loading & preprocessing
# ---------------------------------------------------------------------------
def load_trial(csv_path: str) -> pd.DataFrame:
    """Load a released sea-trial step dataset (UTF-8 CSV).

    Required columns: t_s, course_deg, speed_mps, rudder_deg.
    """
    df = pd.read_csv(csv_path)
    required = {"t_s", "course_deg", "speed_mps", "rudder_deg"}
    missing = required.difference(df.columns)
    if missing:
        raise ValueError("Missing required columns: %s" % sorted(missing))
    return df


def resample_trial(df: pd.DataFrame, dt: float = 0.11,
                   course_win: int = 41, rate_win: int = 21):
    """Unwrap course, Savitzky-Golay smooth, differentiate and resample.

    Returns (tu, psi, r, U, d): uniform time, smoothed course (deg),
    yaw rate (deg/s), speed (m/s), rudder command (deg).
    """
    s = df["t_s"].to_numpy(dtype=float)
    course = np.unwrap(np.radians(df["course_deg"].to_numpy(dtype=float)),
                       period=2.0 * np.pi)
    U = df["speed_mps"].to_numpy(dtype=float)
    d = df["rudder_deg"].to_numpy(dtype=float)

    tu = np.arange(s[0], s[-1], dt)
    psi = savgol_filter(np.interp(tu, s, np.degrees(course)), course_win, 2)
    U = np.interp(tu, s, U)
    d = np.interp(tu, s, d)
    r = savgol_filter(np.gradient(psi, tu), rate_win, 2)
    return tu, psi, r, U, d


# ---------------------------------------------------------------------------
# Identification
# ---------------------------------------------------------------------------


def find_steady_holds(d, angle_tol: float = 1.5, min_duration: float = 25.0,
                      dt: float = 0.11):
    """Detect (a, b) index pairs of near-constant rudder-command intervals."""
    d = np.asarray(d, dtype=float)
    n = len(d)
    edges = [0]
    i = 0
    while i < n:
        j = i + 1
        while j < n and abs(d[j] - d[i]) < angle_tol:
            j += 1
        edges.append(min(j, n - 1))
        i = j
    return [(a, b) for a, b in zip(edges[:-1], edges[1:])
            if (b - a) * dt >= min_duration]


def estimate_K_segments(tu, r, U, d,
                        min_speed: float = 1.5,
                        min_rudder: float = 8.0,
                        k_low: float = 0.03,
                        k_high: float = 0.25,
                        dt: float = 0.11):
    """Estimate K_hat = median(r over second half) / mean(delta) per hold."""
    rows = []
    for a, b in find_steady_holds(d, dt=dt):
        dm = float(np.mean(d[a:b]))
        um = float(np.mean(U[a:b]))
        if abs(dm) < min_rudder or um < min_speed:
            continue
        mid = int((a + b) / 2)
        r_ss = float(np.median(r[mid:b]))
        k_hat = r_ss / dm
        if k_low < abs(k_hat) < k_high:
            rows.append(dict(t0=float(tu[a]), t1=float(tu[b]),
                             U=um, rudder=dm, K=k_hat,
                             sign=int(np.sign(dm)), r_ss=r_ss))
    return pd.DataFrame(rows)


def fit_K_U(seg: pd.DataFrame):
    """First-order fit of |K| against U; returns (slope, intercept)."""
    slope, intercept = np.polyfit(seg["U"].to_numpy(),
                                  np.abs(seg["K"].to_numpy()), 1)
    return float(slope), float(intercept)


def simulate_yaw(cmd, t, K: float = K_NOMINAL, T: float = T_YAW_S,
                 vmax: float = SLEW_RATE_DPS):
    """Open-loop response of the rate-limited gear + first-order Nomoto model.

    Returns (delta_limited, r, psi_cum).
    """
    t = np.asarray(t, dtype=float)
    dt = float(np.median(np.diff(t)))
    delta = rate_limit(cmd, dt, vmax)
    r = np.zeros_like(t)
    a = np.exp(-dt / T)
    for k in range(1, len(t)):
        r[k] = a * r[k - 1] + K * (1.0 - a) * delta[k - 1]
    psi = np.cumsum(r) * dt
    return delta, r, psi


def fit_T_on_window(tu_win, r_win, cmd_win, K: float = K_NOMINAL,
                    T_grid=None) -> tuple[float, np.ndarray]:
    """Grid-search T minimizing the yaw-rate RMSE on one step window."""
    if T_grid is None:
        T_grid = np.arange(6.0, 20.1, 0.5)
    rmses = []
    for T in T_grid:
        _, rr, _ = simulate_yaw(cmd_win, tu_win, K=K, T=float(T))
        rmses.append(float(np.sqrt(np.mean((rr - r_win) ** 2))))
    return float(T_grid[int(np.argmin(rmses))]), np.asarray(rmses)


def step_window_metrics(tu, r, psi, cmd, t0, t1, K, T):
    """Validation metrics on an independent +-25 deg step window.

    Data on [t0-3, t1] are used with the pre-step mean removed; returns
    measured/model steady yaw rates, yaw-rate RMSE and heading RMSE.
    """
    m = (tu >= t0 - 3) & (tu <= t1)
    c = np.asarray(cmd)[m].copy()
    c[tu[m] < t0] = 0.0
    dt = float(np.median(np.diff(tu[m])))
    _, r_m, psi_m = simulate_yaw(c, tu[m], K=K, T=T)
    base_r = float(np.mean(np.asarray(r)[m][tu[m] < t0]))
    base_p = float(np.mean(np.asarray(psi)[m][tu[m] < t0]))
    r_obs = np.asarray(r)[m] - base_r
    p_obs = np.asarray(psi)[m] - base_p
    second_half = (tu[m] - t0) > (t1 - t0) / 2
    return dict(
        t=tu[m] - t0,
        delta=rate_limit(c, dt),
        r_obs=r_obs, r_model=r_m,
        psi_obs=p_obs, psi_model=psi_m,
        r_ss_obs=float(np.median(r_obs[second_half])),
        r_ss_model=float(np.median(r_m[second_half])),
        r_rmse=float(np.sqrt(np.mean((r_m - r_obs) ** 2))),
        psi_rmse=float(np.sqrt(np.mean((psi_m - p_obs) ** 2))),
    )
