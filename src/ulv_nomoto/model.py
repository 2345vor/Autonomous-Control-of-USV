# -*- coding: utf-8 -*-
"""Rate-limited steering gear and first-order Nomoto yaw model
(paper Eqs. (4)-(5), (8)).

Only three physically meaningful parameters are used:
    steering gear  delta_dot = sat_{v_bar}((delta_c - delta) / tau_c);
                   for large signals this is a slew-rate saturation with the
                   measured limit v_bar ~= 4.3 deg/s;
    Nomoto yaw     T*r_dot + r = K*(delta + delta_d);
    kinematics     psi_dot = r.
"""
from __future__ import annotations

import numpy as np

# ---------------- Identified / design nominal parameters ----------------
SLEW_RATE_DPS = 60.0 / 14.0     # measured slew limit ~= 4.29 deg/s (full reversal ~14 s)
RUDDER_LIM_DEG = 29.0           # autonomous rudder command hard limit / deg
T_YAW_S = 10.0                  # nominal yaw time constant / s
K_NOMINAL = 0.10                # yaw gain at nominal speed U0 = 2.3 m/s / s^-1


def K_of_U(U):
    """Yaw gain K(U) = 0.0264 U + 0.034, identified from 79 steady turning
    segments over U = 1.7-5.0 m/s (paper Eq. (9))."""
    return 0.0264 * np.asarray(U, dtype=float) + 0.034


def rate_limit(cmd, dt: float, vmax: float = SLEW_RATE_DPS):
    """Apply slew-rate saturation to a command sequence (forward Euler)."""
    cmd = np.asarray(cmd, dtype=float)
    out = np.empty_like(cmd)
    out[0] = cmd[0]
    for k in range(1, len(cmd)):
        out[k] = out[k - 1] + np.clip(cmd[k] - out[k - 1],
                                      -vmax * dt, vmax * dt)
    return out


class ServoRateLimiter:
    """Steering-gear slew-rate saturation with rudder angle hard limit."""

    def __init__(self,
                 vmax: float = SLEW_RATE_DPS,
                 lim: float = RUDDER_LIM_DEG,
                 dt: float = 0.1,
                 angle0: float = 0.0):
        self.vmax = vmax
        self.lim = lim
        self.dt = dt
        self.angle = float(angle0)

    def reset(self, angle0: float = 0.0):
        self.angle = float(angle0)

    def step(self, cmd_deg: float, dt: float | None = None) -> float:
        dt = self.dt if dt is None else dt
        cmd_deg = float(np.clip(cmd_deg, -self.lim, self.lim))
        self.angle += float(np.clip(cmd_deg - self.angle,
                                    -self.vmax * dt, self.vmax * dt))
        return self.angle


class NomotoYaw:
    """First-order Nomoto model T*r_dot+r = K*(delta+delta_d), psi_dot = r.

    All angles are in degrees, time in seconds. delta_d is an equivalent
    constant environmental rudder bias.
    """

    def __init__(self,
                 K: float = K_NOMINAL,
                 T: float = T_YAW_S,
                 dt: float = 0.1,
                 disturbance_deg: float = 0.0,
                 r0: float = 0.0,
                 psi0: float = 0.0):
        self.K = K
        self.T = T
        self.dt = dt
        self.disturbance_deg = disturbance_deg
        self.r = r0
        self.psi = psi0

    def step(self, delta_deg: float, noise_dps: float = 0.0,
             dt: float | None = None):
        dt = self.dt if dt is None else dt
        a = np.exp(-dt / self.T)
        self.r = (a * self.r
                  + self.K * (1.0 - a) * (delta_deg + self.disturbance_deg)
                  + noise_dps)
        self.psi += self.r * dt
        return self.r, self.psi
