# -*- coding: utf-8 -*-
"""Closed-loop simulation on the identified model (paper Table 4,
"simulated pure pursuit RMS" column).

Faithful reimplementation of the paper's evaluation: slew-rate-limited
steering gear + first-order Nomoto model (K speed-dependent, T = 10 s)
with a PI heading autopilot, a 5 deg constant equivalent disturbance
rudder bias and small process noise; each run starts from the measured
corridor-entry state of one sea-trial run on the same waypoint polyline.
"""
from __future__ import annotations

import numpy as np
import pandas as pd

from .model import K_of_U, T_YAW_S, SLEW_RATE_DPS, RUDDER_LIM_DEG
from .guidance import WaypointPath, HeadingPIController, PathLOS, fillet_path


class ClosedLoopSim:
    """Waypoint-following closed-loop simulation.

    Parameters
    ----------
    law        : "direct" (pure pursuit: aim at the current waypoint),
                 "los", or "frlos" (feasible-reference LOS: fillet-arc path
                 plus path-parametric look-ahead).
    waypoints_en, U, psi0_deg, E0, N0 : waypoints and corridor-entry state.
    end_wp     : finish at waypoint number (6 for the 6-point task, 4 for
                 the 4-point task).
    disturbance_deg : constant equivalent disturbance rudder bias.
    noise_std_dps   : yaw-rate process noise std (deg/s).
    """

    def __init__(self,
                 law: str,
                 waypoints_en,
                 U: float,
                 psi0_deg: float,
                 E0: float,
                 N0: float,
                 end_wp: int,
                 dt: float = 0.1,
                 Kp: float = 0.6,
                 Ki: float = 0.0035,
                 T_yaw: float = T_YAW_S,
                 vmax: float = SLEW_RATE_DPS,
                 rudder_lim: float = RUDDER_LIM_DEG,
                 lookahead: float = 45.0,
                 accept_radius: float = 35.0,
                 disturbance_deg: float = 5.0,
                 noise_std_dps: float = 0.015,
                 seed: int = 7,
                 t_max: float = 1200.0,
                 fillet_radius: float = 55.0):
        if law not in ("direct", "los", "frlos"):
            raise ValueError('law must be "direct", "los" or "frlos"')
        self.law = law
        self.path = WaypointPath(waypoints_en, lookahead, accept_radius)
        self.smooth = None
        if law == "frlos":
            # fillet arcs sized by the identified turning capability
            self.smooth = PathLOS(
                fillet_path(waypoints_en[:end_wp], fillet_radius), lookahead)
        self.U = float(U)
        self.K = float(K_of_U(U))
        self.T = float(T_yaw)
        self.dt = float(dt)
        self.vmax = float(vmax)
        self.end_wp = int(end_wp)
        self.disturbance = float(disturbance_deg)
        self.noise_std = float(noise_std_dps)
        self.t_max = float(t_max)
        self.rng = np.random.default_rng(seed)
        self.pi = HeadingPIController(Kp, Ki, dt, rudder_lim=rudder_lim)
        self.E0, self.N0 = float(E0), float(N0)
        self.psi0 = float(psi0_deg)

    def run(self):
        e, n = self.E0, self.N0
        psi = np.radians(self.psi0)
        rr = 0.0
        delta = 0.0
        cur = 0
        t = 0.0
        a = np.exp(-self.dt / self.T)
        arrivals = {0: 0}
        log = []
        while cur < self.end_wp and t < self.t_max:
            if self.smooth is not None:
                hd = self.smooth.heading(e, n)
                _, seg_i, ye_now = self.smooth.project(e, n)
                closed = self.smooth.finished
            else:
                seg_i = cur
                if self.law == "direct":
                    hd = self.path.heading_direct(e, n, cur)
                else:
                    hd = self.path.heading_los(e, n, cur, (self.E0, self.N0))
                ye_now = self.path.cross_track(e, n, cur, (self.E0, self.N0))
                closed = False
            _, cmd = self.pi.command(hd, np.degrees(psi), self.dt)
            delta += float(np.clip(cmd - delta,
                                   -self.vmax * self.dt, self.vmax * self.dt))
            rr = (a * rr
                  + self.K * (1.0 - a) * (delta + self.disturbance)
                  + self.noise_std * self.rng.standard_normal())
            psi += np.radians(rr * self.dt)
            e += self.U * np.sin(psi) * self.dt
            n += self.U * np.cos(psi) * self.dt
            log.append((t, e, n, np.degrees(psi) % 360.0, cmd, delta, rr,
                        ye_now, seg_i))
            if closed:
                cur = self.end_wp
            elif self.smooth is None and np.hypot(
                    e - self.path.wp[cur, 0],
                    n - self.path.wp[cur, 1]) < self.path.accept_radius:
                cur += 1
                arrivals[cur] = len(log) - 1
            t += self.dt

        df = pd.DataFrame(log, columns=["t", "E", "N", "heading",
                                        "rudder_cmd", "rudder", "r",
                                        "cross_track", "leg"])
        # Corridor: from start up to arrival at the last waypoint.
        j_end = arrivals.get(self.end_wp - 1, len(df) - 1)
        ye_c = df["cross_track"].to_numpy()[:j_end + 1]
        metrics = dict(
            law=self.law, U=self.U, K=self.K,
            crms=float(np.sqrt(np.mean(ye_c ** 2))),
            ymax=float(np.max(np.abs(ye_c))),
            done=bool(cur >= self.end_wp),
            task_t=float(t),
        )
        return metrics, df
