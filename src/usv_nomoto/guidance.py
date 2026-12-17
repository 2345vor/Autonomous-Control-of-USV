# -*- coding: utf-8 -*-
"""Path-leg guidance geometry and the heading PI controller (paper Section 4).

Convention: local metric coordinates (E, N) with E east, N north; headings
are compass angles clockwise from north, i.e. heading = atan2(dE, dN).
Three guidance laws are provided:
  pure pursuit - always aim at the current waypoint W_cur (internal name
                 "direct"; equivalent to zero look-ahead distance);
  LOS    - leg-projection line-of-sight: a lookahead point is placed on the
           current leg at along-track distance clipped to [0, L_i], and the
           leg switches when the boat enters the acceptance circle R_a;
  FR-LOS - feasible-reference LOS: the polyline is densified with tangent
           fillet arcs at the corners (``fillet_path``) and the look-ahead
           point is walked along the whole path by arc length (``PathLOS``),
           so the commanded heading is continuous and the corner radius is
           bounded by the identified minimum turning radius.
"""
from __future__ import annotations

import numpy as np

from .model import RUDDER_LIM_DEG


def wrap180(angle_deg):
    """Wrap an angle difference to (-180, 180] (shortest angular error)."""
    return (np.asarray(angle_deg, dtype=float) + 180.0) % 360.0 - 180.0


class WaypointPath:
    """Waypoint polyline and desired-heading computation."""

    def __init__(self, waypoints_en, lookahead: float = 45.0,
                 accept_radius: float = 35.0):
        self.wp = np.asarray(waypoints_en, dtype=float)
        self.lookahead = float(lookahead)
        self.accept_radius = float(accept_radius)

    def leg_geometry(self, cur: int, start_en):
        """Start, goal, unit vector (E, N) and length of the current leg."""
        s = np.asarray(start_en, dtype=float) if cur == 0 else self.wp[cur - 1]
        g = self.wp[cur]
        le, ln = g[0] - s[0], g[1] - s[1]
        L = float(np.hypot(le, ln))
        return s, g, le / L, ln / L, L

    def heading_direct(self, E, N, cur: int) -> float:
        """Desired heading of pure pursuit (aim at W_cur, deg)."""
        g = self.wp[cur]
        return float(np.degrees(np.arctan2(g[0] - E, g[1] - N)) % 360.0)

    def heading_los(self, E, N, cur: int, start_en) -> float:
        """Desired heading of leg-projection LOS (deg)."""
        s, _, ue, un, L = self.leg_geometry(cur, start_en)
        along = (E - s[0]) * ue + (N - s[1]) * un
        la = np.clip(along + self.lookahead, 0.0, L)
        gE, gN = s[0] + ue * la, s[1] + un * la
        return float(np.degrees(np.arctan2(gE - E, gN - N)) % 360.0)

    def cross_track(self, E, N, cur: int, start_en) -> float:
        """Signed cross-track error (cross product; >0 on starboard side)."""
        s, _, ue, un, _ = self.leg_geometry(cur, start_en)
        return (E - s[0]) * un - (N - s[1]) * ue


def fillet_path(waypoints_en, radius: float = 55.0, ds: float = 2.0):
    """Densify a waypoint polyline with tangent fillet arcs at the corners.

    The fillet radius is limited by both ``radius`` and the available leg
    lengths (45 % of each adjacent leg after the tangent offset), so a corner
    is never asked to bend tighter than the vessel can steer.  Returning a
    smoothly curved polyline removes the near-right-angle commands that make a
    rate-limited rudder cut the corner.
    """
    wp = np.asarray(waypoints_en, dtype=float)
    pts = [wp[0]]
    for i in range(1, len(wp) - 1):
        p0, p1, p2 = wp[i - 1], wp[i], wp[i + 1]
        t_in = (p1 - p0) / np.linalg.norm(p1 - p0)
        t_out = (p2 - p1) / np.linalg.norm(p2 - p1)
        cross = t_in[0] * t_out[1] - t_in[1] * t_out[0]
        phi = np.arccos(float(np.clip(t_in @ t_out, -1.0, 1.0)))
        if phi < 1e-3 or abs(cross) < 1e-6:
            pts.append(p1)
            continue
        tan_half = np.tan(phi / 2.0)
        r = min(radius, 0.45 * np.linalg.norm(p1 - p0) / tan_half,
                0.45 * np.linalg.norm(p2 - p1) / tan_half)
        tl = r * tan_half
        pin, pout = p1 - tl * t_in, p1 + tl * t_out
        sgn = -1.0 if cross > 0 else 1.0
        c = pin + r * sgn * np.array([-t_in[1], t_in[0]])
        a0 = np.arctan2(pin[1] - c[1], pin[0] - c[0])
        a1 = np.arctan2(pout[1] - c[1], pout[0] - c[0])
        da = (a1 - a0 + np.pi) % (2 * np.pi) - np.pi
        k = max(int(abs(da) * r / ds), 2)
        pts.append(pin)
        for j in range(1, k):
            a = a0 + da * j / k
            pts.append(c + r * np.array([np.cos(a), np.sin(a)]))
        pts.append(pout)
    pts.append(wp[-1])
    return np.asarray(pts)


class PathLOS:
    """Path-parametric LOS on a densified polyline.

    The look-ahead point is placed at arc length ``s_g + L_d`` measured along
    the whole path (crossing segment boundaries), so short densified segments
    no longer truncate the look-ahead; the acceptance-circle switch of the
    per-leg law is replaced by monotone arc-length progress.
    """

    def __init__(self, path_en, lookahead: float = 45.0):
        self.path = np.asarray(path_en, dtype=float)
        seg = np.diff(self.path, axis=0)
        self.len = np.hypot(seg[:, 0], seg[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.len)])
        self.total = float(self.cum[-1])
        self.unit = seg / self.len[:, None]
        self.lookahead = float(lookahead)
        self.s_g = 0.0
        self.i_seg = 0

    def project(self, E, N):
        """Monotone projection onto the path; return (s_g, i_seg, y_e)."""
        best = (np.inf, self.s_g, self.i_seg)
        for i in range(max(0, self.i_seg - 1),
                       min(len(self.len), self.i_seg + 8)):
            v = np.array([E, N]) - self.path[i]
            s = float(np.clip(v @ self.unit[i], 0.0, self.len[i]))
            d = float(np.linalg.norm(v - s * self.unit[i]))
            if d < best[0]:
                best = (d, self.cum[i] + s, i)
        self.s_g = max(self.s_g, best[1])
        self.i_seg = best[2]
        v = np.array([E, N]) - self.path[self.i_seg]
        ye = float(v[0] * self.unit[self.i_seg][1]
                   - v[1] * self.unit[self.i_seg][0])
        return self.s_g, self.i_seg, ye

    def heading(self, E, N) -> float:
        """Desired heading (deg) of the path-parametric LOS."""
        s_g, _, _ = self.project(E, N)
        st = min(s_g + self.lookahead, self.total)
        j = int(np.searchsorted(self.cum, st, side="right") - 1)
        j = min(max(j, 0), len(self.len) - 1)
        g = self.path[j] + (st - self.cum[j]) * self.unit[j]
        return float(np.degrees(np.arctan2(g[0] - E, g[1] - N)) % 360.0)

    @property
    def finished(self) -> bool:
        return self.s_g >= self.total - 1.0


class HeadingPIController:
    """Heading PI rudder command with anti-windup (parameters used in the
    paper's closed-loop simulation).

    Unlike the conditional-integration autopilot on the real boat, the
    simulation uses a continuous PI law that integrates only while the
    rudder command is unsaturated (|cmd| < 29 deg), with the integral
    state limited to +-15 deg.
    """

    def __init__(self, Kp: float = 0.6, Ki: float = 0.0035,
                 dt: float = 0.1, i_limit: float = 15.0,
                 rudder_lim: float = RUDDER_LIM_DEG):
        self.Kp = Kp
        self.Ki = Ki
        self.dt = dt
        self.i_limit = i_limit
        self.rudder_lim = rudder_lim
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def command(self, heading_desired: float, heading_deg: float,
                dt: float | None = None) -> tuple[float, float]:
        """Return (proportional term P, anti-windup rudder command)."""
        dt = self.dt if dt is None else dt
        eh = float(wrap180(heading_desired - heading_deg))
        P = self.Kp * eh
        cmd_unsat = P + self.integral
        if abs(cmd_unsat) < self.rudder_lim:
            self.integral = float(np.clip(
                self.integral + self.Ki * eh * dt,
                -self.i_limit, self.i_limit))
        cmd = float(np.clip(P + self.integral,
                            -self.rudder_lim, self.rudder_lim))
        return P, cmd
