# -*- coding: utf-8 -*-
"""usv_nomoto: rate-limited steering gear + first-order Nomoto yaw model,
sea-trial identification and guidance closed-loop simulation for a
single-propeller single-rudder slender-hull unmanned surface vehicle (USV).

Modules
-------
model       : K(U), slew-rate limiter, first-order Nomoto yaw model.
identify    : data preprocessing + steady-turn segment extraction + K(U) fit
              and independent-step validation.
guidance    : waypoint geometry, pure pursuit / LOS / FR-LOS laws, heading PI.
simulation  : waypoint-following closed-loop simulation on the identified model.
"""

from .model import (
    SLEW_RATE_DPS,
    RUDDER_LIM_DEG,
    T_YAW_S,
    K_NOMINAL,
    K_of_U,
    rate_limit,
    ServoRateLimiter,
    NomotoYaw,
)
from .identify import (
    load_trial,
    resample_trial,
    find_steady_holds,
    estimate_K_segments,
    fit_K_U,
    fit_T_on_window,
    simulate_yaw,
    step_window_metrics,
)
from .guidance import (
    wrap180,
    WaypointPath,
    fillet_path,
    PathLOS,
    HeadingPIController,
)
from .simulation import ClosedLoopSim

__version__ = "1.0.0"

__all__ = [
    # model
    "SLEW_RATE_DPS", "RUDDER_LIM_DEG", "T_YAW_S", "K_NOMINAL", "K_of_U",
    "rate_limit", "ServoRateLimiter", "NomotoYaw",
    # identify
    "load_trial", "resample_trial", "find_steady_holds", "estimate_K_segments",
    "fit_K_U", "fit_T_on_window", "simulate_yaw", "step_window_metrics",
    # guidance
    "wrap180", "WaypointPath", "fillet_path", "PathLOS", "HeadingPIController",
    # simulation
    "ClosedLoopSim",
]
