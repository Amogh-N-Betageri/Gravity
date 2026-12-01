"""Smooth 50 Hz trajectory generation (quintic S-curve, cosine, and Cartesian moves)."""

from __future__ import annotations

import math
from typing import List, Optional, Sequence

from config import GravityConfig
from kinematics import clamp_joints, inverse_kinematics


def _quintic_s(tau: float) -> float:
    """Quintic minimum-jerk S-curve blend in [0, 1] with zero vel/acc endpoints."""
    t = max(0.0, min(1.0, tau))
    return 10.0 * (t ** 3) - 15.0 * (t ** 4) + 6.0 * (t ** 5)


def _cosine_s(tau: float) -> float:
    """Cosine ease-in/ease-out blend in [0, 1]."""
    t = max(0.0, min(1.0, tau))
    return 0.5 * (1.0 - math.cos(math.pi * t))


def auto_level_wrist_deg(
    q2_deg: float,
    q3_deg: float,
    target_pitch_deg: float = -90.0,
) -> float:
    """Return J4 wrist angle (deg) that holds end-effector at target_pitch_deg."""
    q4 = target_pitch_deg - (q2_deg + q3_deg)
    return ((q4 + 180.0) % 360.0) - 180.0


def plan_joint_trajectory(
    start_deg: Sequence[float],
    target_deg: Sequence[float],
    duration_s: float,
    rate_hz: float = 50.0,
    profile: str = "scurve",
    max_speed_deg_s: Optional[float] = None,
    max_accel_deg_s2: Optional[Sequence[Optional[float]]] = None,
    cfg: Optional[GravityConfig] = None,
) -> List[List[float]]:
    """Generate joint-space waypoints at rate_hz from start_deg to target_deg.

    Automatically extends duration_s if peak angular velocity would exceed
    max_speed_deg_s or peak angular acceleration would exceed max_accel_deg_s2.
    """
    if len(start_deg) != 4 or len(target_deg) != 4:
        raise ValueError("Joint vectors must have length 4")
    if rate_hz <= 0.0:
        raise ValueError("rate_hz must be positive")
    if profile not in ("scurve", "cosine"):
        raise ValueError(f"Unsupported trajectory profile: {profile!r}")

    start = list(float(x) for x in start_deg)
    target = clamp_joints(target_deg, cfg.joints) if cfg else list(float(x) for x in target_deg)
    deltas = [target[i] - start[i] for i in range(4)]
    max_delta = max(abs(d) for d in deltas)

    eff_duration = max(1.0 / rate_hz, float(duration_s))
    if max_speed_deg_s and max_speed_deg_s > 0 and max_delta > 1e-6:
        # Peak slope of quintic s(tau) is 1.875; cosine is pi/2 = 1.571
        peak_factor = 1.875 if profile == "scurve" else (math.pi / 2.0)
        min_duration = (peak_factor * max_delta) / max_speed_deg_s
        eff_duration = max(eff_duration, min_duration)

    if max_accel_deg_s2 is not None:
        # Peak second derivative of quintic s(tau) is 10/sqrt(3) ≈ 5.7735; cosine is pi^2/2 ≈ 4.9348
        accel_factor = (10.0 / math.sqrt(3.0)) if profile == "scurve" else (0.5 * math.pi ** 2)
        for i, limit in enumerate(max_accel_deg_s2):
            if limit and limit > 0 and abs(deltas[i]) > 1e-6:
                min_accel_dur = math.sqrt((accel_factor * abs(deltas[i])) / float(limit))
                eff_duration = max(eff_duration, min_accel_dur)

    steps = max(1, int(round(eff_duration * rate_hz)))
    blend = _quintic_s if profile == "scurve" else _cosine_s

    waypoints: List[List[float]] = []
    for k in range(1, steps + 1):
        s = blend(k / float(steps))
        q = [start[i] + s * deltas[i] for i in range(4)]
        if cfg:
            q = clamp_joints(q, cfg.joints)
        waypoints.append(q)
    return waypoints


def plan_cartesian_trajectory(
    start_xyz_mm: Sequence[float],
    target_xyz_mm: Sequence[float],
    tool_pitch_deg: float,
    duration_s: float,
    cfg: GravityConfig,
    prefer_yaw_deg: Optional[float] = None,
) -> List[List[float]]:
    """Interpolate a straight-line Cartesian path using IK at each 50 Hz step."""
    rate_hz = cfg.task.control_rate_hz
    steps = max(1, int(round(max(0.05, duration_s) * rate_hz)))
    blend = _quintic_s if cfg.task.profile_type == "scurve" else _cosine_s

    waypoints: List[List[float]] = []
    last_yaw = prefer_yaw_deg
    for k in range(1, steps + 1):
        s = blend(k / float(steps))
        x = start_xyz_mm[0] + s * (target_xyz_mm[0] - start_xyz_mm[0])
        y = start_xyz_mm[1] + s * (target_xyz_mm[1] - start_xyz_mm[1])
        z = start_xyz_mm[2] + s * (target_xyz_mm[2] - start_xyz_mm[2])
        sol = inverse_kinematics(
            x, y, z,
            tool_pitch_deg=tool_pitch_deg,
            cfg=cfg,
            prefer_yaw_deg=last_yaw,
        )
        if not sol.reachable or sol.joints_deg is None:
            raise ValueError(
                f"Cartesian waypoint ({x:.1f}, {y:.1f}, {z:.1f}) mm unreachable: {sol.reason}"
            )
        last_yaw = sol.joints_deg[0]
        waypoints.append(sol.joints_deg)
    return waypoints
