"""Forward & inverse kinematics, workspace checks, and servo pulse mapping for GRAVITY."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from config import ArmGeometry, ElectronicsConfig, GravityConfig, JointConfig


@dataclass
class PoseSolution:
    """Result of an inverse-kinematics calculation."""

    reachable: bool
    joints_deg: Optional[List[float]]
    reason: str
    wrist_distance_mm: float
    cartesian_mm: Tuple[float, float, float]
    tool_pitch_deg: float


def forward_kinematics(
    joints_deg: Sequence[float],
    geom: ArmGeometry,
) -> Tuple[float, float, float, float, List[Tuple[float, float, float]]]:
    """Compute TCP (x, y, z) in mm, tool pitch (deg), and 3D joint positions.

    Convention matches `robot_arm.urdf` / `gazebo_arm_app.py`:
      - q1 (deg): base yaw about +Z (0 deg points along +X)
      - q2 (deg): shoulder pitch (0 deg horizontal +X, +90 deg straight up +Z)
      - q3 (deg): elbow pitch relative to link1 (-90 deg bends downward)
      - q4 (deg): wrist pitch relative to link2 (q2 + q3 + q4 = -90 deg points straight down)
    """
    if len(joints_deg) != 4:
        raise ValueError(f"Expected 4 joint angles, got {len(joints_deg)}")

    q1, q2, q3, q4 = [math.radians(a) for a in joints_deg]
    d1 = geom.d1_shoulder_height_mm
    a2 = geom.a2_upper_arm_mm
    a3 = geom.a3_forearm_mm
    a4 = geom.a4_tool_length_mm

    c1, s1 = math.cos(q1), math.sin(q1)

    p_base = (0.0, 0.0, 0.0)
    p_shoulder = (0.0, 0.0, d1)

    r_elbow = a2 * math.cos(q2)
    z_elbow = d1 + a2 * math.sin(q2)
    p_elbow = (r_elbow * c1, r_elbow * s1, z_elbow)

    th23 = q2 + q3
    r_wrist = r_elbow + a3 * math.cos(th23)
    z_wrist = z_elbow + a3 * math.sin(th23)
    p_wrist = (r_wrist * c1, r_wrist * s1, z_wrist)

    th234 = th23 + q4
    r_tcp = r_wrist + a4 * math.cos(th234)
    z_tcp = z_wrist + a4 * math.sin(th234)
    p_tcp = (r_tcp * c1, r_tcp * s1, z_tcp)

    pitch_deg = math.degrees(th234)
    chain = [p_base, p_shoulder, p_elbow, p_wrist, p_tcp]
    return p_tcp[0], p_tcp[1], p_tcp[2], pitch_deg, chain


def inverse_kinematics(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    tool_pitch_deg: float = -90.0,
    cfg: Optional[GravityConfig] = None,
    elbow_up: bool = True,
    prefer_yaw_deg: Optional[float] = None,
) -> PoseSolution:
    """Analytical 4-DOF inverse kinematics with joint-limit and table-floor checks."""
    if cfg is None:
        cfg = GravityConfig()
    geom = cfg.geometry

    if z_mm < geom.table_z_min_mm - 1e-6:
        return PoseSolution(
            reachable=False,
            joints_deg=None,
            reason=f"Target Z={z_mm:.1f} mm is below table safety floor ({geom.table_z_min_mm:.1f} mm).",
            wrist_distance_mm=0.0,
            cartesian_mm=(x_mm, y_mm, z_mm),
            tool_pitch_deg=tool_pitch_deg,
        )

    on_z_axis = abs(x_mm) <= 1e-6 and abs(y_mm) <= 1e-6
    if on_z_axis:
        if prefer_yaw_deg is not None:
            clamped_yaw = max(
                cfg.joints[0].min_deg, min(cfg.joints[0].max_deg, float(prefer_yaw_deg))
            )
            q1_rad = math.radians(clamped_yaw)
        else:
            q1_rad = 0.0
    else:
        q1_rad = math.atan2(y_mm, x_mm)
        if prefer_yaw_deg is not None:
            # Keep yaw continuous if near +-180 wrap when within limits
            alt_rad = q1_rad + (2 * math.pi if q1_rad < 0 else -2 * math.pi)
            if abs(math.degrees(alt_rad) - prefer_yaw_deg) < abs(math.degrees(q1_rad) - prefer_yaw_deg):
                if cfg.joints[0].min_deg <= math.degrees(alt_rad) <= cfg.joints[0].max_deg:
                    q1_rad = alt_rad

    phi = math.radians(tool_pitch_deg)
    r_tcp = math.hypot(x_mm, y_mm)
    r_wrist = r_tcp - geom.a4_tool_length_mm * math.cos(phi)
    z_wrist = z_mm - geom.d1_shoulder_height_mm - geom.a4_tool_length_mm * math.sin(phi)

    d_sq = r_wrist * r_wrist + z_wrist * z_wrist
    d = math.sqrt(d_sq)
    a2 = geom.a2_upper_arm_mm
    a3 = geom.a3_forearm_mm

    if d < 1e-6:
        return PoseSolution(
            reachable=False,
            joints_deg=None,
            reason="Target places wrist center on shoulder axis (singularity).",
            wrist_distance_mm=d,
            cartesian_mm=(x_mm, y_mm, z_mm),
            tool_pitch_deg=tool_pitch_deg,
        )

    cos_q3 = (d_sq - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)
    if cos_q3 > 1.0 + 1e-6 or cos_q3 < -1.0 - 1e-6:
        max_reach = a2 + a3
        min_reach = abs(a2 - a3)
        return PoseSolution(
            reachable=False,
            joints_deg=None,
            reason=(
                f"Target outside physical workspace: wrist distance {d:.1f} mm "
                f"not in [{min_reach:.1f}, {max_reach:.1f}] mm."
            ),
            wrist_distance_mm=d,
            cartesian_mm=(x_mm, y_mm, z_mm),
            tool_pitch_deg=tool_pitch_deg,
        )

    cos_q3 = max(-1.0, min(1.0, cos_q3))
    sin_q3 = -math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3)) if elbow_up else math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3))
    q3_rad = math.atan2(sin_q3, cos_q3)
    q2_rad = math.atan2(z_wrist, r_wrist) - math.atan2(a3 * math.sin(q3_rad), a2 + a3 * math.cos(q3_rad))
    q4_rad = phi - (q2_rad + q3_rad)

    joints = [
        math.degrees(q1_rad),
        math.degrees(q2_rad),
        math.degrees(q3_rad),
        math.degrees(q4_rad),
    ]
    # Normalize q4 into [-180, 180]
    joints[3] = ((joints[3] + 180.0) % 360.0) - 180.0

    ok, msg = check_joint_limits(joints, cfg.joints)
    if not ok:
        return PoseSolution(
            reachable=False,
            joints_deg=joints,
            reason=msg,
            wrist_distance_mm=d,
            cartesian_mm=(x_mm, y_mm, z_mm),
            tool_pitch_deg=tool_pitch_deg,
        )

    return PoseSolution(
        reachable=True,
        joints_deg=joints,
        reason="OK",
        wrist_distance_mm=d,
        cartesian_mm=(x_mm, y_mm, z_mm),
        tool_pitch_deg=tool_pitch_deg,
    )


def check_joint_limits(joints_deg: Sequence[float], joint_cfgs: Sequence[JointConfig]) -> Tuple[bool, str]:
    """Validate all 4 joint angles against configured mechanical bounds."""
    for angle, jc in zip(joints_deg, joint_cfgs):
        if angle < jc.min_deg - 1e-3 or angle > jc.max_deg + 1e-3:
            return False, (
                f"{jc.label} angle {angle:.2f} deg outside limits "
                f"[{jc.min_deg:.1f}, {jc.max_deg:.1f}] deg."
            )
    return True, "OK"


def clamp_joints(joints_deg: Sequence[float], joint_cfgs: Sequence[JointConfig]) -> List[float]:
    """Clamp joint angles into mechanical bounds."""
    return [max(jc.min_deg, min(jc.max_deg, float(a))) for a, jc in zip(joints_deg, joint_cfgs)]


def joint_deg_to_pulse_us(angle_deg: float, jc: JointConfig) -> float:
    """Convert a joint angle (deg) to SER0066 PWM pulse width (us)."""
    clamped = max(jc.min_deg, min(jc.max_deg, float(angle_deg)))
    servo_deg = jc.direction * (clamped - jc.offset_deg) * jc.gear_ratio
    pulse = jc.center_us + servo_deg * jc.us_per_deg
    return max(jc.min_us, min(jc.max_us, pulse))


def pulse_us_to_pca9685_counts(pulse_us: float, elec: ElectronicsConfig) -> int:
    """Convert PWM pulse width (us) to 12-bit PCA9685 off-count [0..4095]."""
    period_us = 1_000_000.0 / elec.pwm_freq_hz
    counts = round((pulse_us / period_us) * elec.pwm_counts)
    return max(0, min(elec.pwm_counts - 1, int(counts)))


def pca9685_counts_to_joint_deg(counts: int, jc: JointConfig, elec: ElectronicsConfig) -> float:
    """Invert 12-bit PCA9685 count back to realized joint angle (including quantization)."""
    period_us = 1_000_000.0 / elec.pwm_freq_hz
    pulse_us = (counts / float(elec.pwm_counts)) * period_us
    servo_deg = (pulse_us - jc.center_us) / jc.us_per_deg
    return (servo_deg / (jc.direction * jc.gear_ratio)) + jc.offset_deg


def tcp_error_mm(
    cmd_joints_deg: Sequence[float],
    act_joints_deg: Sequence[float],
    geom: ArmGeometry,
) -> float:
    """Euclidean Cartesian discrepancy (mm) between commanded and actual TCP."""
    x1, y1, z1, _, _ = forward_kinematics(cmd_joints_deg, geom)
    x2, y2, z2, _, _ = forward_kinematics(act_joints_deg, geom)
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2 + (z1 - z2) ** 2)
