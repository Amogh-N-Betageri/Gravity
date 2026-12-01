"""GRAVITY 4-DOF Robotic Arm configuration and calibration persistence.

Single source of truth matching Team 10's CAD model (SolidWorks / URDF),
BOM Variant A (Raspberry Pi 5 + PCA9685 + TCA9548A + INA219 + SER0066 +
KK-P40/25 electromagnet + LJ12A3-4-Z/BX via PC817), and System Composer
parameters.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

BASE_DIR = Path(__file__).resolve().parent
CALIBRATION_FILE = BASE_DIR / "calibration.json"
LOG_DIR = BASE_DIR / "logs"


@dataclass
class ArmGeometry:
    """Physical link dimensions in millimetres (CAD / URDF reference)."""

    d1_shoulder_height_mm: float = 81.52   # Base bottom to shoulder pivot (hs)
    a2_upper_arm_mm: float = 120.02        # Shoulder pivot to elbow pivot (L1)
    a3_forearm_mm: float = 131.09          # Elbow pivot to wrist pivot (L2)
    a4_tool_length_mm: float = 44.44       # Wrist pivot to electromagnet face (Lt)
    magnet_radius_mm: float = 20.0         # KK-P40/25 40 mm diameter -> 20 mm radius
    table_z_min_mm: float = 0.0            # Worktable plane safety floor
    box_wall_height_mm: float = 50.0       # Collection box wall height
    min_box_clearance_mm: float = 20.0     # Minimum clearance above box rim
    payload_max_g: float = 150.0


@dataclass
class JointConfig:
    """Limits, PCA9685 mapping, and calibration for one SER0066 joint."""

    name: str
    label: str
    pca_channel: int
    min_deg: float
    max_deg: float
    home_deg: float
    center_us: float = 1500.0
    min_us: float = 500.0
    max_us: float = 2500.0
    us_per_deg: float = 2000.0 / 360.0     # SER0066: 500-2500 us over 360 deg
    direction: int = 1                     # +1 or -1 to match physical horn mounting
    offset_deg: float = 0.0                # Horn mounting offset in degrees
    gear_ratio: float = 1.0                # Motor-to-joint gear ratio (e.g. 1.0 or 2.5)
    ina219_mux_channel: Optional[int] = None
    ina219_address: int = 0x40


@dataclass
class ElectronicsConfig:
    """Raspberry Pi 5 I2C, GPIO (BCM), PWM, and electrical safety limits."""

    # I2C bus on Raspberry Pi 5 (/dev/i2c-1)
    i2c_bus: int = 1
    i2c_freq_hz: int = 400_000

    # PCA9685 16-channel 12-bit PWM servo driver
    pca9685_address: int = 0x40
    pca9685_mux_channel: Optional[int] = None   # None = directly on I2C bus (default)
    pca9685_oscillator_hz: int = 25_000_000
    pwm_freq_hz: float = 50.0                   # 20 ms period
    pwm_counts: int = 4096

    # TCA9548A 8-channel I2C multiplexers (primary 0x70, secondary 0x71 if >8 channels)
    tca9548a_addresses: Tuple[int, ...] = (0x70, 0x71)
    use_i2c_mux: bool = True

    # Electromagnet rail INA219 channel
    magnet_ina219_address: int = 0x41
    magnet_ina219_mux_channel: Optional[int] = 4

    # Raspberry Pi 5 BCM GPIO pins (change to match your wiring header)
    magnet_relay_pin: int = 17                  # Output -> 5V relay module IN
    magnet_relay_active_high: bool = True
    pick_sensor_pin: int = 27                   # Input <- PC817 isolator <- Pick LJ12A3
    place_sensor_pin: int = 22                  # Input <- PC817 isolator <- Box sensor (optional)
    has_place_sensor: bool = False              # Enable if 2nd LJ12A3/optical sensor is wired at box
    proximity_active_low: bool = True           # LJ12A3-4-Z/BX is NPN NO (pulls low when metal present)
    estop_pin: int = 23                         # Input <- LA38-11ZS NC contact (low/open = E-STOP)
    estop_active_low: bool = True
    use_hardware_estop_pin: bool = False        # Set True once physical E-stop sense wire is connected

    # Electrical safety & sensing thresholds (from Math Modelling & Datasheet)
    servo_voltage_v: float = 7.4
    servo_max_speed_deg_s: float = 397.0        # SER0066 @ 7.4V: 0.151 s / 60 deg
    servo_stall_current_a: float = 3.5
    servo_overcurrent_trip_a: float = 3.1       # Trip before INA219 3.2A full-scale / 4s lock
    magnet_voltage_v: float = 12.0
    magnet_nominal_current_a: float = 0.34      # KK-P40/25 nominal coil draw
    magnet_min_current_a: float = 0.15          # Minimum current confirming coil energized
    magnet_off_max_current_a: float = 0.05      # Threshold confirming coil de-energized
    magnet_max_duty_temp_c: float = 60.0        # NFR15 limit
    ina219_shunt_ohms: float = 0.1


@dataclass
class TaskStations:
    """Fixed workspace coordinates (mm) and FSM timing parameters."""

    # Default stations matching Mathematical Modelling (r = 130 mm, +-45 deg)
    # Alternative Gazebo/System Composer preset: (-160, -60, 20) -> (-160, 60, 20)
    home_joints_deg: List[float] = field(default_factory=lambda: [0.0, 145.0, -145.0, -90.0])
    pick_xyz_mm: List[float] = field(default_factory=lambda: [91.92, -91.92, 10.0])
    place_xyz_mm: List[float] = field(default_factory=lambda: [91.92, 91.92, 80.0])
    carry_z_mm: float = 130.0                   # >= 70 mm above box wall + tallest 60 mm part
    approach_offset_z_mm: float = 45.0          # Hover offset before vertical descent
    tool_pitch_deg: float = -90.0               # Straight downward (-Z)
    sensor_safe_hover_mm: float = 7.0           # MM §6.3: magnet body >= 7 mm above plate before detect
    lift_verify_mm: float = 50.0                # FR4 >= 50 mm lift clear (also > 4.3 mm sensor release)

    # Motion & cycle timings (seconds)
    control_rate_hz: float = 50.0               # 20 ms loop
    profile_type: str = "scurve"                # "scurve" (quintic) or "cosine"
    move_duration_s: float = 1.4
    transit_duration_s: float = 2.0
    j1_max_accel_deg_s2: Optional[float] = 114.6  # 2.0 rad/s^2 cap keeps J1 inertial torque < base friction
    settling_dwell_s: float = 0.25              # 250 ms post-transit dwell to damp backlash chatter
    magnet_engage_settle_s: float = 0.35        # Flux buildup settle
    magnet_release_settle_s: float = 0.30       # Flyback decay (< 50 ms) + drop settle
    max_pick_retries: int = 3                   # FR14: up to 3 retries then FAULT
    wait_part_poll_s: float = 0.10
    j2_grip_delta_current_a: float = 0.14       # Calibrated 150 g hover-current delta threshold (FR3)
    use_j2_load_verify: bool = False            # Enable after empirical calibration on heavy parts
    twin_residual_alarm_mm: float = 5.0         # FR25 / NFR9 threshold
    twin_angle_alarm_deg: float = 3.0

    # Optional Gazebo UDP mirror (matches MSD New/gazebo_laptop_files/bridge_dashboard.py)
    gazebo_udp_enabled: bool = False
    gazebo_udp_host: str = "127.0.0.1"
    gazebo_udp_port: int = 15001


@dataclass
class GravityConfig:
    """Top-level configuration container for the GRAVITY 4-DOF robotic arm."""

    geometry: ArmGeometry = field(default_factory=ArmGeometry)
    electronics: ElectronicsConfig = field(default_factory=ElectronicsConfig)
    task: TaskStations = field(default_factory=TaskStations)
    joints: List[JointConfig] = field(default_factory=lambda: [
        JointConfig(
            name="joint1",
            label="J1 Base Yaw",
            pca_channel=0,
            min_deg=-180.0,
            max_deg=180.0,
            home_deg=0.0,
            ina219_mux_channel=0,
            ina219_address=0x40,
        ),
        JointConfig(
            name="joint2",
            label="J2 Shoulder Pitch",
            pca_channel=1,
            min_deg=-30.0,
            max_deg=180.0,
            home_deg=145.0,
            ina219_mux_channel=1,
            ina219_address=0x40,
        ),
        JointConfig(
            name="joint3",
            label="J3 Elbow Pitch",
            pca_channel=2,
            min_deg=-166.0,
            max_deg=90.0,
            home_deg=-145.0,
            ina219_mux_channel=2,
            ina219_address=0x40,
        ),
        JointConfig(
            name="joint4",
            label="J4 Wrist Pitch",
            pca_channel=3,
            min_deg=-180.0,
            max_deg=180.0,
            home_deg=-90.0,
            ina219_mux_channel=3,
            ina219_address=0x40,
        ),
    ])

    def to_dict(self) -> Dict:
        return asdict(self)

    def save_calibration(self, path: Path = CALIBRATION_FILE) -> Path:
        """Persist taught coordinates and servo calibration offsets across power cycles (FR12/FR18)."""
        payload = {
            "task": {
                "home_joints_deg": self.task.home_joints_deg,
                "pick_xyz_mm": self.task.pick_xyz_mm,
                "place_xyz_mm": self.task.place_xyz_mm,
                "carry_z_mm": self.task.carry_z_mm,
                "tool_pitch_deg": self.task.tool_pitch_deg,
            },
            "joints": [
                {
                    "name": j.name,
                    "center_us": j.center_us,
                    "direction": j.direction,
                    "offset_deg": j.offset_deg,
                    "gear_ratio": j.gear_ratio,
                }
                for j in self.joints
            ],
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        return path

    def load_calibration(self, path: Path = CALIBRATION_FILE) -> bool:
        """Load saved calibration/teach points if present."""
        if not path.is_file():
            return False
        data = json.loads(path.read_text(encoding="utf-8"))
        task_data = data.get("task", {})
        for key in ("home_joints_deg", "pick_xyz_mm", "place_xyz_mm", "carry_z_mm", "tool_pitch_deg"):
            if key in task_data:
                setattr(self.task, key, task_data[key])
        joint_map = {j["name"]: j for j in data.get("joints", []) if "name" in j}
        for j in self.joints:
            if j.name in joint_map:
                cal = joint_map[j.name]
                for key in ("center_us", "direction", "offset_deg", "gear_ratio"):
                    if key in cal:
                        setattr(j, key, cal[key])
        return True


def load_config(calibration_path: Path = CALIBRATION_FILE) -> GravityConfig:
    """Return GravityConfig overlaid with any saved calibration.json."""
    cfg = GravityConfig()
    cfg.load_calibration(calibration_path)
    return cfg
