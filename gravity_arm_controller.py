"""GRAVITY 4-DOF Robotic Arm 50 Hz Controller, 10-State FSM, Safety Monitor & CSV Logger."""

from __future__ import annotations

import argparse
import collections
import csv
import enum
import math
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Deque, Dict, List, Optional, Sequence

from config import LOG_DIR, GravityConfig, load_config
from hardware_interface import (
    HardwareBackend,
    SensorTelemetry,
    SimulatedHardwareBackend,
    create_backend,
)
from kinematics import (
    clamp_joints,
    forward_kinematics,
    inverse_kinematics,
    tcp_error_mm,
)
from trajectory import auto_level_wrist_deg, plan_cartesian_trajectory, plan_joint_trajectory


class ArmState(str, enum.Enum):
    HOME = "HOME"
    WAIT_PART = "WAIT_PART"
    APPROACH_PICK = "APPROACH_PICK"
    DESCEND_PICK = "DESCEND_PICK"
    MAGNET_ON = "MAGNET_ON"
    LIFT_AND_VERIFY = "LIFT_AND_VERIFY"
    TRANSIT = "TRANSIT"
    LOWER_PLACE = "LOWER_PLACE"
    MAGNET_OFF = "MAGNET_OFF"
    RETURN_HOME = "RETURN_HOME"
    MANUAL = "MANUAL"
    PAUSED = "PAUSED"
    FAULT = "FAULT"
    ESTOP = "ESTOP"


@dataclass
class CycleRecord:
    """Summary of one autonomous pick-and-place cycle (FR16 / FR24)."""

    cycle_index: int
    started_at: str
    duration_s: float
    outcome: str                     # "SUCCESS", "RETRY_SUCCESS", "FAILED", "ABORTED"
    retries: int
    pick_xyz_mm: List[float]
    place_xyz_mm: List[float]
    peak_servo_current_a: float
    peak_magnet_current_a: float
    max_twin_residual_mm: float
    j2_hover_current_a: float = 0.0
    samples: List[Dict] = field(default_factory=list)


class GravityArmController:
    """Coordinates 50 Hz motion execution, 10-state pick-and-place FSM, and telemetry."""

    def __init__(
        self,
        cfg: Optional[GravityConfig] = None,
        simulate: bool = True,
        backend: Optional[HardwareBackend] = None,
    ):
        self.cfg = cfg if cfg is not None else load_config()
        self.simulate = simulate
        self.backend = backend if backend is not None else create_backend(self.cfg, simulate=simulate)

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._cycle_thread: Optional[threading.Thread] = None
        self._monitor_thread: Optional[threading.Thread] = None

        self.state: ArmState = ArmState.HOME
        self.status_message: str = "Ready at Home pose"
        self.fault_reason: Optional[str] = None
        self.auto_level_wrist: bool = True

        self.cmd_joints_deg: List[float] = list(self.cfg.task.home_joints_deg)
        self.last_telemetry: SensorTelemetry = self.backend.read_telemetry()

        # Cycle tracking & alarms
        self.cycles_completed: int = 0
        self.cycles_failed: int = 0
        self.target_cycles: int = 0
        self.current_cycle_num: int = 0
        self.current_retries: int = 0
        self.discrepancy_flag: bool = False
        self.last_residual_mm: float = 0.0

        self.telemetry_history: Deque[Dict] = collections.deque(maxlen=300)
        self.cycle_records: Deque[CycleRecord] = collections.deque(maxlen=100)
        self.event_log: Deque[Dict] = collections.deque(maxlen=150)

        LOG_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path: Path = LOG_DIR / f"gravity_telemetry_{stamp}.csv"
        self._csv_initialized = False

        # Send initial safe home pose
        self.backend.set_magnet(False)
        self.backend.set_joints_deg(self.cmd_joints_deg)
        self._log_event("INFO", f"Controller initialized ({self.backend.mode_name} mode)")

        self._monitor_thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self._monitor_thread.start()

    # ------------------------------------------------------------------
    # Event & CSV Logging
    # ------------------------------------------------------------------
    def _log_event(self, level: str, msg: str) -> None:
        with self._lock:
            self.event_log.appendleft({
                "time": datetime.now().strftime("%H:%M:%S"),
                "level": level,
                "state": self.state.value,
                "message": msg,
            })

    def _append_csv_row(self, row: Dict) -> None:
        write_header = not self._csv_initialized or not self.csv_path.exists()
        with self.csv_path.open("a", newline="", encoding="utf-8") as fp:
            writer = csv.DictWriter(fp, fieldnames=list(row.keys()))
            if write_header:
                writer.writeheader()
                self._csv_initialized = True
            writer.writerow(row)

    # ------------------------------------------------------------------
    # State Helpers & Background 25 Hz Safety Watchdog
    # ------------------------------------------------------------------
    def _set_state_locked(self, new_state: ArmState) -> bool:
        """Transition state only if not latched in ESTOP or FAULT."""
        if self.state in (ArmState.ESTOP, ArmState.FAULT):
            return False
        self.state = new_state
        return True

    def _set_state(self, new_state: ArmState) -> bool:
        with self._lock:
            return self._set_state_locked(new_state)

    def _latch_fault_locked(self, reason: str, cut_magnet: bool = True) -> None:
        """Latch FAULT without ever downgrading an active ESTOP."""
        if self.state == ArmState.ESTOP:
            return
        if cut_magnet:
            self.backend.set_magnet(False)
        if self.state != ArmState.FAULT:
            self.state = ArmState.FAULT
            self.fault_reason = reason
            self.status_message = reason
            self._log_event("ERROR", reason)

    def _is_aborted_or_faulted(self) -> bool:
        with self._lock:
            return self._stop_event.is_set() or self.state in (ArmState.ESTOP, ArmState.FAULT)

    def _interruptible_sleep(self, duration_s: float, poll_dt: float = 0.01) -> bool:
        """Sleep while honoring Pause, Stop, FAULT, and ESTOP immediately."""
        deadline = time.monotonic() + max(0.0, duration_s)
        while True:
            if not self._wait_if_paused() or self._is_aborted_or_faulted():
                return False
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return True
            time.sleep(min(poll_dt, remaining))

    def _monitor_loop(self) -> None:
        period = 0.04
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                tel = self.backend.read_telemetry()
                with self._lock:
                    self.last_telemetry = tel
                    residual = tcp_error_mm(self.cmd_joints_deg, tel.actual_joints_deg, self.cfg.geometry)
                    self.last_residual_mm = round(residual, 2)
                    max_ang_err = max(
                        abs(self.cmd_joints_deg[i] - tel.actual_joints_deg[i]) for i in range(4)
                    )
                    self.discrepancy_flag = (
                        residual > self.cfg.task.twin_residual_alarm_mm
                        or max_ang_err > self.cfg.task.twin_angle_alarm_deg
                    )

                    if tel.hardware_estop_tripped and self.state != ArmState.ESTOP:
                        self._trigger_estop_locked("Hardware E-Stop tripped")

                    peak_i = max(tel.servo_currents_a) if tel.servo_currents_a else 0.0
                    if peak_i > self.cfg.electronics.servo_overcurrent_trip_a:
                        self._latch_fault_locked(
                            f"Servo overcurrent ({peak_i:.2f} A > "
                            f"{self.cfg.electronics.servo_overcurrent_trip_a:.2f} A)"
                        )

                    cmd_xyz = forward_kinematics(self.cmd_joints_deg, self.cfg.geometry)[:3]
                    act_xyz = forward_kinematics(tel.actual_joints_deg, self.cfg.geometry)[:3]
                    self.telemetry_history.append({
                        "t": round(tel.timestamp, 3),
                        "state": self.state.value,
                        "cmd_deg": [round(a, 2) for a in self.cmd_joints_deg],
                        "act_deg": [round(a, 2) for a in tel.actual_joints_deg],
                        "cmd_xyz": [round(v, 1) for v in cmd_xyz],
                        "act_xyz": [round(v, 1) for v in act_xyz],
                        "currents_a": tel.servo_currents_a,
                        "mag_a": tel.magnet_current_a,
                        "mag_on": tel.magnet_on,
                        "pick_det": tel.pick_sensor_detected,
                        "place_det": tel.place_sensor_detected,
                        "residual_mm": self.last_residual_mm,
                        "discrepancy": self.discrepancy_flag,
                    })
            except Exception as exc:
                self._log_event("WARN", f"Telemetry poll warning: {exc}")

            next_tick += period
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()

    # ------------------------------------------------------------------
    # Safety & State Control
    # ------------------------------------------------------------------
    def _trigger_estop_locked(self, reason: str) -> None:
        self.backend.emergency_cutoff()
        self.state = ArmState.ESTOP
        self.fault_reason = reason
        self.status_message = f"E-STOP: {reason}"
        self._pause_event.clear()
        self.last_telemetry = self.backend.read_telemetry()
        self._log_event("CRITICAL", self.status_message)

    def emergency_stop(self, reason: str = "Operator Emergency Stop") -> None:
        """Immediately halt all servos and de-energize electromagnet (FR15 <= 0.5 s)."""
        with self._lock:
            self._trigger_estop_locked(reason)

    def reset_fault(self) -> None:
        """Clear ESTOP or FAULT state and return controller to safe HOME."""
        with self._lock:
            if isinstance(self.backend, SimulatedHardwareBackend):
                self.backend.clear_estop()
                self.backend.inject_stall_joint = None
            self.fault_reason = None
            self._pause_event.clear()
            self.backend.set_magnet(False)
            self.state = ArmState.HOME
            self.status_message = "Fault cleared — ready"
            self.last_telemetry = self.backend.read_telemetry()
            self._log_event("INFO", "Fault / E-Stop reset by operator")

    def pause(self) -> None:
        with self._lock:
            if self.is_cycle_running():
                self._pause_event.set()
                self.state = ArmState.PAUSED
                self.status_message = "Paused by operator"
                self._log_event("WARN", "Cycle paused")

    def resume(self) -> None:
        with self._lock:
            if self.state == ArmState.PAUSED:
                self._pause_event.clear()
                self.status_message = "Resuming cycle"
                self._log_event("INFO", "Cycle resumed")

    def is_cycle_running(self) -> bool:
        return self._cycle_thread is not None and self._cycle_thread.is_alive()

    def _wait_if_paused(self) -> bool:
        """Return False if aborted/E-stopped while waiting."""
        while self._pause_event.is_set():
            if self._stop_event.is_set() or self.state in (ArmState.ESTOP, ArmState.FAULT):
                return False
            time.sleep(0.05)
        return self.state not in (ArmState.ESTOP, ArmState.FAULT) and not self._stop_event.is_set()

    # ------------------------------------------------------------------
    # Direct Motion & Manual Control (FR11, FR12, FR17)
    # ------------------------------------------------------------------
    def _execute_waypoints(self, waypoints: Sequence[Sequence[float]], state_tag: ArmState) -> bool:
        dt = 1.0 / self.cfg.task.control_rate_hz
        if not self._set_state(state_tag):
            return False

        next_tick = time.monotonic()
        for q in waypoints:
            if not self._wait_if_paused():
                return False
            with self._lock:
                if self.state in (ArmState.ESTOP, ArmState.FAULT):
                    return False
                self.cmd_joints_deg = clamp_joints(q, self.cfg.joints)
                self.backend.set_joints_deg(self.cmd_joints_deg)
            next_tick += dt
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()
        return True

    def move_joints_direct(self, joints_deg: Sequence[float], smooth: bool = False, duration_s: float = 0.8) -> List[float]:
        """Command 4 joint angles immediately or smoothly (for sliders / manual jog)."""
        with self._lock:
            if self.state in (ArmState.ESTOP, ArmState.FAULT):
                raise RuntimeError(f"Cannot move while in {self.state.value} state. Reset fault first.")
            target = clamp_joints(joints_deg, self.cfg.joints)
            if self.auto_level_wrist and abs(target[3] - self.cmd_joints_deg[3]) < 1e-3:
                target[3] = auto_level_wrist_deg(target[1], target[2], self.cfg.task.tool_pitch_deg)
                target = clamp_joints(target, self.cfg.joints)

        if not smooth:
            with self._lock:
                self.state = ArmState.MANUAL
                self.cmd_joints_deg = target
                self.backend.set_joints_deg(target)
                self.status_message = f"Manual pose {[round(a, 1) for a in target]}"
            return target

        waypoints = plan_joint_trajectory(
            self.cmd_joints_deg,
            target,
            duration_s=duration_s,
            rate_hz=self.cfg.task.control_rate_hz,
            profile=self.cfg.task.profile_type,
            max_speed_deg_s=self.cfg.electronics.servo_max_speed_deg_s,
            cfg=self.cfg,
        )
        self._execute_waypoints(waypoints, ArmState.MANUAL)
        return self.cmd_joints_deg

    def move_cartesian(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        pitch_deg: Optional[float] = None,
        duration_s: float = 1.4,
        linear: bool = False,
    ) -> List[float]:
        """Solve IK for (x, y, z, pitch) and move smoothly."""
        with self._lock:
            if self.state in (ArmState.ESTOP, ArmState.FAULT):
                raise RuntimeError(f"Cannot move while in {self.state.value} state.")
            pitch = self.cfg.task.tool_pitch_deg if pitch_deg is None else float(pitch_deg)
            cur_q = list(self.cmd_joints_deg)

        sol = inverse_kinematics(
            x_mm, y_mm, z_mm,
            tool_pitch_deg=pitch,
            cfg=self.cfg,
            prefer_yaw_deg=cur_q[0],
        )
        if not sol.reachable or sol.joints_deg is None:
            raise ValueError(sol.reason)

        if linear:
            cur_xyz = forward_kinematics(cur_q, self.cfg.geometry)[:3]
            waypoints = plan_cartesian_trajectory(
                cur_xyz, [x_mm, y_mm, z_mm], pitch, duration_s, self.cfg, prefer_yaw_deg=cur_q[0]
            )
        else:
            waypoints = plan_joint_trajectory(
                cur_q,
                sol.joints_deg,
                duration_s=duration_s,
                rate_hz=self.cfg.task.control_rate_hz,
                profile=self.cfg.task.profile_type,
                max_speed_deg_s=self.cfg.electronics.servo_max_speed_deg_s,
                max_accel_deg_s2=[self.cfg.task.j1_max_accel_deg_s2, None, None, None],
                cfg=self.cfg,
            )
        self._execute_waypoints(waypoints, ArmState.MANUAL)
        with self._lock:
            self.status_message = f"Reached ({x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}) mm"
        return self.cmd_joints_deg

    def move_home(self, duration_s: float = 1.4) -> bool:
        """Smoothly return to configured Home pose with magnet OFF (FR9)."""
        self.set_magnet(False)
        waypoints = plan_joint_trajectory(
            self.cmd_joints_deg,
            self.cfg.task.home_joints_deg,
            duration_s=duration_s,
            rate_hz=self.cfg.task.control_rate_hz,
            profile=self.cfg.task.profile_type,
            max_speed_deg_s=self.cfg.electronics.servo_max_speed_deg_s,
            max_accel_deg_s2=[self.cfg.task.j1_max_accel_deg_s2, None, None, None],
            cfg=self.cfg,
        )
        ok = self._execute_waypoints(waypoints, ArmState.RETURN_HOME)
        if ok:
            with self._lock:
                self.state = ArmState.HOME
                self.status_message = "At Home pose"
        return ok

    def set_magnet(self, enabled: bool) -> None:
        with self._lock:
            if enabled and self.state in (ArmState.ESTOP, ArmState.FAULT):
                raise RuntimeError("Cannot energize magnet during ESTOP/FAULT")
            self.backend.set_magnet(enabled)
            self.last_telemetry = self.backend.read_telemetry()
            self._log_event("INFO", f"Electromagnet {'ON' if enabled else 'OFF'}")

    def teach_save_station(self, station_name: str) -> Dict:
        """Save current arm pose as home / pick / place coordinate in calibration.json (FR12)."""
        with self._lock:
            x, y, z, pitch, _ = forward_kinematics(self.cmd_joints_deg, self.cfg.geometry)
            if station_name == "home":
                self.cfg.task.home_joints_deg = [round(a, 2) for a in self.cmd_joints_deg]
            elif station_name == "pick":
                self.cfg.task.pick_xyz_mm = [round(x, 2), round(y, 2), round(z, 2)]
                self.cfg.task.tool_pitch_deg = round(pitch, 2)
            elif station_name == "place":
                self.cfg.task.place_xyz_mm = [round(x, 2), round(y, 2), round(z, 2)]
            else:
                raise ValueError("station_name must be 'home', 'pick', or 'place'")
            saved_path = self.cfg.save_calibration()
            self._log_event("INFO", f"Saved '{station_name}' station to {saved_path.name}")
            return {
                "station": station_name,
                "joints_deg": list(self.cmd_joints_deg),
                "xyz_mm": [round(x, 2), round(y, 2), round(z, 2)],
                "saved_file": str(saved_path),
            }

    # ------------------------------------------------------------------
    # Autonomous 10-State Pick-and-Place Cycle (FR1-FR19)
    # ------------------------------------------------------------------
    def start_cycles(self, num_cycles: int = 1, wait: bool = False) -> None:
        """Launch autonomous pick-and-place cycles in background or synchronously."""
        with self._lock:
            if self.is_cycle_running():
                raise RuntimeError("An autonomous cycle run is already active.")
            if self.state in (ArmState.ESTOP, ArmState.FAULT):
                raise RuntimeError(f"Clear {self.state.value} before starting cycles.")
            self.target_cycles = max(1, int(num_cycles))
            self.current_cycle_num = 0
            self._pause_event.clear()

        self._cycle_thread = threading.Thread(
            target=self._run_cycles_worker, args=(self.target_cycles,), daemon=True
        )
        self._cycle_thread.start()
        if wait:
            self._cycle_thread.join()

    def _run_cycles_worker(self, num_cycles: int) -> None:
        try:
            for c_idx in range(1, num_cycles + 1):
                if self._stop_event.is_set() or self.state in (ArmState.ESTOP, ArmState.FAULT):
                    break
                self.current_cycle_num = c_idx
                ok = self.execute_single_cycle(c_idx)
                if not ok:
                    break
        finally:
            if self.state not in (ArmState.ESTOP, ArmState.FAULT):
                with self._lock:
                    self.state = ArmState.HOME
                    self.status_message = f"Idle at Home ({self.cycles_completed} placed)"

    def _move_ik_phase(self, xyz_mm: Sequence[float], duration_s: float, state_tag: ArmState) -> bool:
        with self._lock:
            if self.state in (ArmState.ESTOP, ArmState.FAULT):
                return False
            cur_q = list(self.cmd_joints_deg)
        sol = inverse_kinematics(
            xyz_mm[0],
            xyz_mm[1],
            xyz_mm[2],
            tool_pitch_deg=self.cfg.task.tool_pitch_deg,
            cfg=self.cfg,
            prefer_yaw_deg=cur_q[0],
        )
        if not sol.reachable or sol.joints_deg is None:
            with self._lock:
                self._latch_fault_locked(f"{state_tag.value} IK error: {sol.reason}")
            return False

        wps = plan_joint_trajectory(
            cur_q,
            sol.joints_deg,
            duration_s=duration_s,
            rate_hz=self.cfg.task.control_rate_hz,
            profile=self.cfg.task.profile_type,
            max_speed_deg_s=self.cfg.electronics.servo_max_speed_deg_s,
            max_accel_deg_s2=[self.cfg.task.j1_max_accel_deg_s2, None, None, None],
            cfg=self.cfg,
        )
        return self._execute_waypoints(wps, state_tag)

    def execute_single_cycle(self, cycle_idx: int = 1) -> bool:
        """Run one complete 10-state pick-and-place cycle with up to 3 retries."""
        t_start = time.monotonic()
        started_str = datetime.now().strftime("%H:%M:%S")
        task = self.cfg.task
        elec = self.cfg.electronics
        pick_xyz = list(task.pick_xyz_mm)
        place_xyz = list(task.place_xyz_mm)

        # Ensure safe carry height clears box wall + tallest 60 mm part (FR5)
        min_carry = self.cfg.geometry.box_wall_height_mm + self.cfg.geometry.min_box_clearance_mm + 60.0
        carry_z = max(task.carry_z_mm, min_carry)
        above_pick = [pick_xyz[0], pick_xyz[1], max(pick_xyz[2] + task.approach_offset_z_mm, pick_xyz[2] + task.sensor_safe_hover_mm + 10.0)]
        above_place = [place_xyz[0], place_xyz[1], carry_z]

        samples: List[Dict] = []
        peak_servo_i = 0.0
        peak_mag_i = 0.0
        max_res_mm = 0.0
        j2_hover_i = 0.0

        def sample_now() -> SensorTelemetry:
            nonlocal peak_servo_i, peak_mag_i, max_res_mm
            tel = self.backend.read_telemetry()
            if tel.servo_currents_a:
                peak_servo_i = max(peak_servo_i, max(tel.servo_currents_a))
            peak_mag_i = max(peak_mag_i, tel.magnet_current_a)
            res = tcp_error_mm(self.cmd_joints_deg, tel.actual_joints_deg, self.cfg.geometry)
            max_res_mm = max(max_res_mm, res)
            samples.append({
                "t": round(time.monotonic() - t_start, 3),
                "state": self.state.value,
                "cmd": [round(a, 2) for a in self.cmd_joints_deg],
                "act": [round(a, 2) for a in tel.actual_joints_deg],
                "mag": tel.magnet_on,
                "mag_i": tel.magnet_current_a,
            })
            return tel

        # State 0 -> 1: WAIT_PART (poll LJ12A3 while arm is clear at Home / safe height >= 7 mm)
        with self._lock:
            if not self._set_state_locked(ArmState.WAIT_PART):
                return False
            self.current_retries = 0
            self.status_message = f"Cycle {cycle_idx}: waiting for ferrous part at pick zone"
        self._log_event("INFO", self.status_message)

        wait_deadline = time.monotonic() + getattr(task, "wait_part_timeout_s", 3.0)
        part_seen = False
        while time.monotonic() < wait_deadline:
            if not self._wait_if_paused() or self._is_aborted_or_faulted():
                return False
            tel = sample_now()
            if tel.pick_sensor_detected:
                part_seen = True
                break
            if not self._interruptible_sleep(task.wait_part_poll_s):
                return False

        if not part_seen:
            with self._lock:
                self.status_message = f"Cycle {cycle_idx}: no part detected at pick station within timeout"
            self._log_event("WARN", self.status_message)
            return False

        picked = False
        retries_used = 0
        total_attempts = task.max_pick_retries + 1
        for attempt in range(1, total_attempts + 1):
            if not self._wait_if_paused() or self._is_aborted_or_faulted():
                return False

            retries_used = attempt - 1
            with self._lock:
                self.current_retries = retries_used
                self.status_message = f"Cycle {cycle_idx}: approaching pick (attempt {attempt})"
            if not self._move_ik_phase(above_pick, task.move_duration_s * 0.65, ArmState.APPROACH_PICK):
                return False
            if task.settling_dwell_s > 0.0 and not self._interruptible_sleep(task.settling_dwell_s):
                return False
            tel_approach = sample_now()
            j2_approach_i = tel_approach.servo_currents_a[1] if len(tel_approach.servo_currents_a) > 1 else 0.0

            if not self._move_ik_phase(pick_xyz, task.move_duration_s * 0.65, ArmState.DESCEND_PICK):
                return False
            sample_now()

            # State 3: MAGNET_ON + settle
            if not self._set_state(ArmState.MAGNET_ON):
                return False
            with self._lock:
                self.status_message = f"Cycle {cycle_idx}: magnet ON ({task.magnet_engage_settle_s:.2f}s)"
            self.set_magnet(True)
            if not self._interruptible_sleep(task.magnet_engage_settle_s):
                self.set_magnet(False)
                return False
            tel_on = sample_now()

            # Verify electrical continuity of electromagnet coil via INA219
            coil_ok = tel_on.magnet_current_a >= elec.magnet_min_current_a
            if not coil_ok:
                self._log_event("WARN", f"Low magnet coil current ({tel_on.magnet_current_a:.2f} A)")

            # State 5: LIFT_AND_VERIFY (>= 50 mm lift per FR4, > 4.3 mm sensor release per MM §6.3)
            lift_target = [pick_xyz[0], pick_xyz[1], max(carry_z, pick_xyz[2] + task.lift_verify_mm)]
            with self._lock:
                self.status_message = f"Cycle {cycle_idx}: lifting & verifying attachment"
            if not self._move_ik_phase(lift_target, task.move_duration_s * 0.75, ArmState.LIFT_AND_VERIFY):
                self.set_magnet(False)
                return False
            if not self._interruptible_sleep(max(0.08, task.settling_dwell_s)):
                self.set_magnet(False)
                return False
            tel_lifted = sample_now()
            j2_hover_i = tel_lifted.servo_currents_a[1] if len(tel_lifted.servo_currents_a) > 1 else 0.0

            # Physical attachment check:
            # 1) Coil energized (INA219 >= min current)
            # 2) Pick-plate LJ12A3 must now be OFF (if still ON after >= 50 mm lift, part stayed on plate!)
            # 3) Optional J2 hover-current delta check (FR3 secondary load confirmation for heavy parts)
            part_left_plate = not tel_lifted.pick_sensor_detected
            load_ok = True
            if task.use_j2_load_verify:
                load_ok = (j2_hover_i - j2_approach_i) >= task.j2_grip_delta_current_a
            attached_ok = coil_ok and part_left_plate and load_ok
            if self.simulate and isinstance(self.backend, SimulatedHardwareBackend):
                attached_ok = attached_ok and tel_lifted.object_attached

            if attached_ok:
                picked = True
                break

            self.set_magnet(False)
            self._log_event(
                "WARN",
                f"Cycle {cycle_idx}: pick verification failed on attempt {attempt} "
                f"(coil={tel_on.magnet_current_a:.2f}A, plate_sensor={tel_lifted.pick_sensor_detected})",
            )
            if attempt >= total_attempts:
                break
            if not self._interruptible_sleep(0.25):
                return False

        if not picked:
            dur = round(time.monotonic() - t_start, 2)
            with self._lock:
                if self.state not in (ArmState.ESTOP, ArmState.FAULT):
                    self.cycles_failed += 1
                    self._latch_fault_locked(f"Failed pick after {task.max_pick_retries} retries (FR14)")
            self._record_cycle(
                CycleRecord(
                    cycle_index=cycle_idx,
                    started_at=started_str,
                    duration_s=dur,
                    outcome="FAILED",
                    retries=retries_used,
                    pick_xyz_mm=pick_xyz,
                    place_xyz_mm=place_xyz,
                    peak_servo_current_a=round(peak_servo_i, 3),
                    peak_magnet_current_a=round(peak_mag_i, 3),
                    max_twin_residual_mm=round(max_res_mm, 2),
                    j2_hover_current_a=round(j2_hover_i, 3),
                    samples=samples,
                )
            )
            return False

        # State 6: TRANSIT smoothly to above drop box + post-transit backlash settling dwell
        with self._lock:
            self.status_message = f"Cycle {cycle_idx}: transiting to collection box"
        if not self._move_ik_phase(above_place, task.transit_duration_s, ArmState.TRANSIT):
            self.set_magnet(False)
            return False
        if task.settling_dwell_s > 0.0 and not self._interruptible_sleep(task.settling_dwell_s):
            self.set_magnet(False)
            return False
        sample_now()

        # State 7: LOWER_PLACE into box
        with self._lock:
            self.status_message = f"Cycle {cycle_idx}: lowering into collection box"
        if not self._move_ik_phase(place_xyz, task.move_duration_s * 0.7, ArmState.LOWER_PLACE):
            self.set_magnet(False)
            return False
        sample_now()

        # State 8: MAGNET_OFF + release verification (FR7 / FR8)
        if not self._set_state(ArmState.MAGNET_OFF):
            self.set_magnet(False)
            return False
        with self._lock:
            self.status_message = f"Cycle {cycle_idx}: releasing part"
        self.set_magnet(False)
        if not self._interruptible_sleep(task.magnet_release_settle_s):
            return False
        tel_off = sample_now()

        if tel_off.magnet_current_a > elec.magnet_off_max_current_a:
            with self._lock:
                self._latch_fault_locked(f"Magnet failed to de-energize ({tel_off.magnet_current_a:.2f} A)")
            return False

        if elec.has_place_sensor and not tel_off.place_sensor_detected:
            with self._lock:
                self.cycles_failed += 1
                self._latch_fault_locked("Placement not confirmed by box sensor (FR8)")
            return False

        # Lift clear of box wall before swinging home
        if not self._move_ik_phase(above_place, task.move_duration_s * 0.65, ArmState.TRANSIT):
            return False

        # State 9: RETURN_HOME & Log
        if not self.move_home(duration_s=task.move_duration_s):
            return False

        dur = round(time.monotonic() - t_start, 2)
        outcome = "RETRY_SUCCESS" if retries_used > 0 else "SUCCESS"
        with self._lock:
            if self.state in (ArmState.ESTOP, ArmState.FAULT):
                return False
            self.cycles_completed += 1
            self.status_message = f"Cycle {cycle_idx} complete in {dur:.2f}s (total {self.cycles_completed})"
        self._log_event("INFO", self.status_message)

        rec = CycleRecord(
            cycle_index=cycle_idx,
            started_at=started_str,
            duration_s=dur,
            outcome=outcome,
            retries=retries_used,
            pick_xyz_mm=pick_xyz,
            place_xyz_mm=place_xyz,
            peak_servo_current_a=round(peak_servo_i, 3),
            peak_magnet_current_a=round(peak_mag_i, 3),
            max_twin_residual_mm=round(max_res_mm, 2),
            j2_hover_current_a=round(j2_hover_i, 3),
            samples=samples,
        )
        self._record_cycle(rec)
        return True

    def _record_cycle(self, rec: CycleRecord) -> None:
        with self._lock:
            self.cycle_records.append(rec)
        self._append_csv_row({
            "cycle_index": rec.cycle_index,
            "started_at": rec.started_at,
            "duration_s": rec.duration_s,
            "outcome": rec.outcome,
            "retries": rec.retries,
            "pick_x_mm": rec.pick_xyz_mm[0],
            "pick_y_mm": rec.pick_xyz_mm[1],
            "pick_z_mm": rec.pick_xyz_mm[2],
            "place_x_mm": rec.place_xyz_mm[0],
            "place_y_mm": rec.place_xyz_mm[1],
            "place_z_mm": rec.place_xyz_mm[2],
            "peak_servo_current_a": rec.peak_servo_current_a,
            "peak_magnet_current_a": rec.peak_magnet_current_a,
            "j2_hover_current_a": rec.j2_hover_current_a,
            "max_twin_residual_mm": rec.max_twin_residual_mm,
        })

    # ------------------------------------------------------------------
    # Replay Logged Cycle in Digital Twin (FR26)
    # ------------------------------------------------------------------
    def replay_cycle(self, cycle_index: int) -> bool:
        """Replay a logged cycle's recorded joint trajectory smoothly."""
        with self._lock:
            match = next((c for c in self.cycle_records if c.cycle_index == cycle_index), None)
            if match is None or not match.samples:
                return False
            samples = list(match.samples)
            if self.is_cycle_running():
                raise RuntimeError("Cannot replay while an active cycle is running")

        def _worker() -> None:
            self._log_event("INFO", f"Replaying logged Cycle #{cycle_index} ({len(samples)} samples)")
            prev_t = 0.0
            for smp in samples:
                if self._stop_event.is_set() or self.state == ArmState.ESTOP:
                    break
                dt = max(0.02, min(0.5, smp["t"] - prev_t))
                prev_t = smp["t"]
                self.set_magnet(bool(smp["mag"]))
                self.move_joints_direct(smp["act"], smooth=False)
                time.sleep(dt)
            self.set_magnet(False)
            self.move_home(duration_s=1.0)

        threading.Thread(target=_worker, daemon=True).start()
        return True

    # ------------------------------------------------------------------
    # State Snapshot for Dashboard & Telemetry Consumers
    # ------------------------------------------------------------------
    def get_snapshot(self) -> Dict:
        with self._lock:
            tel = self.last_telemetry
            cmd_x, cmd_y, cmd_z, cmd_pitch, cmd_chain = forward_kinematics(
                self.cmd_joints_deg, self.cfg.geometry
            )
            act_x, act_y, act_z, act_pitch, act_chain = forward_kinematics(
                tel.actual_joints_deg, self.cfg.geometry
            )
            sim_obj = None
            if isinstance(self.backend, SimulatedHardwareBackend):
                sim_obj = {
                    "xyz_mm": [round(v, 1) for v in self.backend.object_xyz_mm],
                    "present_at_pick": self.backend.object_present_at_pick,
                    "attached": self.backend.object_attached,
                    "in_box": self.backend.object_in_box,
                    "auto_refill": self.backend.auto_refill,
                    "inject_pick_drop": self.backend.inject_pick_drop,
                    "inject_stall_joint": self.backend.inject_stall_joint,
                }
            return {
                "timestamp": tel.timestamp,
                "mode": self.backend.mode_name,
                "state": self.state.value,
                "status_message": self.status_message,
                "fault_reason": self.fault_reason,
                "cycle_running": self.is_cycle_running(),
                "current_cycle_num": self.current_cycle_num,
                "target_cycles": self.target_cycles,
                "current_retries": self.current_retries,
                "cycles_completed": self.cycles_completed,
                "cycles_failed": self.cycles_failed,
                "auto_level_wrist": self.auto_level_wrist,
                "discrepancy_flag": self.discrepancy_flag,
                "residual_mm": self.last_residual_mm,
                "cmd_joints_deg": [round(a, 2) for a in self.cmd_joints_deg],
                "act_joints_deg": [round(a, 2) for a in tel.actual_joints_deg],
                "cmd_tcp_mm": [round(cmd_x, 1), round(cmd_y, 1), round(cmd_z, 1), round(cmd_pitch, 1)],
                "act_tcp_mm": [round(act_x, 1), round(act_y, 1), round(act_z, 1), round(act_pitch, 1)],
                "cmd_chain": [[round(v, 1) for v in p] for p in cmd_chain],
                "act_chain": [[round(v, 1) for v in p] for p in act_chain],
                "servo_currents_a": tel.servo_currents_a,
                "servo_bus_voltage_v": tel.servo_bus_voltage_v,
                "magnet_on": tel.magnet_on,
                "magnet_current_a": tel.magnet_current_a,
                "magnet_bus_voltage_v": tel.magnet_bus_voltage_v,
                "magnet_temp_c": tel.magnet_temp_c,
                "pick_sensor_detected": tel.pick_sensor_detected,
                "place_sensor_detected": tel.place_sensor_detected,
                "hardware_estop_tripped": tel.hardware_estop_tripped,
                "sim_object": sim_obj,
                "config": self.cfg.to_dict(),
                "cycle_records": [
                    {
                        "cycle_index": r.cycle_index,
                        "started_at": r.started_at,
                        "duration_s": r.duration_s,
                        "outcome": r.outcome,
                        "retries": r.retries,
                        "peak_servo_current_a": r.peak_servo_current_a,
                        "peak_magnet_current_a": r.peak_magnet_current_a,
                        "max_twin_residual_mm": r.max_twin_residual_mm,
                    }
                    for r in reversed(self.cycle_records)
                ],
                "events": list(self.event_log)[:35],
                "history": list(self.telemetry_history)[-90:],
                "csv_file": str(self.csv_path),
            }

    def shutdown(self) -> None:
        self._stop_event.set()
        self._pause_event.clear()
        self.backend.set_magnet(False)
        self.backend.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="GRAVITY 4-DOF Robotic Arm Controller")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--sim", action="store_true", help="Run with digital-twin physics simulator (default)")
    group.add_argument("--hw", action="store_true", help="Run on real Raspberry Pi 5 hardware")
    parser.add_argument("--single", action="store_true", help="Run a single pick-and-place cycle")
    parser.add_argument("--cycles", type=int, default=0, help="Run N autonomous pick-and-place cycles")
    args = parser.parse_args()

    simulate = not args.hw
    ctrl = GravityArmController(simulate=simulate)
    try:
        n = 1 if args.single else args.cycles
        if n <= 0:
            n = 1
        print(f"Starting {n} cycle(s) in {ctrl.backend.mode_name} mode...")
        ctrl.start_cycles(n, wait=True)
        snap = ctrl.get_snapshot()
        print(
            f"Finished: completed={snap['cycles_completed']}, failed={snap['cycles_failed']}, "
            f"csv={snap['csv_file']}"
        )
    except KeyboardInterrupt:
        print("\nEmergency stop triggered by Ctrl+C!")
        ctrl.emergency_stop("Ctrl+C")
    finally:
        ctrl.shutdown()


if __name__ == "__main__":
    main()
