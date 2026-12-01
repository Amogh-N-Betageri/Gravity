"""Hardware abstraction layer for GRAVITY 4-DOF arm.

Supports:
  1. `Pi5HardwareBackend`: Direct Raspberry Pi 5 control via Linux I2C
     (TCA9548A + PCA9685 + INA219) and RPi 5 GPIO (lgpio / gpiozero / gpiod /
     RPi.GPIO) for relay electromagnet, PC817-isolated LJ12A3 proximity sensors,
     and LA38 E-stop line.
  2. `SimulatedHardwareBackend`: Realistic 50 Hz servo/current/electromagnet
     digital twin with virtual object physics and fault-injection hooks.
  3. Optional `GazeboUdpForwarder` mirroring joint angles + magnet to Gazebo.
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

from config import GravityConfig
from kinematics import (
    clamp_joints,
    forward_kinematics,
    joint_deg_to_pulse_us,
    pca9685_counts_to_joint_deg,
    pulse_us_to_pca9685_counts,
)


@dataclass
class SensorTelemetry:
    """Snapshot of all physical/simulated sensors at one control tick."""

    timestamp: float
    actual_joints_deg: List[float]
    servo_currents_a: List[float]
    servo_bus_voltage_v: float
    magnet_on: bool
    magnet_current_a: float
    magnet_bus_voltage_v: float
    magnet_temp_c: float
    pick_sensor_detected: bool
    place_sensor_detected: bool
    hardware_estop_tripped: bool
    object_attached: bool = False
    object_in_box: bool = False
    placed_count: int = 0


# ---------------------------------------------------------------------------
# Low-level Linux I2C & RPi 5 GPIO helpers (zero mandatory pip dependencies)
# ---------------------------------------------------------------------------
class _I2CBusWrapper:
    """Wrapper using smbus2 when available, falling back to Linux /dev/i2c-N ioctl."""

    I2C_SLAVE = 0x0703

    def __init__(self, bus_num: int):
        self.bus_num = bus_num
        self._smbus = None
        self._fd = None
        self._current_addr: Optional[int] = None
        try:
            import smbus2  # type: ignore

            self._smbus = smbus2.SMBus(bus_num)
        except Exception:
            import os

            self._fd = os.open(f"/dev/i2c-{bus_num}", os.O_RDWR)

    def _select_fd(self, addr: int) -> None:
        import fcntl

        if self._current_addr != addr:
            fcntl.ioctl(self._fd, self.I2C_SLAVE, addr)
            self._current_addr = addr

    def write_byte(self, addr: int, val: int) -> None:
        if self._smbus is not None:
            self._smbus.write_byte(addr, val & 0xFF)
        else:
            import os

            self._select_fd(addr)
            os.write(self._fd, bytes([val & 0xFF]))

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        if self._smbus is not None:
            self._smbus.write_byte_data(addr, reg & 0xFF, val & 0xFF)
        else:
            import os

            self._select_fd(addr)
            os.write(self._fd, bytes([reg & 0xFF, val & 0xFF]))

    def read_byte_data(self, addr: int, reg: int) -> int:
        if self._smbus is not None:
            return int(self._smbus.read_byte_data(addr, reg & 0xFF))
        import os

        self._select_fd(addr)
        os.write(self._fd, bytes([reg & 0xFF]))
        return os.read(self._fd, 1)[0]

    def write_i2c_block(self, addr: int, reg: int, data: Sequence[int]) -> None:
        if self._smbus is not None:
            self._smbus.write_i2c_block_data(addr, reg & 0xFF, [b & 0xFF for b in data])
        else:
            import os

            self._select_fd(addr)
            os.write(self._fd, bytes([reg & 0xFF] + [b & 0xFF for b in data]))

    def read_i2c_block(self, addr: int, reg: int, length: int) -> List[int]:
        if self._smbus is not None:
            return list(self._smbus.read_i2c_block_data(addr, reg & 0xFF, length))
        import os

        self._select_fd(addr)
        os.write(self._fd, bytes([reg & 0xFF]))
        return list(os.read(self._fd, length))

    def probe(self, addr: int) -> bool:
        try:
            if self._smbus is not None:
                self._smbus.read_byte(addr)
            else:
                import os

                self._select_fd(addr)
                os.read(self._fd, 1)
            return True
        except Exception:
            return False

    def close(self) -> None:
        if self._smbus is not None:
            self._smbus.close()
        elif self._fd is not None:
            import os

            os.close(self._fd)
            self._fd = None


class _Pi5GPIO:
    """Multi-backend GPIO wrapper prioritizing Raspberry Pi 5 RP1 drivers."""

    def __init__(self):
        self.backend_name = "none"
        self._lgpio = None
        self._chip_handle = None
        self._rpi_gpio = None
        self._gpiozero_devs: Dict[int, object] = {}

        try:
            import lgpio  # type: ignore

            self._lgpio = lgpio
            # RPi 5 RP1 GPIO header is typically chip 4 (or 0 on newer kernels)
            for chip in (4, 0):
                try:
                    self._chip_handle = lgpio.gpiochip_open(chip)
                    self.backend_name = f"lgpio(gpiochip{chip})"
                    return
                except Exception:
                    continue
        except Exception:
            pass

        try:
            import gpiozero  # type: ignore

            self._gpiozero = gpiozero
            self.backend_name = "gpiozero"
            return
        except Exception:
            pass

        try:
            import RPi.GPIO as GPIO  # type: ignore

            GPIO.setmode(GPIO.BCM)
            GPIO.setwarnings(False)
            self._rpi_gpio = GPIO
            self.backend_name = "RPi.GPIO"
            return
        except Exception:
            pass

        raise RuntimeError(
            "No Raspberry Pi GPIO backend found (install python3-lgpio or python3-gpiozero)."
        )

    def setup_output(self, pin: int, initial: bool = False) -> None:
        if self._lgpio is not None:
            self._lgpio.gpio_claim_output(self._chip_handle, pin, 1 if initial else 0)
        elif hasattr(self, "_gpiozero"):
            dev = self._gpiozero.DigitalOutputDevice(pin, initial_value=initial)
            self._gpiozero_devs[pin] = dev
        elif self._rpi_gpio is not None:
            self._rpi_gpio.setup(pin, self._rpi_gpio.OUT, initial=1 if initial else 0)

    def setup_input(self, pin: int, pull_up: bool = True) -> None:
        if self._lgpio is not None:
            flags = self._lgpio.SET_PULL_UP if pull_up else self._lgpio.SET_PULL_DOWN
            self._lgpio.gpio_claim_input(self._chip_handle, pin, flags)
        elif hasattr(self, "_gpiozero"):
            dev = self._gpiozero.DigitalInputDevice(pin, pull_up=pull_up)
            self._gpiozero_devs[pin] = dev
        elif self._rpi_gpio is not None:
            pud = self._rpi_gpio.PUD_UP if pull_up else self._rpi_gpio.PUD_DOWN
            self._rpi_gpio.setup(pin, self._rpi_gpio.IN, pull_up_down=pud)

    def write(self, pin: int, value: bool) -> None:
        if self._lgpio is not None:
            self._lgpio.gpio_write(self._chip_handle, pin, 1 if value else 0)
        elif hasattr(self, "_gpiozero"):
            dev = self._gpiozero_devs[pin]
            dev.on() if value else dev.off()  # type: ignore[attr-defined]
        elif self._rpi_gpio is not None:
            self._rpi_gpio.output(pin, 1 if value else 0)

    def read(self, pin: int) -> bool:
        if self._lgpio is not None:
            return bool(self._lgpio.gpio_read(self._chip_handle, pin))
        elif hasattr(self, "_gpiozero"):
            return bool(self._gpiozero_devs[pin].value)  # type: ignore[attr-defined]
        elif self._rpi_gpio is not None:
            return bool(self._rpi_gpio.input(pin))
        return False

    def close(self) -> None:
        if self._lgpio is not None and self._chip_handle is not None:
            self._lgpio.gpiochip_close(self._chip_handle)
            self._chip_handle = None
        for dev in self._gpiozero_devs.values():
            try:
                dev.close()  # type: ignore[attr-defined]
            except Exception:
                pass
        self._gpiozero_devs.clear()
        if self._rpi_gpio is not None:
            self._rpi_gpio.cleanup()


# ---------------------------------------------------------------------------
# Gazebo Harmonic Optional UDP Forwarder
# ---------------------------------------------------------------------------
class GazeboUdpForwarder:
    """Mirrors joint commands and magnet state to gazebo_matlab_bridge.py."""

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, joints_deg: Sequence[float], magnet_on: bool, power: int = 1) -> None:
        self.seq += 1
        payload = {
            "seq": self.seq,
            "t": time.time(),
            "q": [math.radians(a) for a in joints_deg],
            "mag": 1 if magnet_on else 0,
            "pwr": power,
        }
        try:
            self.sock.sendto(json.dumps(payload).encode("utf-8"), (self.host, self.port))
        except OSError:
            pass

    def close(self) -> None:
        self.sock.close()


# ---------------------------------------------------------------------------
# Backend Base Class
# ---------------------------------------------------------------------------
class HardwareBackend:
    """Common interface for physical Pi 5 hardware and digital-twin simulation."""

    mode_name: str = "base"

    def initialize(self) -> None:
        raise NotImplementedError

    def set_joints_deg(self, joints_deg: Sequence[float]) -> List[int]:
        raise NotImplementedError

    def set_magnet(self, enabled: bool) -> None:
        raise NotImplementedError

    def read_telemetry(self) -> SensorTelemetry:
        raise NotImplementedError

    def emergency_cutoff(self) -> None:
        raise NotImplementedError

    def scan_i2c(self) -> Dict[str, List[str]]:
        raise NotImplementedError

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------------
# Real Raspberry Pi 5 Backend
# ---------------------------------------------------------------------------
class Pi5HardwareBackend(HardwareBackend):
    """Physical Raspberry Pi 5 controller via TCA9548A, PCA9685, INA219 & GPIO."""

    mode_name = "hardware"

    # PCA9685 registers
    _MODE1 = 0x00
    _MODE2 = 0x01
    _LED0_ON_L = 0x06
    _ALL_LED_ON_L = 0xFA
    _ALL_LED_OFF_H = 0xFD
    _PRESCALE = 0xFE

    # INA219 registers
    _INA_CONFIG = 0x00
    _INA_SHUNT_V = 0x01
    _INA_BUS_V = 0x02

    def __init__(self, cfg: GravityConfig):
        self.cfg = cfg
        self.i2c: Optional[_I2CBusWrapper] = None
        self.gpio: Optional[_Pi5GPIO] = None
        self._lock = threading.RLock()
        self._cmd_joints_deg = list(cfg.task.home_joints_deg)
        self._magnet_on = False
        self._active_mux_channels: Dict[int, int] = {}
        self._present_ina_channels: Dict[str, bool] = {}
        self._udp = (
            GazeboUdpForwarder(cfg.task.gazebo_udp_host, cfg.task.gazebo_udp_port)
            if cfg.task.gazebo_udp_enabled
            else None
        )

    def _select_mux(self, mux_channel: Optional[int]) -> None:
        if not self.cfg.electronics.use_i2c_mux or mux_channel is None or self.i2c is None:
            return
        mux_addrs = self.cfg.electronics.tca9548a_addresses
        mux_idx = mux_channel // 8
        local_ch = mux_channel % 8
        if mux_idx >= len(mux_addrs):
            return
        for idx, addr in enumerate(mux_addrs):
            mask = (1 << local_ch) if idx == mux_idx else 0x00
            if self._active_mux_channels.get(addr) != mask:
                try:
                    self.i2c.write_byte(addr, mask)
                    self._active_mux_channels[addr] = mask
                except Exception:
                    pass

    def _init_pca9685(self) -> None:
        assert self.i2c is not None
        elec = self.cfg.electronics
        self._select_mux(elec.pca9685_mux_channel)
        addr = elec.pca9685_address
        prescale = int(round(elec.pca9685_oscillator_hz / (4096.0 * elec.pwm_freq_hz) - 1.0))
        old_mode = self.i2c.read_byte_data(addr, self._MODE1)
        sleep_mode = (old_mode & 0x7F) | 0x10
        self.i2c.write_byte_data(addr, self._MODE1, sleep_mode)
        self.i2c.write_byte_data(addr, self._PRESCALE, prescale)
        self.i2c.write_byte_data(addr, self._MODE1, old_mode & ~0x10)
        time.sleep(0.005)
        self.i2c.write_byte_data(addr, self._MODE1, (old_mode & ~0x10) | 0xA0)  # Auto-increment

    def _init_ina219(self, mux_ch: Optional[int], addr: int) -> bool:
        assert self.i2c is not None
        self._select_mux(mux_ch)
        try:
            # 32V, +-320mV gain (/8), 12-bit bus & shunt, continuous mode (0x399F)
            self.i2c.write_i2c_block(addr, self._INA_CONFIG, [0x39, 0x9F])
            return True
        except Exception:
            return False

    def _read_ina219(self, mux_ch: Optional[int], addr: int) -> tuple[float, float]:
        assert self.i2c is not None
        self._select_mux(mux_ch)
        try:
            shunt_raw = self.i2c.read_i2c_block(addr, self._INA_SHUNT_V, 2)
            bus_raw = self.i2c.read_i2c_block(addr, self._INA_BUS_V, 2)
            shunt_val = (shunt_raw[0] << 8) | shunt_raw[1]
            if shunt_val & 0x8000:
                shunt_val -= 1 << 16
            shunt_v = shunt_val * 10e-6  # 10 uV LSB
            current_a = abs(shunt_v / self.cfg.electronics.ina219_shunt_ohms)
            bus_val = ((bus_raw[0] << 8) | bus_raw[1]) >> 3
            bus_v = bus_val * 0.004  # 4 mV LSB
            return bus_v, current_a
        except Exception:
            return 0.0, 0.0

    def initialize(self) -> None:
        with self._lock:
            elec = self.cfg.electronics
            self.i2c = _I2CBusWrapper(elec.i2c_bus)
            self.gpio = _Pi5GPIO()
            self.gpio.setup_output(elec.magnet_relay_pin, initial=not elec.magnet_relay_active_high)
            self.gpio.setup_input(elec.pick_sensor_pin, pull_up=True)
            if elec.has_place_sensor:
                self.gpio.setup_input(elec.place_sensor_pin, pull_up=True)
            if elec.use_hardware_estop_pin:
                self.gpio.setup_input(elec.estop_pin, pull_up=True)

            self._init_pca9685()
            for jc in self.cfg.joints:
                ok = self._init_ina219(jc.ina219_mux_channel, jc.ina219_address)
                self._present_ina_channels[jc.name] = ok
            self._present_ina_channels["magnet"] = self._init_ina219(
                elec.magnet_ina219_mux_channel, elec.magnet_ina219_address
            )

    def set_joints_deg(self, joints_deg: Sequence[float]) -> List[int]:
        with self._lock:
            clamped = clamp_joints(joints_deg, self.cfg.joints)
            self._cmd_joints_deg = clamped
            counts_out: List[int] = []
            if self.i2c is not None:
                elec = self.cfg.electronics
                self._select_mux(elec.pca9685_mux_channel)
                for jc, angle in zip(self.cfg.joints, clamped):
                    pulse = joint_deg_to_pulse_us(angle, jc)
                    counts = pulse_us_to_pca9685_counts(pulse, elec)
                    counts_out.append(counts)
                    reg = self._LED0_ON_L + 4 * jc.pca_channel
                    self.i2c.write_i2c_block(
                        elec.pca9685_address,
                        reg,
                        [0, 0, counts & 0xFF, (counts >> 8) & 0x0F],
                    )
            if self._udp is not None:
                self._udp.send(clamped, self._magnet_on)
            return counts_out

    def set_magnet(self, enabled: bool) -> None:
        with self._lock:
            self._magnet_on = bool(enabled)
            if self.gpio is not None:
                elec = self.cfg.electronics
                pin_state = self._magnet_on if elec.magnet_relay_active_high else (not self._magnet_on)
                self.gpio.write(elec.magnet_relay_pin, pin_state)
            if self._udp is not None:
                self._udp.send(self._cmd_joints_deg, self._magnet_on)

    def read_telemetry(self) -> SensorTelemetry:
        with self._lock:
            elec = self.cfg.electronics
            currents = [0.0, 0.0, 0.0, 0.0]
            bus_vs: List[float] = []
            if self.i2c is not None:
                for idx, jc in enumerate(self.cfg.joints):
                    if self._present_ina_channels.get(jc.name):
                        bv, cur = self._read_ina219(jc.ina219_mux_channel, jc.ina219_address)
                        currents[idx] = round(cur, 3)
                        if bv > 0.5:
                            bus_vs.append(bv)
                mag_v, mag_i = (
                    self._read_ina219(elec.magnet_ina219_mux_channel, elec.magnet_ina219_address)
                    if self._present_ina_channels.get("magnet")
                    else (elec.magnet_voltage_v, elec.magnet_nominal_current_a if self._magnet_on else 0.0)
                )
            else:
                mag_v, mag_i = elec.magnet_voltage_v, 0.0

            pick_det = False
            place_det = False
            estop_tripped = False
            if self.gpio is not None:
                raw_pick = self.gpio.read(elec.pick_sensor_pin)
                pick_det = (not raw_pick) if elec.proximity_active_low else raw_pick
                if elec.has_place_sensor:
                    raw_place = self.gpio.read(elec.place_sensor_pin)
                    place_det = (not raw_place) if elec.proximity_active_low else raw_place
                if elec.use_hardware_estop_pin:
                    raw_estop = self.gpio.read(elec.estop_pin)
                    estop_tripped = (not raw_estop) if elec.estop_active_low else raw_estop

            return SensorTelemetry(
                timestamp=time.time(),
                actual_joints_deg=list(self._cmd_joints_deg),
                servo_currents_a=currents,
                servo_bus_voltage_v=round(sum(bus_vs) / len(bus_vs), 2) if bus_vs else elec.servo_voltage_v,
                magnet_on=self._magnet_on,
                magnet_current_a=round(mag_i, 3),
                magnet_bus_voltage_v=round(mag_v, 2),
                magnet_temp_c=30.0,
                pick_sensor_detected=pick_det,
                place_sensor_detected=place_det,
                hardware_estop_tripped=estop_tripped,
            )

    def emergency_cutoff(self) -> None:
        with self._lock:
            self._magnet_on = False
            elec = self.cfg.electronics
            if self.gpio is not None:
                self.gpio.write(elec.magnet_relay_pin, not elec.magnet_relay_active_high)
                oe_pin = getattr(elec, "pca9685_oe_pin", None)
                if oe_pin is not None:
                    self.gpio.write(oe_pin, True)
            if self.i2c is not None:
                self._active_mux_channels.clear()
                for attempt in range(3):
                    try:
                        self._select_mux(elec.pca9685_mux_channel)
                        # Set ALL_LED_OFF_H bit 4 (full OFF) to disable all 16 PWM outputs immediately
                        self.i2c.write_byte_data(elec.pca9685_address, self._ALL_LED_OFF_H, 0x10)
                        break
                    except Exception:
                        self._active_mux_channels.clear()
                        if attempt < 2:
                            time.sleep(0.001)
            if self._udp is not None:
                self._udp.send(self._cmd_joints_deg, False)

    def scan_i2c(self) -> Dict[str, List[str]]:
        results: Dict[str, List[str]] = {"direct": []}
        if self.i2c is None:
            return results
        with self._lock:
            for addr in range(0x03, 0x78):
                if self.i2c.probe(addr):
                    results["direct"].append(f"0x{addr:02X}")
            if self.cfg.electronics.use_i2c_mux:
                for mux_idx, mux_addr in enumerate(self.cfg.electronics.tca9548a_addresses):
                    if f"0x{mux_addr:02X}" in results["direct"]:
                        for ch in range(8):
                            self.i2c.write_byte(mux_addr, 1 << ch)
                            found = []
                            for addr in range(0x03, 0x78):
                                if addr not in self.cfg.electronics.tca9548a_addresses and self.i2c.probe(addr):
                                    found.append(f"0x{addr:02X}")
                            results[f"mux0x{mux_addr:02X}_ch{ch}"] = found
                        self.i2c.write_byte(mux_addr, 0x00)
        return results

    def close(self) -> None:
        self.emergency_cutoff()
        if self.gpio is not None:
            self.gpio.close()
        if self.i2c is not None:
            self.i2c.close()
        if self._udp is not None:
            self._udp.close()


# ---------------------------------------------------------------------------
# Digital Twin / Physics & Electrical Simulator Backend
# ---------------------------------------------------------------------------
class SimulatedHardwareBackend(HardwareBackend):
    """50 Hz digital-twin simulator with PCA9685 quantization, RL coil, and virtual workpiece."""

    mode_name = "simulation"

    def __init__(self, cfg: GravityConfig):
        self.cfg = cfg
        self._lock = threading.RLock()
        self._cmd_joints_deg = list(cfg.task.home_joints_deg)
        self._act_joints_deg = list(cfg.task.home_joints_deg)
        self._last_update = time.monotonic()
        self._magnet_on = False
        self._magnet_current_a = 0.0
        self._magnet_temp_c = 28.0
        self._estop_tripped = False

        # Virtual workpiece physics
        self.object_present_at_pick = True
        self.auto_refill = True
        self.object_attached = False
        self.object_xyz_mm = list(cfg.task.pick_xyz_mm)
        self.object_in_box = False
        self.placed_count = 0

        # Fault injection hooks (for testing FR14 retries & FR25 discrepancy flag)
        self.inject_pick_drop = False
        self.inject_stall_joint: Optional[int] = None

        self._udp = (
            GazeboUdpForwarder(cfg.task.gazebo_udp_host, cfg.task.gazebo_udp_port)
            if cfg.task.gazebo_udp_enabled
            else None
        )

    def initialize(self) -> None:
        with self._lock:
            self._last_update = time.monotonic()

    def reset_workpiece(self, present: bool = True) -> None:
        with self._lock:
            self.object_present_at_pick = present
            self.object_attached = False
            self.object_in_box = False
            self.object_xyz_mm = list(self.cfg.task.pick_xyz_mm)

    def set_joints_deg(self, joints_deg: Sequence[float]) -> List[int]:
        with self._lock:
            clamped = clamp_joints(joints_deg, self.cfg.joints)
            elec = self.cfg.electronics
            counts_out: List[int] = []
            quantized_deg: List[float] = []
            for jc, ang in zip(self.cfg.joints, clamped):
                pulse = joint_deg_to_pulse_us(ang, jc)
                cnt = pulse_us_to_pca9685_counts(pulse, elec)
                counts_out.append(cnt)
                quantized_deg.append(pca9685_counts_to_joint_deg(cnt, jc, elec))
            self._cmd_joints_deg = quantized_deg
            self._step_physics()
            if self._udp is not None:
                self._udp.send(self._act_joints_deg, self._magnet_on)
            return counts_out

    def set_magnet(self, enabled: bool) -> None:
        with self._lock:
            self._magnet_on = bool(enabled) and not self._estop_tripped
            self._step_physics()
            if self._udp is not None:
                self._udp.send(self._cmd_joints_deg, self._magnet_on)

    def _step_physics(self) -> None:
        now = time.monotonic()
        dt = max(0.001, min(0.1, now - self._last_update))
        self._last_update = now

        elec = self.cfg.electronics
        task = self.cfg.task
        geom = self.cfg.geometry

        # First-order servo tracking + stall fault injection
        tau_servo = 0.055
        vmax = elec.servo_max_speed_deg_s
        for i in range(4):
            if self._estop_tripped:
                continue
            speed_scale = 0.08 if self.inject_stall_joint == i else 1.0
            err = self._cmd_joints_deg[i] - self._act_joints_deg[i]
            vel = (err / tau_servo) * speed_scale
            max_step = vmax * speed_scale * dt
            step = max(-max_step, min(max_step, vel * dt))
            self._act_joints_deg[i] += step

        # Electromagnet RL coil response (tau = 0.05 s)
        target_i = elec.magnet_nominal_current_a if (self._magnet_on and not self._estop_tripped) else 0.0
        alpha_coil = min(1.0, dt / 0.05)
        self._magnet_current_a += alpha_coil * (target_i - self._magnet_current_a)

        # Thermal model (heats toward ~45 C under 52% duty, cools toward 28 C)
        ambient = 28.0
        target_temp = 52.0 if self._magnet_on else ambient
        self._magnet_temp_c += (target_temp - self._magnet_temp_c) * (dt / 120.0)

        # Virtual workpiece attachment / release kinematics
        tcp_x, tcp_y, tcp_z, _, _ = forward_kinematics(self._act_joints_deg, geom)
        px, py, pz = task.pick_xyz_mm
        bx, by, bz = task.place_xyz_mm

        if self._magnet_on and self._magnet_current_a >= elec.magnet_min_current_a:
            if not self.object_attached and self.object_present_at_pick and not self.inject_pick_drop:
                dist_xy = math.hypot(tcp_x - self.object_xyz_mm[0], tcp_y - self.object_xyz_mm[1])
                dist_z = abs(tcp_z - self.object_xyz_mm[2])
                if dist_xy <= geom.magnet_radius_mm and dist_z <= 8.0:
                    self.object_attached = True
                    self.object_present_at_pick = False
                    self.object_in_box = False
        else:
            if self.object_attached:
                self.object_attached = False
                dist_box = math.hypot(tcp_x - bx, tcp_y - by)
                if dist_box <= 45.0 and tcp_z <= bz + 45.0:
                    self.object_in_box = True
                    self.object_xyz_mm = [bx, by, max(0.0, bz - 20.0)]
                    self.placed_count += 1
                    if self.auto_refill:
                        self.object_present_at_pick = True
                        self.object_xyz_mm = [px, py, pz]
                else:
                    self.object_xyz_mm = [tcp_x, tcp_y, max(0.0, tcp_z)]

        if self.object_attached:
            self.object_xyz_mm = [tcp_x, tcp_y, max(0.0, tcp_z - 5.0)]

    def read_telemetry(self) -> SensorTelemetry:
        with self._lock:
            self._step_physics()
            elec = self.cfg.electronics
            task = self.cfg.task
            geom = self.cfg.geometry

            # Estimate per-joint servo currents from static gravity load + tracking error
            q2_rad = math.radians(self._act_joints_deg[1])
            q3_rad = math.radians(self._act_joints_deg[1] + self._act_joints_deg[2])
            lever_factor = max(0.15, abs(math.cos(q2_rad)) * 0.6 + abs(math.cos(q3_rad)) * 0.4)
            payload_factor = 1.0 if self.object_attached else 0.72
            static_j2 = 1.45 * lever_factor * payload_factor
            static_j3 = 0.65 * abs(math.cos(q3_rad)) * payload_factor
            static_j4 = 0.42 * payload_factor
            base_loads = [0.14, static_j2, static_j3, static_j4]

            currents: List[float] = []
            for i in range(4):
                err = abs(self._cmd_joints_deg[i] - self._act_joints_deg[i])
                dyn = min(elec.servo_stall_current_a, (err / 10.0) * elec.servo_stall_current_a)
                cur = 0.12 + base_loads[i] + dyn * 0.45
                if self.inject_stall_joint == i and err > 2.0:
                    cur = elec.servo_stall_current_a
                currents.append(round(min(3.5, cur), 3))

            # Inductive sensor detection (4 mm range under pick plate)
            px, py, pz = task.pick_xyz_mm
            tcp_x, tcp_y, tcp_z, _, _ = forward_kinematics(self._act_joints_deg, geom)
            pick_det = False
            if self.object_present_at_pick:
                pick_det = True
            elif self.object_attached:
                # Stays ON until lifted >= 4.3 mm above pick plate (MM §6.3)
                if math.hypot(tcp_x - px, tcp_y - py) <= 20.0 and (tcp_z - pz) < 4.3:
                    pick_det = True
            elif math.hypot(tcp_x - px, tcp_y - py) <= 20.0 and (tcp_z - pz) < 6.6:
                # False-trigger zone if steel magnet body approaches closer than 7 mm
                pick_det = True

            bx, by, bz = task.place_xyz_mm
            place_det = self.object_in_box or (
                elec.has_place_sensor and math.hypot(tcp_x - bx, tcp_y - by) <= 20.0 and abs(tcp_z - bz) < 4.3
            )

            return SensorTelemetry(
                timestamp=time.time(),
                actual_joints_deg=[round(a, 2) for a in self._act_joints_deg],
                servo_currents_a=currents,
                servo_bus_voltage_v=round(elec.servo_voltage_v - 0.04 * sum(currents), 2),
                magnet_on=self._magnet_on,
                magnet_current_a=round(self._magnet_current_a, 3),
                magnet_bus_voltage_v=elec.magnet_voltage_v,
                magnet_temp_c=round(self._magnet_temp_c, 1),
                pick_sensor_detected=pick_det,
                place_sensor_detected=place_det,
                hardware_estop_tripped=self._estop_tripped,
                object_attached=self.object_attached,
                object_in_box=self.object_in_box,
                placed_count=self.placed_count,
            )

    def emergency_cutoff(self) -> None:
        with self._lock:
            self._estop_tripped = True
            self._magnet_on = False
            self._magnet_current_a = 0.0
            self.object_attached = False
            if self._udp is not None:
                self._udp.send(self._act_joints_deg, False, power=0)

    def clear_estop(self) -> None:
        with self._lock:
            self._estop_tripped = False

    def scan_i2c(self) -> Dict[str, List[str]]:
        if not self.cfg.electronics.use_i2c_mux:
            elec = self.cfg.electronics
            direct = [f"0x{elec.pca9685_address:02X} (PCA9685)"]
            for jc in self.cfg.joints:
                direct.append(f"0x{jc.ina219_address:02X} (INA219 {jc.name.upper()})")
            direct.append(f"0x{elec.magnet_ina219_address:02X} (INA219 Magnet)")
            return {"direct": direct}
        return {
            "direct": ["0x40 (PCA9685)", "0x70 (TCA9548A #1)", "0x71 (TCA9548A #2)"],
            "mux0x70_ch0": ["0x40 (INA219 J1)"],
            "mux0x70_ch1": ["0x40 (INA219 J2)"],
            "mux0x70_ch2": ["0x40 (INA219 J3)"],
            "mux0x70_ch3": ["0x40 (INA219 J4)"],
            "mux0x70_ch4": ["0x41 (INA219 Magnet)"],
        }

    def close(self) -> None:
        if self._udp is not None:
            self._udp.close()


def create_backend(cfg: GravityConfig, simulate: bool = True) -> HardwareBackend:
    """Instantiate either SimulatedHardwareBackend or Pi5HardwareBackend."""
    backend: HardwareBackend = SimulatedHardwareBackend(cfg) if simulate else Pi5HardwareBackend(cfg)
    backend.initialize()
    return backend
