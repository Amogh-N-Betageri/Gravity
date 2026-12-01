# GRAVITY 4-DOF Control & Supervisory Architecture

Control software specification for **Team 10 — Project GRAVITY** (`gravity_arm_controller.py`, `trajectory.py`, `hardware_interface.py`, `config.py`, `dashboard_server.py`).

---

## 1. 10-State Pick-and-Place FSM & Safety Interlocks

```mermaid
stateDiagram-v2
    [*] --> HOME : Boot / Safe Home (Magnet OFF)

    HOME --> WAIT_PART : Start Cycles (FR10)
    WAIT_PART --> APPROACH_PICK : LJ12A3 Part Detected (FR02)
    WAIT_PART --> HOME : Timeout (No Part)

    APPROACH_PICK --> DESCEND_PICK : IK Reachable + 250ms Settle
    DESCEND_PICK --> MAGNET_ON : At Pick Zone
    MAGNET_ON --> LIFT_AND_VERIFY : Relay ON + 0.35s Flux Settle (FR13)

    LIFT_AND_VERIFY --> TRANSIT : Coil >= 0.15A & LJ12A3 Cleared (FR03)
    LIFT_AND_VERIFY --> APPROACH_PICK : Pick Failed -> Retry <= 3 (FR14)
    LIFT_AND_VERIFY --> FAULT : Retries Exhausted (>3)

    TRANSIT --> LOWER_PLACE : Carry Z >= 130mm + 250ms Settle (FR05)
    LOWER_PLACE --> MAGNET_OFF : Inside Box Target (FR06)
    MAGNET_OFF --> RETURN_HOME : Coil <= 0.05A + 0.30s Release (FR07)
    MAGNET_OFF --> FAULT : Coil Stuck ON / Release Unconfirmed

    RETURN_HOME --> HOME : Cycle Logged (FR16, FR24)
    HOME --> WAIT_PART : Next Cycle (if remaining)

    state "Safety & Operator Overrides" as SAFETY {
        PAUSED : Motion Frozen (Resume / Abort)
        FAULT : Magnet OFF + Fault Latched
        ESTOP : PCA9685 ALL_LED_OFF + Relay OFF (< 500ms, FR15)
    }
```

---

## 2. Multi-Rate Timing & Bus Utilization Budget

| Loop / Task | Frequency / Period | Measured / Calculated Budget | Purpose & File |
| :--- | :--- | :--- | :--- |
| **Motion & S-Curve Trajectory Loop** | `50 Hz` (`20 ms`) | `2.1 ms` I2C wire time (`10.6%` of loop at `400 kHz`) | Quintic S-curve interpolation (`_execute_waypoints`, `trajectory.py`), `J1` accel capped at `114.6 deg/s^2` (`2.0 rad/s^2`) + `250 ms` settling dwell |
| **Background Safety Watchdog** | `25 Hz` (`40 ms`) | `< 1.5 ms` per tick | Polls `INA219`, `LJ12A3`, and `LA38` E-stop pin; enforces `3.1 A` overcurrent latch & `FR25` twin residual alarm (`_monitor_loop`) |
| **Digital Twin / Dashboard Telemetry** | `20 Hz` (`50 ms`) | Non-blocking SSE / ring buffer | Broadcasts `cmd_joints_deg`, `act_joints_deg`, currents, and state to WebGL URDF twin (`FR20–FR23`, `FR43 <= 200 ms`) |
| **I2C Bus Load (400 kHz)** | Per `20 ms` frame | `844 bits / 20 ms` (`2.1 ms` active) | `PCA9685` write (`164 bits`) + `TCA9548A` mux (`200 bits`) + angle read (`192 bits`) + `INA219` read (`288 bits`) |

---

## 3. Hardware & Software Safety Interlocks

1. **Emergency Stop (`FR15 <= 500 ms`):**
   - **Hardware Path:** `LA38-11ZS` 22 mm E-Stop switch cuts main/actuator power (`< 20 ms`), optional NC sense wire on `BCM GPIO 23` latches `ESTOP`.
   - **Software Path:** `emergency_cutoff()` immediately de-energizes the `BCM GPIO 17` electromagnet relay (`<= 100 ms` per `FR13`) and sets `PCA9685` `ALL_LED_OFF_H` (`0x10`) across all 16 PWM channels within one control tick (`<= 120 ms` total).
2. **Overcurrent Latch (`servo_overcurrent_trip_a = 3.1 A`):**
   - The `25 Hz` watchdog monitors `INA219` currents on `J1–J4` (`TCA9548A` mux channels `0..3`); any reading `> 3.1 A` (below the `3.2 A` stock `0.1 Ω` ceiling and `3.5 A` stall, or `±6.4 A` with `0.05 Ω` shunt) immediately latches `FAULT` and cuts the electromagnet.
3. **Kinematic & Collision Safety Bounds (`FR05`):**
   - `inverse_kinematics()` rejects unreachable targets and enforces `table_z_min_mm >= 0.0 mm` before motion begins.
   - `execute_single_cycle()` enforces `carry_z = max(carry_z_mm, box_wall_height_mm + min_box_clearance_mm + 60.0) = 130.0 mm` (`20 mm` clearance above the `50 mm` wall + tallest `60 mm` part).
4. **Dual-Check Grip & Release Verification (`FR03`, `FR07`, `FR14`):**
   - `LIFT_AND_VERIFY` confirms coil current `>= 0.15 A` (`INA219`), lifts `>= 50 mm` (`> 4.3 mm` sensor hysteresis), confirms `LJ12A3` pick-plate sensor cleared (`OFF`), and logs `J2` hover current (`j2_hover_current_a`)—retrying up to `3` times before latching `FAULT`.
   - `MAGNET_OFF` verifies coil decay `<= 0.05 A` after `1N5408` flyback clamping before retracting home.
