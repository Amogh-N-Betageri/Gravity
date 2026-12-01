# GRAVITY 4-DOF Robotic Arm — Python Control & Web Dashboard

Control software, hardware drivers, 10-state autonomous pick-and-place FSM, subsystem diagnostics, and zero-dependency real-time web dashboard for **Team 10 — Project GRAVITY** (KLE Technological University).

---

## 1. Quick Start

### Launch Web Dashboard (Simulation / Digital Twin Mode — works on any PC)
```bash
python3 dashboard_server.py --sim --port 8090
```
Open <http://localhost:8090> in your browser.

### Launch Web Dashboard on Raspberry Pi 5 (Real Hardware Mode)
```bash
python3 dashboard_server.py --hw --port 8090
```

### Run Autonomous Cycles from CLI
```bash
python3 gravity_arm_controller.py --sim --single
python3 gravity_arm_controller.py --sim --cycles 15
python3 gravity_arm_controller.py --hw --cycles 15
```

### Interactive Teach Mode & Manual Joint Jogging (CLI)
```bash
python3 manual_control.py          # Simulation
python3 manual_control.py --hw     # Raspberry Pi 5 hardware
```

### Standalone Subsystem Tests
```bash
python3 test_i2c_scanner.py [--hw]
python3 test_servos.py [--hw]
python3 test_magnet.py [--hw]
python3 test_proximity_sensor.py [--hw]
pytest -v test_gravity_system.py
```

---

## 2. Configuration & Raspberry Pi 5 Wiring (`config.py`)

Edit `config.py` (or save taught positions to `calibration.json` via the dashboard / `manual_control.py`):

| Subsystem | Component | Interface / Address / BCM Pin |
| :--- | :--- | :--- |
| **PWM Servo Driver** | `PCA9685` (12-bit, 50 Hz) | I2C Bus 1 (`0x40`), Ch `0..3` → `J1..J4` (`SER0066`, `500–2500 µs` @ `7.4 V`) |
| **I2C Multiplexer** | `TCA9548A` (1-to-8 × 2) | I2C Bus 1 (`0x70`, optional `0x71`) |
| **Current Sensors** | `INA219` (`0.1 Ω` shunt) | Mux Ch `0..3` (`0x40` for `J1..J4`), Ch `4` (`0x41` for Electromagnet) |
| **Electromagnet** | `KK-P40/25` (`12 V, ~0.34 A`) + `1N5408` | 5 V Relay Trigger → `BCM GPIO 17` (`magnet_relay_pin`) |
| **Pick Proximity** | `LJ12A3-4-Z/BX` (`12 V NPN NO`) via `PC817` | `BCM GPIO 27` (`pick_sensor_pin`, active low with pull-up) |
| **Box Proximity (Opt.)** | `LJ12A3-4-Z/BX` via `PC817` | `BCM GPIO 22` (`place_sensor_pin`, set `has_place_sensor=True`) |
| **E-Stop Sense (Opt.)** | `LA38-11ZS` (`1NO+1NC`) | `BCM GPIO 23` (`estop_pin`, set `use_hardware_estop_pin=True`) |

### CAD Kinematics (`ArmGeometry`)
Matches `arm_params.m` / `robot_arm.urdf` / `gazebo_arm_app.py`:
- `d1_shoulder_height_mm = 81.52 mm`
- `a2_upper_arm_mm = 120.02 mm`
- `a3_forearm_mm = 131.09 mm`
- `a4_tool_length_mm = 44.44 mm`
- Default pick station: `(91.92, -91.92, 10.0) mm` (`r = 130 mm, -45°`); place station: `(91.92, 91.92, 80.0) mm` (`r = 130 mm, +45°`); carry height: `130.0 mm`.
- Also tested with the Gazebo/Simulink station preset `(-160, -60, 20)` → `(-160, 60, 20) mm`.

---

## 3. Architecture Overview

1. `config.py` — Link geometry, `SER0066` calibration, I2C/GPIO pin map, safety thresholds, `calibration.json` persistence.
2. `kinematics.py` — 4-DOF analytical FK/IK, workspace/floor safety checks, `PCA9685` 12-bit pulse math, twin TCP residual error.
3. `trajectory.py` — `50 Hz` quintic S-curve & cosine interpolation with speed clamping and wrist auto-leveling (`-90°`).
4. `hardware_interface.py` — Raspberry Pi 5 I2C/GPIO backend (`lgpio`/`gpiozero`/`gpiod` + `smbus2`/ioctl) and Digital Twin simulator + optional Gazebo UDP mirror.
5. `gravity_arm_controller.py` — 10-state pick-and-place FSM with `LJ12A3` attachment verification, `≤3` retries (`FR14`), overcurrent/E-stop protection (`FR15`), CSV logging (`FR24`), and cycle replay (`FR26`). See [`docs/CONTROL_ARCHITECTURE.md`](docs/CONTROL_ARCHITECTURE.md) for the FSM flowchart, `50 Hz` / `25 Hz` timing budget, and safety interlocks.
6. `dashboard_server.py` + `docs/index.html` — CORS-enabled `20 Hz` SSE web server & GitHub Pages 3D URDF Digital Twin dashboard (loads `docs/model/robot_arm.urdf` and 5 STL meshes).
7. `github_bridge.py` — GitOps relay polling `control/command.json` and pushing `telemetry/state.json` via the GitHub Contents API when college firewalls/NAT block direct tunnels.

---

## 4. 3D URDF Digital Twin

The dashboard loads `docs/model/robot_arm.urdf` and the five STL meshes under `docs/model/meshes/` (`base_link.stl`, `turret_link.stl`, `link1.stl`, `link2.stl`, `tool_link.stl`) directly in WebGL (Three.js) with:
- Interactive orbit / pan / zoom controls (`Iso`, `Side`, `Top` camera presets) + 2D schematic toggle fallback if WebGL/CDN is unavailable
- Solid CAD links driven by actual encoder/twin feedback (`act_joints_deg`) + cyan ghost wireframe driven by commanded angles (`cmd_joints_deg`)
- Live electromagnet glow sphere, 50 mm Drop Box boundary, Pick Station marker, and ferromagnetic workpiece animation

---

## 5. Controlling the Robot from GitHub (GitHub Pages)

This folder (`programing/`) is structured to push directly as the root of a GitHub repository. Notice `docs/` contains the static GitHub Pages frontend (`docs/index.html`) and URDF model (`docs/model/`).

### Step A — Enable GitHub Pages (one-time in GitHub Repo Settings)
1. Push this folder to a GitHub repository (when ready).
2. In GitHub: **Settings → Pages → Build and deployment → Deploy from a branch → Branch: `main` / Folder: `/docs` → Save**.
3. Your 3D dashboard is now live at `https://<username>.github.io/<repo>/`. Even without a robot connected, it starts cleanly in **Browser 3D Twin Simulator** mode!

### Step B — Choose How GitHub Pages Controls Your Raspberry Pi 5

#### Option 1: Direct LAN / HTTPS Tunnel (`Live Pi API / Tunnel` — Fastest, 20 Hz real-time)
1. On Raspberry Pi 5 (hardware) or laptop (`--sim`):
   ```bash
   python3 dashboard_server.py --hw --port 8090 --token "choose-a-strong-token"
   ```
2. Expose port `8090` over HTTPS (e.g. Cloudflare Quick Tunnel `cloudflared tunnel --url http://localhost:8090`, ngrok, or Tailscale Funnel), or open directly on the same LAN (`http://<pi-ip>:8090`).
3. Open `https://<username>.github.io/<repo>/?api=https://<your-tunnel-url>` (or enter the URL + token in the dashboard's top **Control Link** bar).

#### Option 2: GitHub Repo Bridge (`GitHub Repo Bridge` — Works through any NAT/firewall)
Uses `control/command.json` and `telemetry/state.json` inside your repository via the GitHub REST API (no open inbound ports needed):
1. Create a fine-grained GitHub Personal Access Token (PAT) with **Contents: Read and write** on your repo.
2. On the Raspberry Pi 5 (never commit tokens to git):
   ```bash
   export GITHUB_REPO="<username>/<repo>"
   export GITHUB_TOKEN="github_pat_..."
   python3 github_bridge.py --hw
   ```
   *(Replace `--hw` with `--sim` to test on your laptop first.)*
3. On GitHub Pages, switch **Control Link** to **GitHub Repo Bridge**, enter `<username>/<repo>` and your PAT (kept strictly in browser `localStorage`), and click **Connect Repo**.
