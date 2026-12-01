"""Automated pytest verification suite for GRAVITY controller, kinematics, and dashboard."""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.error
import urllib.request

from config import GravityConfig
from dashboard_server import ThreadingHTTPServer, make_handler
from github_bridge import GitHubArmBridge
from gravity_arm_controller import ArmState, GravityArmController
from hardware_interface import SimulatedHardwareBackend
from kinematics import (
    forward_kinematics,
    inverse_kinematics,
    joint_deg_to_pulse_us,
    pca9685_counts_to_joint_deg,
    pulse_us_to_pca9685_counts,
)
from trajectory import auto_level_wrist_deg, plan_joint_trajectory


def test_fk_ik_roundtrip_and_limits():
    cfg = GravityConfig()
    test_points = [
        (91.92, -91.92, 10.0),    # MM pick station (r=130, -45 deg)
        (91.92, 91.92, 80.0),     # MM place station (r=130, +45 deg)
        (91.92, -91.92, 130.0),   # Carry height 130 mm
        (-160.0, -60.0, 20.0),    # Gazebo/Simulink pick station
        (-160.0, 60.0, 20.0),     # Gazebo/Simulink place station
    ]
    for x, y, z in test_points:
        sol = inverse_kinematics(x, y, z, tool_pitch_deg=-90.0, cfg=cfg)
        assert sol.reachable and sol.joints_deg is not None, f"Failed for {(x, y, z)}: {sol.reason}"
        fx, fy, fz, fpitch, _ = forward_kinematics(sol.joints_deg, cfg.geometry)
        assert math.isclose(fx, x, abs_tol=0.1)
        assert math.isclose(fy, y, abs_tol=0.1)
        assert math.isclose(fz, z, abs_tol=0.1)
        assert math.isclose(fpitch, -90.0, abs_tol=0.1)

    # Unreachable far target and below-table target
    assert not inverse_kinematics(450.0, 0.0, 50.0, cfg=cfg).reachable
    assert not inverse_kinematics(100.0, 0.0, -10.0, cfg=cfg).reachable


def test_pca9685_pulse_resolution():
    cfg = GravityConfig()
    j1 = cfg.joints[0]
    p_center = joint_deg_to_pulse_us(0.0, j1)
    assert math.isclose(p_center, 1500.0, abs_tol=1e-6)
    cnt = pulse_us_to_pca9685_counts(p_center, cfg.electronics)
    # 1500 / 20000 * 4096 = 307.2 -> 307
    assert cnt == 307
    recovered = pca9685_counts_to_joint_deg(cnt, j1, cfg.electronics)
    # 12-bit quantization step on 360 deg servo is 0.88 deg (error <= 0.44 deg)
    assert abs(recovered) <= 0.5


def test_trajectory_scurve_and_speed_limit():
    cfg = GravityConfig()
    wps = plan_joint_trajectory(
        [0.0, 145.0, -145.0, -90.0],
        [90.0, 60.0, -90.0, -60.0],
        duration_s=0.1,  # Deliberately too fast -> should auto-extend
        rate_hz=50.0,
        profile="scurve",
        max_speed_deg_s=cfg.electronics.servo_max_speed_deg_s,
        cfg=cfg,
    )
    assert len(wps) >= 20
    assert all(abs(a - b) < 1e-3 for a, b in zip(wps[-1], [90.0, 60.0, -90.0, -60.0]))
    assert math.isclose(auto_level_wrist_deg(60.0, -90.0, -90.0), -60.0, abs_tol=1e-6)

    # J1 azimuthal acceleration bound (<= 2.0 rad/s^2 = 114.6 deg/s^2)
    wps_j1 = plan_joint_trajectory(
        [-45.0, 100.0, -100.0, -90.0],
        [45.0, 100.0, -100.0, -90.0],
        duration_s=1.0,
        rate_hz=50.0,
        profile="scurve",
        max_speed_deg_s=cfg.electronics.servo_max_speed_deg_s,
        max_accel_deg_s2=[cfg.task.j1_max_accel_deg_s2, None, None, None],
        cfg=cfg,
    )
    # 90 deg at 114.6 deg/s^2 quintic needs >= 2.13 s -> >= 106 steps at 50 Hz
    assert len(wps_j1) >= 106
    dt = 1.0 / 50.0
    j1_vals = [-45.0] + [w[0] for w in wps_j1]
    j1_vels = [(j1_vals[k + 1] - j1_vals[k]) / dt for k in range(len(j1_vals) - 1)]
    j1_accs = [abs(j1_vels[k + 1] - j1_vels[k]) / dt for k in range(len(j1_vels) - 1)]
    assert max(j1_accs) <= 116.0  # Within 1.5% discrete rounding of 114.6 deg/s^2


def test_calibration_persistence(tmp_path):
    cal_file = tmp_path / "calibration.json"
    cfg = GravityConfig()
    cfg.task.pick_xyz_mm = [105.0, -80.0, 12.0]
    cfg.joints[1].offset_deg = 2.5
    cfg.save_calibration(cal_file)

    cfg2 = GravityConfig()
    assert cfg2.load_calibration(cal_file)
    assert cfg2.task.pick_xyz_mm == [105.0, -80.0, 12.0]
    assert cfg2.joints[1].offset_deg == 2.5


def test_autonomous_cycle_success_and_retry_fault():
    cfg = GravityConfig()
    # Speed up test timings while preserving all state checks
    cfg.task.move_duration_s = 0.25
    cfg.task.transit_duration_s = 0.30
    cfg.task.j1_max_accel_deg_s2 = None
    cfg.task.settling_dwell_s = 0.02
    cfg.task.magnet_engage_settle_s = 0.12
    cfg.task.magnet_release_settle_s = 0.12
    cfg.task.wait_part_poll_s = 0.02
    cfg.task.max_pick_retries = 2

    ctrl = GravityArmController(cfg=cfg, simulate=True)
    try:
        # 1. Successful pick-and-place cycle
        ok = ctrl.execute_single_cycle(1)
        assert ok
        snap = ctrl.get_snapshot()
        assert snap["cycles_completed"] == 1
        assert snap["cycles_failed"] == 0
        assert len(snap["cycle_records"]) == 1

        # 2. Failed pick triggers FR14 retries then FAULT
        assert isinstance(ctrl.backend, SimulatedHardwareBackend)
        ctrl.backend.inject_pick_drop = True
        ok2 = ctrl.execute_single_cycle(2)
        assert not ok2
        snap2 = ctrl.get_snapshot()
        assert snap2["state"] == ArmState.FAULT.value
        assert snap2["cycles_failed"] == 1
        assert snap2["cycle_records"][0]["retries"] == 2

        # 3. E-stop & Reset
        ctrl.reset_fault()
        assert ctrl.get_snapshot()["state"] == ArmState.HOME.value
        ctrl.emergency_stop("Unit test E-Stop")
        assert ctrl.get_snapshot()["state"] == ArmState.ESTOP.value
        assert not ctrl.get_snapshot()["magnet_on"]
    finally:
        ctrl.shutdown()


def test_dashboard_http_endpoints():
    cfg = GravityConfig()
    ctrl = GravityArmController(cfg=cfg, simulate=True)
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(ctrl))
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        # GET /
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=3) as resp:
            html = resp.read().decode("utf-8")
            assert resp.status == 200
            assert "GRAVITY" in html

        # GET /api/state
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=3) as resp:
            state = json.loads(resp.read().decode("utf-8"))
            assert state["mode"] == "simulation"
            assert len(state["cmd_joints_deg"]) == 4

        # POST /api/joints
        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/joints",
            data=json.dumps({"joints": [15.0, 120.0, -120.0, -90.0], "smooth": False}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=3) as resp:
            res = json.loads(resp.read().decode("utf-8"))
            assert res["ok"]

        # POST /api/diag/i2c_scan
        req_scan = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/diag/i2c_scan",
            data=b"{}",
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req_scan, timeout=3) as resp:
            scan = json.loads(resp.read().decode("utf-8"))
            assert scan["ok"]
            assert "direct" in scan["scan"]

        # GET /api/health & CORS headers
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/health", timeout=3) as resp:
            health = json.loads(resp.read().decode("utf-8"))
            assert health["ok"] is True
            assert health["model_available"] is True
            assert resp.headers.get("Access-Control-Allow-Origin") == "*"

        # OPTIONS preflight for GitHub Pages cross-origin control
        req_opt = urllib.request.Request(f"http://127.0.0.1:{port}/api/joints", method="OPTIONS")
        with urllib.request.urlopen(req_opt, timeout=3) as resp:
            assert resp.status == 204
            assert resp.headers.get("Access-Control-Allow-Origin") == "*"
            assert resp.headers.get("Access-Control-Allow-Private-Network") == "true"

        # GET /model/robot_arm.urdf & binary STL mesh
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/model/robot_arm.urdf", timeout=3) as resp:
            urdf_xml = resp.read().decode("utf-8")
            assert resp.status == 200
            assert "meshes/base_link.stl" in urdf_xml
            assert "meshes/tool_link.stl" in urdf_xml
            assert "file:///home/yogita" not in urdf_xml

        with urllib.request.urlopen(f"http://127.0.0.1:{port}/model/meshes/base_link.stl", timeout=3) as resp:
            stl_bytes = resp.read()
            assert resp.status == 200
            assert len(stl_bytes) > 100_000
            assert resp.headers.get("Content-Type") == "model/stl"

        # Path traversal guard on /model/
        try:
            urllib.request.urlopen(f"http://127.0.0.1:{port}/model/../../config.py", timeout=3)
            assert False, "Expected HTTP 403/404 for traversal attempt"
        except urllib.error.HTTPError as exc:
            assert exc.code in (403, 404)

        time.sleep(0.05)
    finally:
        server.shutdown()
        server.server_close()
        ctrl.shutdown()


def test_dashboard_api_token_protection():
    ctrl = GravityArmController(cfg=GravityConfig(), simulate=True)
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(ctrl, api_token="gravity-secret-123"))
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        unauth = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/magnet",
            data=json.dumps({"on": True}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            urllib.request.urlopen(unauth, timeout=3)
            assert False, "Expected HTTP 401 without token"
        except urllib.error.HTTPError as exc:
            assert exc.code == 401

        auth = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/magnet",
            data=json.dumps({"on": True}).encode("utf-8"),
            headers={"Content-Type": "application/json", "Authorization": "Bearer gravity-secret-123"},
            method="POST",
        )
        with urllib.request.urlopen(auth, timeout=3) as resp:
            assert json.loads(resp.read().decode("utf-8"))["ok"] is True
            assert ctrl.get_snapshot()["magnet_on"] is True
    finally:
        server.shutdown()
        server.server_close()
        ctrl.shutdown()


class _FakeGitHubClient:
    def __init__(self, initial_cmd: dict) -> None:
        self.repo = "team10/gravity-arm"
        self.branch = "main"
        self.files = {"control/command.json": initial_cmd}
        self.puts = []

    def get_json(self, path: str):
        doc = self.files.get(path)
        return (dict(doc), "sha-1") if doc is not None else (None, None)

    def put_json(self, path: str, payload: dict, message: str, sha=None):
        self.files[path] = dict(payload)
        self.puts.append((path, message))
        return f"sha-{len(self.puts) + 1}"


def test_github_bridge_command_dispatch():
    ctrl = GravityArmController(cfg=GravityConfig(), simulate=True)
    client = _FakeGitHubClient(
        {"command_id": "cmd-1", "action": "joints", "payload": {"joints": [20.0, 110.0, -100.0, -90.0], "smooth": False}}
    )
    bridge = GitHubArmBridge(ctrl, client, async_motions=False)
    try:
        res1, pushed1 = bridge.step(force_push=True)
        assert res1 is not None and res1["ok"] is True
        assert pushed1 is True
        assert math.isclose(ctrl.get_snapshot()["cmd_joints_deg"][0], 20.0, abs_tol=0.1)

        # Same command_id must not re-run
        res_dup = bridge.dispatch_command(client.files["control/command.json"])
        assert res_dup is None

        # Electromagnet + E-STOP + Reset sequence
        client.files["control/command.json"] = {"command_id": "cmd-2", "action": "magnet", "payload": {"on": True}}
        res2, _ = bridge.step()
        assert res2["ok"] is True and ctrl.get_snapshot()["magnet_on"] is True

        client.files["control/command.json"] = {"command_id": "cmd-3", "action": "estop", "payload": {"reason": "Bridge test"}}
        res3, pushed3 = bridge.step()
        assert res3["ok"] is True and pushed3 is True
        assert ctrl.get_snapshot()["state"] == ArmState.ESTOP.value
        assert ctrl.get_snapshot()["magnet_on"] is False
        assert client.files["telemetry/state.json"]["bridge_status"] == "online"
        assert client.files["telemetry/state.json"]["last_command_id"] == "cmd-3"

        client.files["control/command.json"] = {"command_id": "cmd-4", "action": "reset", "payload": {}}
        res4, _ = bridge.step()
        assert res4["ok"] is True and ctrl.get_snapshot()["state"] == ArmState.HOME.value
    finally:
        ctrl.shutdown()
