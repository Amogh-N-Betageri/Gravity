"""GitHub Repo GitOps bridge for controlling the GRAVITY 4-DOF arm from GitHub Pages.

Allows the static GitHub Pages dashboard (`docs/index.html`) to control a Raspberry Pi 5
(or simulated arm) even behind college NAT/firewalls without opening router ports:
1. Browser dashboard writes commands to `control/command.json` via the GitHub Contents API.
2. This bridge (running on the Pi) polls `control/command.json`, validates/dispatches new
   `command_id` actions to `GravityArmController`, and pushes updated state snapshots
   back to `telemetry/state.json`.

Security: Never hardcode tokens. Supply `GITHUB_REPO` (`owner/repo`) and `GITHUB_TOKEN`
via environment variables or CLI flags (`--repo`, `--token`).
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from typing import Any, Callable, Dict, Optional, Tuple

from gravity_arm_controller import ArmState, GravityArmController
from hardware_interface import SimulatedHardwareBackend


def _utc_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def apply_controller_settings(ctrl: GravityArmController, payload: dict) -> None:
    """Apply runtime motion/task settings dictionary onto a controller."""
    if "auto_level_wrist" in payload:
        ctrl.auto_level_wrist = bool(payload["auto_level_wrist"])
    if "profile_type" in payload and payload["profile_type"] in ("scurve", "cosine"):
        ctrl.cfg.task.profile_type = payload["profile_type"]
    for key in ("pick_xyz_mm", "place_xyz_mm"):
        if key in payload:
            setattr(ctrl.cfg.task, key, [float(v) for v in payload[key]])
    for key, min_val in (("carry_z_mm", None), ("move_duration_s", 0.3), ("transit_duration_s", 0.3)):
        if key in payload:
            val = float(payload[key])
            setattr(ctrl.cfg.task, key, max(min_val, val) if min_val is not None else val)


def apply_sim_controls(ctrl: GravityArmController, payload: dict) -> bool:
    """Apply simulation fault/workpiece controls when backend is SimulatedHardwareBackend."""
    if not isinstance(ctrl.backend, SimulatedHardwareBackend):
        return False
    if payload.get("reset_part"):
        ctrl.backend.reset_workpiece(present=True)
    for flag in ("auto_refill", "inject_pick_drop"):
        if flag in payload:
            setattr(ctrl.backend, flag, bool(payload[flag]))
    if "present_at_pick" in payload:
        ctrl.backend.object_present_at_pick = bool(payload["present_at_pick"])
    if "inject_stall_joint" in payload:
        val = payload["inject_stall_joint"]
        ctrl.backend.inject_stall_joint = int(val) if val is not None else None
    return True


class GitHubContentsClient:
    """Minimal stdlib client for GitHub REST Contents API (`/repos/{repo}/contents/{path}`)."""

    def __init__(self, repo: str, token: str, branch: str = "main", timeout_s: float = 12.0) -> None:
        if "/" not in repo or len(repo.split("/")) != 2:
            raise ValueError(f"Expected repo as 'owner/repo', got {repo!r}")
        if not token.strip():
            raise ValueError("GitHub token must not be empty")
        self.repo = repo.strip()
        self.token = token.strip()
        self.branch = branch.strip() or "main"
        self.timeout_s = timeout_s

    def _request(self, method: str, path: str, body: Optional[dict] = None, query: str = "") -> dict:
        clean_path = "/".join(urllib.parse.quote(seg, safe="") for seg in path.strip("/").split("/"))
        url = f"https://api.github.com/repos/{self.repo}/contents/{clean_path}"
        if query:
            url = f"{url}?{query}"
        headers = {
            "Accept": "application/vnd.github+json",
            "Authorization": f"Bearer {self.token}",
            "X-GitHub-Api-Version": "2022-11-28",
            "User-Agent": "GRAVITY-4DOF-GitHubBridge/1.0",
        }
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            raw = resp.read().decode("utf-8")
            return json.loads(raw) if raw else {}

    def get_json(self, path: str) -> Tuple[Optional[dict], Optional[str]]:
        """Fetch JSON file and its blob SHA from the repository branch."""
        try:
            ref_q = urllib.parse.urlencode({"ref": self.branch})
            meta = self._request("GET", path, query=ref_q)
        except urllib.error.HTTPError as exc:
            if exc.code == 404:
                return None, None
            raise
        raw_b64 = meta.get("content", "")
        decoded = base64.b64decode(raw_b64.encode("ascii")).decode("utf-8")
        return json.loads(decoded), meta.get("sha")

    def put_json(self, path: str, payload: dict, message: str, sha: Optional[str] = None) -> str:
        """Create or update a JSON file in the repository, retrying once on SHA conflict."""
        encoded = base64.b64encode((json.dumps(payload, indent=2) + "\n").encode("utf-8")).decode("ascii")
        for attempt in range(2):
            body: Dict[str, Any] = {
                "message": message,
                "content": encoded,
                "branch": self.branch,
            }
            if sha:
                body["sha"] = sha
            try:
                res = self._request("PUT", path, body=body)
                content_meta = res.get("content") or {}
                return str(content_meta.get("sha", ""))
            except urllib.error.HTTPError as exc:
                if exc.code in (409, 422) and attempt == 0:
                    _, sha = self.get_json(path)
                    continue
                raise
        return ""


class GitHubArmBridge:
    """Polls `control/command.json`, executes actions on `GravityArmController`, pushes `telemetry/state.json`."""

    def __init__(
        self,
        ctrl: GravityArmController,
        client: Any,
        command_path: str = "control/command.json",
        state_path: str = "telemetry/state.json",
        poll_interval_s: float = 2.0,
        telemetry_interval_s: float = 4.0,
        idle_heartbeat_s: float = 15.0,
        async_motions: bool = True,
    ) -> None:
        self.ctrl = ctrl
        self.client = client
        self.command_path = command_path
        self.state_path = state_path
        self.poll_interval_s = max(0.5, float(poll_interval_s))
        self.telemetry_interval_s = max(1.0, float(telemetry_interval_s))
        self.idle_heartbeat_s = max(5.0, float(idle_heartbeat_s))
        self.async_motions = async_motions

        self.last_command_id: str = ""
        self.last_command_result: Dict[str, Any] = {"ok": True, "action": "init", "at": _utc_iso()}
        self._last_state_sha: Optional[str] = None
        self._last_push_time: float = 0.0
        self._last_state_sig: Optional[str] = None

    def _run_motion(self, fn: Callable[[], Any]) -> None:
        if not self.async_motions:
            fn()
            return

        def _worker() -> None:
            try:
                fn()
            except Exception as exc:
                self.ctrl._log_event("ERROR", f"GitHub bridge motion error: {exc}")

        threading.Thread(target=_worker, daemon=True).start()

    def dispatch_command(self, cmd: Optional[dict]) -> Optional[Dict[str, Any]]:
        """Execute a single parsed command dictionary if its `command_id` is unseen."""
        if not isinstance(cmd, dict):
            return None
        cmd_id = str(cmd.get("command_id", "")).strip()
        action = str(cmd.get("action", "noop")).strip().lower()
        payload = cmd.get("payload") if isinstance(cmd.get("payload"), dict) else {}

        if not cmd_id or cmd_id == self.last_command_id:
            return None

        self.last_command_id = cmd_id
        if action in ("", "noop", "none"):
            res = {"ok": True, "command_id": cmd_id, "action": "noop", "at": _utc_iso()}
            self.last_command_result = res
            return res

        try:
            if action == "home":
                self._run_motion(self.ctrl.move_home)
            elif action == "estop":
                self.ctrl.emergency_stop(str(payload.get("reason", f"GitHub command {cmd_id}")))
            elif action == "reset":
                self.ctrl.reset_fault()
            elif action == "magnet":
                self.ctrl.set_magnet(bool(payload.get("on", False)))
            elif action == "joints":
                joints = payload["joints"]
                smooth = bool(payload.get("smooth", True))
                self._run_motion(lambda: self.ctrl.move_joints_direct(joints, smooth=smooth))
            elif action == "cartesian":
                x = float(payload["x"])
                y = float(payload["y"])
                z = float(payload["z"])
                pitch = payload.get("pitch")
                linear = bool(payload.get("linear", False))
                self._run_motion(lambda: self.ctrl.move_cartesian(x, y, z, pitch_deg=pitch, linear=linear))
            elif action == "cycles_start":
                count = int(payload.get("count", 1))
                self.ctrl.start_cycles(count, wait=False)
            elif action == "cycles_pause":
                self.ctrl.pause()
            elif action == "cycles_resume":
                self.ctrl.resume()
            elif action == "cycles_replay":
                idx = int(payload["cycle_index"])
                if not self.ctrl.replay_cycle(idx):
                    raise ValueError(f"Cycle {idx} unavailable for replay")
            elif action == "teach":
                self.ctrl.teach_save_station(str(payload["station"]))
            elif action == "settings":
                apply_controller_settings(self.ctrl, payload)
            elif action == "sim_control":
                if not apply_sim_controls(self.ctrl, payload):
                    raise RuntimeError("Simulation controls only available in --sim mode")
            else:
                raise ValueError(f"Unknown command action: {action!r}")

            res = {"ok": True, "command_id": cmd_id, "action": action, "at": _utc_iso()}
        except Exception as exc:
            self.ctrl._log_event("ERROR", f"GitHub command {cmd_id} ({action}) failed: {exc}")
            res = {"ok": False, "command_id": cmd_id, "action": action, "error": str(exc), "at": _utc_iso()}

        self.last_command_result = res
        return res

    def build_telemetry_payload(self) -> dict:
        """Build compact snapshot payload suitable for committing to `telemetry/state.json`."""
        snap = dict(self.ctrl.get_snapshot())
        snap["events"] = list(snap.get("events", []))[:15]
        snap["cycle_records"] = list(snap.get("cycle_records", []))[:20]
        snap["history"] = list(snap.get("history", []))[-10:]
        snap["updated_at"] = _utc_iso()
        snap["bridge_status"] = "online"
        snap["last_command_id"] = self.last_command_id
        snap["last_command_result"] = self.last_command_result
        return snap

    def _state_signature(self, snap: dict) -> str:
        sig_obj = {
            "state": snap.get("state"),
            "cmd_joints_deg": snap.get("cmd_joints_deg"),
            "act_joints_deg": [round(float(v), 1) for v in snap.get("act_joints_deg", [])],
            "magnet_on": snap.get("magnet_on"),
            "pick_sensor_detected": snap.get("pick_sensor_detected"),
            "place_sensor_detected": snap.get("place_sensor_detected"),
            "cycles_completed": snap.get("cycles_completed"),
            "cycles_failed": snap.get("cycles_failed"),
            "last_command_id": snap.get("last_command_id"),
            "fault_reason": snap.get("fault_reason"),
        }
        return json.dumps(sig_obj, sort_keys=True)

    def step(self, force_push: bool = False) -> Tuple[Optional[dict], bool]:
        """Run one poll + execute + conditional telemetry push cycle."""
        cmd_doc, _ = self.client.get_json(self.command_path)
        dispatch_res = self.dispatch_command(cmd_doc)

        now = time.monotonic()
        snap = self.build_telemetry_payload()
        sig = self._state_signature(snap)
        changed = sig != self._last_state_sig
        elapsed = now - self._last_push_time
        is_moving = snap.get("state") not in (ArmState.HOME.value, ArmState.FAULT.value, ArmState.ESTOP.value)

        should_push = (
            force_push
            or dispatch_res is not None
            or (changed and elapsed >= self.telemetry_interval_s)
            or (is_moving and elapsed >= self.telemetry_interval_s)
            or elapsed >= self.idle_heartbeat_s
        )
        pushed = False
        if should_push:
            if self._last_state_sha is None:
                _, self._last_state_sha = self.client.get_json(self.state_path)
            msg = f"telemetry: {snap.get('state')} (cmd={self.last_command_id or 'none'})"
            self._last_state_sha = self.client.put_json(self.state_path, snap, msg, sha=self._last_state_sha)
            self._last_state_sig = sig
            self._last_push_time = now
            pushed = True

        return dispatch_res, pushed

    def run_forever(self) -> None:
        print(f"GRAVITY GitHub Bridge started for {self.client.repo} (branch={self.client.branch}, mode={self.ctrl.backend.mode_name})")
        print(f"Polling '{self.command_path}' every {self.poll_interval_s:.1f}s -> pushing '{self.state_path}'")
        print("Press Ctrl+C to stop safely.")
        first = True
        try:
            while True:
                try:
                    res, pushed = self.step(force_push=first)
                    first = False
                    if res and res.get("action") != "noop":
                        print(f"[{res['at']}] Executed {res['action']} ({res['command_id']}) ok={res['ok']}")
                    elif pushed:
                        print(f"[{_utc_iso()}] Pushed telemetry state={self.ctrl.state.value}")
                except Exception as exc:
                    print(f"[{_utc_iso()}] Bridge sync error: {exc}")
                time.sleep(self.poll_interval_s)
        except KeyboardInterrupt:
            print("\nStopping GitHub Bridge and disabling electromagnet...")
        finally:
            self.ctrl.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="GitHub Repo GitOps Bridge for GRAVITY 4-DOF Robot Arm")
    parser.add_argument("--repo", default=os.environ.get("GITHUB_REPO", ""), help="GitHub repo as owner/repo (or GITHUB_REPO env)")
    parser.add_argument("--token", default=os.environ.get("GITHUB_TOKEN", ""), help="GitHub Personal Access Token (or GITHUB_TOKEN env)")
    parser.add_argument("--branch", default=os.environ.get("GITHUB_BRANCH", "main"), help="Target git branch (default main)")
    parser.add_argument("--command-path", default="control/command.json", help="Repo path to command JSON")
    parser.add_argument("--state-path", default="telemetry/state.json", help="Repo path to telemetry JSON")
    parser.add_argument("--poll-s", type=float, default=2.0, help="Command poll interval seconds (default 2.0)")
    parser.add_argument("--push-s", type=float, default=4.0, help="Minimum telemetry push interval seconds (default 4.0)")
    parser.add_argument("--heartbeat-s", type=float, default=15.0, help="Idle telemetry heartbeat seconds (default 15.0)")
    parser.add_argument("--once", action="store_true", help="Run one poll+push cycle and exit")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true", help="Run with digital-twin simulated backend (default)")
    mode.add_argument("--hw", action="store_true", help="Run with physical Raspberry Pi 5 hardware backend")
    args = parser.parse_args()

    if not args.repo or not args.token:
        parser.error("Both --repo (or GITHUB_REPO) and --token (or GITHUB_TOKEN) are required.")

    client = GitHubContentsClient(repo=args.repo, token=args.token, branch=args.branch)
    ctrl = GravityArmController(simulate=not args.hw)
    bridge = GitHubArmBridge(
        ctrl=ctrl,
        client=client,
        command_path=args.command_path,
        state_path=args.state_path,
        poll_interval_s=args.poll_s,
        telemetry_interval_s=args.push_s,
        idle_heartbeat_s=args.heartbeat_s,
    )
    if args.once:
        try:
            res, pushed = bridge.step(force_push=True)
            print(json.dumps({"dispatch": res, "pushed": pushed, "state": ctrl.state.value}, indent=2))
        finally:
            ctrl.shutdown()
    else:
        bridge.run_forever()


if __name__ == "__main__":
    main()
