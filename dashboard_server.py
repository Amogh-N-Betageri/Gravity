"""Zero-dependency real-time web dashboard server for GRAVITY 4-DOF Robotic Arm."""

from __future__ import annotations

import argparse
import http.server
import json
import mimetypes
import socketserver
import threading
import time
from pathlib import Path, PurePosixPath
from urllib.parse import unquote, urlparse

from github_bridge import apply_controller_settings, apply_sim_controls
from gravity_arm_controller import ArmState, GravityArmController

BASE_DIR = Path(__file__).resolve().parent
DOCS_DIR = BASE_DIR / "docs"
MODEL_DIR = DOCS_DIR / "model"
STATIC_DIR = BASE_DIR / "static"
DASHBOARD_HTML = DOCS_DIR / "index.html"
FALLBACK_DASHBOARD_HTML = STATIC_DIR / "dashboard.html"

_EXTRA_MIME_TYPES = {
    ".urdf": "application/xml; charset=utf-8",
    ".stl": "model/stl",
    ".json": "application/json; charset=utf-8",
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
}


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(ctrl: GravityArmController, api_token: str | None = None):
    """Create HTTP handler bound to a GravityArmController instance."""

    class GravityDashboardHandler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args) -> None:
            # Suppress noisy per-poll logs
            return

        def _send_cors_headers(self) -> None:
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Authorization, X-Requested-With")
            self.send_header("Access-Control-Allow-Private-Network", "true")
            self.send_header("Access-Control-Max-Age", "86400")

        def _is_authorized(self, query: str = "") -> bool:
            if not api_token:
                return True
            auth = self.headers.get("Authorization", "")
            if auth == f"Bearer {api_token}":
                return True
            if query:
                for part in query.split("&"):
                    if part == f"token={api_token}":
                        return True
            return False

        def _send_json(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self._send_cors_headers()
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_bytes(
            self,
            code: int,
            data: bytes,
            content_type: str,
            cache_control: str = "no-store",
            extra_headers: dict[str, str] | None = None,
        ) -> None:
            self.send_response(code)
            self._send_cors_headers()
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", cache_control)
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def do_OPTIONS(self) -> None:
            self.send_response(204)
            self._send_cors_headers()
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _read_json_body(self) -> dict:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            return json.loads(raw.decode("utf-8"))

        def _serve_model_asset(self, rel_url: str) -> None:
            rel_clean = PurePosixPath(unquote(rel_url).lstrip("/"))
            if ".." in rel_clean.parts:
                self._send_json(403, {"error": "Invalid model asset path"})
                return
            model_root = MODEL_DIR.resolve()
            candidate = (model_root / Path(*rel_clean.parts)).resolve()
            try:
                candidate.relative_to(model_root)
            except ValueError:
                self._send_json(403, {"error": "Path escapes model directory"})
                return
            if not candidate.is_file():
                self._send_json(404, {"error": f"Model asset not found: {rel_url}"})
                return
            suffix = candidate.suffix.lower()
            ctype = _EXTRA_MIME_TYPES.get(suffix) or mimetypes.guess_type(str(candidate))[0] or "application/octet-stream"
            cache = "public, max-age=3600" if suffix == ".stl" else "no-cache"
            self._send_bytes(200, candidate.read_bytes(), ctype, cache_control=cache)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            if path in ("/", "/index.html", "/dashboard.html", "/docs/", "/docs/index.html"):
                target = DASHBOARD_HTML if DASHBOARD_HTML.is_file() else FALLBACK_DASHBOARD_HTML
                if not target.is_file():
                    self._send_json(404, {"error": "dashboard HTML missing"})
                    return
                self._send_bytes(200, target.read_bytes(), "text/html; charset=utf-8", cache_control="no-cache")
                return

            if path.startswith("/model/"):
                self._serve_model_asset(path[len("/model/"):])
                return

            if path.startswith("/docs/model/"):
                self._serve_model_asset(path[len("/docs/model/"):])
                return

            if path == "/api/health":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "service": "gravity-4dof-dashboard",
                        "mode": ctrl.backend.mode_name,
                        "state": ctrl.state.value,
                        "model_available": (MODEL_DIR / "robot_arm.urdf").is_file(),
                    },
                )
                return

            if path == "/api/state":
                self._send_json(200, ctrl.get_snapshot())
                return

            if path == "/api/export_csv":
                csv_p = ctrl.csv_path
                if not csv_p.is_file():
                    data = b"cycle_index,started_at,duration_s,outcome,retries,peak_servo_current_a,peak_magnet_current_a,max_twin_residual_mm\n"
                else:
                    data = csv_p.read_bytes()
                self._send_bytes(
                    200,
                    data,
                    "text/csv; charset=utf-8",
                    cache_control="no-store",
                    extra_headers={"Content-Disposition": f'attachment; filename="{csv_p.name}"'},
                )
                return

            if path == "/api/events":
                self.send_response(200)
                self._send_cors_headers()
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while True:
                        snap = ctrl.get_snapshot()
                        chunk = f"data: {json.dumps(snap)}\n\n".encode("utf-8")
                        self.wfile.write(chunk)
                        self.wfile.flush()
                        time.sleep(0.05)  # 20 Hz SSE stream (FR21 <= 100 ms)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            self._send_json(404, {"error": f"Unknown GET endpoint: {path}"})

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            if not self._is_authorized(parsed.query):
                self._send_json(401, {"ok": False, "error": "Unauthorized: invalid or missing API token"})
                return
            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": f"Invalid JSON: {exc}"})
                return

            try:
                if path == "/api/joints":
                    joints = body["joints"]
                    smooth = bool(body.get("smooth", False))
                    out = ctrl.move_joints_direct(joints, smooth=smooth)
                    self._send_json(200, {"ok": True, "joints_deg": out})
                    return

                if path == "/api/cartesian":
                    x = float(body["x"])
                    y = float(body["y"])
                    z = float(body["z"])
                    pitch = body.get("pitch")
                    linear = bool(body.get("linear", False))
                    # Run non-blocking so dashboard remains responsive
                    def _run() -> None:
                        try:
                            ctrl.move_cartesian(x, y, z, pitch_deg=pitch, linear=linear)
                        except Exception as exc:
                            ctrl._log_event("ERROR", f"Cartesian move failed: {exc}")
                    threading.Thread(target=_run, daemon=True).start()
                    self._send_json(200, {"ok": True, "target": [x, y, z]})
                    return

                if path == "/api/magnet":
                    ctrl.set_magnet(bool(body.get("on", False)))
                    self._send_json(200, {"ok": True, "magnet_on": bool(body.get("on", False))})
                    return

                if path == "/api/home":
                    threading.Thread(target=ctrl.move_home, daemon=True).start()
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/cycles/start":
                    count = int(body.get("count", 1))
                    ctrl.start_cycles(count, wait=False)
                    self._send_json(200, {"ok": True, "count": count})
                    return

                if path == "/api/cycles/pause":
                    ctrl.pause()
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/cycles/resume":
                    ctrl.resume()
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/cycles/replay":
                    idx = int(body["cycle_index"])
                    started = ctrl.replay_cycle(idx)
                    self._send_json(200 if started else 404, {"ok": started})
                    return

                if path == "/api/estop":
                    ctrl.emergency_stop(str(body.get("reason", "Dashboard E-STOP button")))
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/reset":
                    ctrl.reset_fault()
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/teach":
                    station = str(body["station"])
                    res = ctrl.teach_save_station(station)
                    self._send_json(200, {"ok": True, "saved": res})
                    return

                if path == "/api/settings":
                    apply_controller_settings(ctrl, body)
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/sim_control":
                    if apply_sim_controls(ctrl, body):
                        self._send_json(200, {"ok": True})
                    else:
                        self._send_json(400, {"ok": False, "error": "Simulation controls only available in --sim mode"})
                    return

                if path == "/api/diag/i2c_scan":
                    res = ctrl.backend.scan_i2c()
                    ctrl._log_event("INFO", f"I2C bus scan completed ({len(res)} buses/channels)")
                    self._send_json(200, {"ok": True, "scan": res})
                    return

                if path == "/api/diag/test_magnet":
                    def _mag_test() -> None:
                        try:
                            ctrl.set_magnet(True)
                            time.sleep(0.45)
                            snap = ctrl.get_snapshot()
                            ctrl.set_magnet(False)
                            ctrl._log_event(
                                "INFO",
                                f"Magnet pulse test: peak={snap['magnet_current_a']:.3f} A @ {snap['magnet_bus_voltage_v']:.1f} V",
                            )
                        except Exception as exc:
                            ctrl._log_event("ERROR", f"Magnet test error: {exc}")
                    threading.Thread(target=_mag_test, daemon=True).start()
                    self._send_json(200, {"ok": True})
                    return

                if path == "/api/diag/test_servos":
                    if ctrl.is_cycle_running() or ctrl.state in (ArmState.ESTOP, ArmState.FAULT):
                        self._send_json(409, {"ok": False, "error": "Cannot run servo test while running or faulted"})
                        return
                    def _servo_test() -> None:
                        try:
                            base_q = list(ctrl.cmd_joints_deg)
                            for i in range(4):
                                q = list(base_q)
                                jc = ctrl.cfg.joints[i]
                                delta = 5.0 if q[i] + 5.0 <= jc.max_deg else -5.0
                                q[i] += delta
                                ctrl.move_joints_direct(q, smooth=True, duration_s=0.35)
                                time.sleep(0.1)
                                ctrl.move_joints_direct(base_q, smooth=True, duration_s=0.35)
                            ctrl._log_event("INFO", "4-axis +-5 deg servo nudge test completed")
                        except Exception as exc:
                            ctrl._log_event("ERROR", f"Servo test error: {exc}")
                    threading.Thread(target=_servo_test, daemon=True).start()
                    self._send_json(200, {"ok": True})
                    return

                self._send_json(404, {"ok": False, "error": f"Unknown POST endpoint: {path}"})
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})

    return GravityDashboardHandler


def run_server(
    host: str = "0.0.0.0",
    port: int = 8090,
    simulate: bool = True,
    api_token: str | None = None,
) -> None:
    ctrl = GravityArmController(simulate=simulate)
    server = ThreadingHTTPServer((host, port), make_handler(ctrl, api_token=api_token))
    print(f"GRAVITY Dashboard running at http://localhost:{port} (mode={ctrl.backend.mode_name})")
    print(f"CORS enabled for GitHub Pages remote UI (?api=http://<pi-ip-or-tunnel>:{port})")
    print("Press Ctrl+C to stop safely.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down dashboard and turning electromagnet OFF...")
    finally:
        server.shutdown()
        server.server_close()
        ctrl.shutdown()


if __name__ == "__main__":
    import os

    parser = argparse.ArgumentParser(description="GRAVITY 4-DOF Robot Arm Web Dashboard")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8090, help="HTTP port (default 8090)")
    parser.add_argument(
        "--token",
        default=os.environ.get("GRAVITY_API_TOKEN", ""),
        help="Optional Bearer token protecting remote POST endpoints",
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--sim", action="store_true", help="Use digital-twin simulation backend (default)")
    group.add_argument("--hw", action="store_true", help="Use real Raspberry Pi 5 hardware backend")
    args = parser.parse_args()
    run_server(host=args.host, port=args.port, simulate=not args.hw, api_token=args.token or None)
