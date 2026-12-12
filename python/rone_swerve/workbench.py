"""Offline, loopback-only workbench. All motor behavior lives in the SDK."""
from __future__ import annotations

import argparse
import io
import json
import math
import mimetypes
import secrets
import tempfile
import threading
import time
import webbrowser
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from pathlib import Path
from urllib.parse import urlparse

from . import Config, SwerveSystem, ConfigError
from .usb import DriverSetup


class Workbench:
    def __init__(self, config_path: Path | None = None):
        self.directory = Path.home() / ".rone"
        self.directory.mkdir(exist_ok=True)
        self.config_path = config_path or self.directory / "vehicle.json"
        self.preferences_path = self.directory / "preferences.json"
        self.usb = DriverSetup()
        self.config = Config.default_vehicle()
        if self.config_path.exists():
            try:
                self.config = Config.load(self.config_path)
            except ConfigError as exc:
                if str(exc) != "Unknown CAN backend":
                    raise
                # Keep geometry and bitrate when opening a retired adapter profile.
                data = json.loads(self.config_path.read_text("utf-8"))
                if not isinstance(data.get("can"), dict):
                    raise
                data["can"] = dict(backend="simulator", channel="can0",
                                   bitrate=data["can"]["bitrate"])
                for module in data["modules"]:
                    module["drive"].update(calibrated=False, watchdog_verified=False)
                self.config = Config.from_dict(data)
        self.system = SwerveSystem(self.config)
        self.token = secrets.token_urlsafe(32)
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.events: deque[dict] = deque(maxlen=200)
        self.history: deque[dict] = deque(maxlen=180)
        self.jobs: dict[str, dict] = {}
        self.preferences = {"suppress_motion_notice": False}
        try:
            self.preferences.update(json.loads(self.preferences_path.read_text("utf-8")))
        except (OSError, ValueError):
            pass
        self.cached: dict = {}
        self.thread = threading.Thread(target=self._loop, name="rone-control", daemon=True)
        self.thread.start()

    def event(self, text: str, level: str = "info"):
        self.events.append({"time": time.time(), "text": str(text), "level": level})

    def _loop(self):
        last_history = 0.0
        while not self.closed.wait(0.02):
            if not self.lock.acquire(blocking=False):
                continue
            try:
                self.system.tick()
                self.cached = self.system.snapshot()
                now = time.monotonic()
                if now - last_history >= 0.2:
                    self.history.append({"t": now, "modules": self.cached.get("modules", [])})
                    last_history = now
            except Exception as exc:
                if self.cached.get("workbench_error") != str(exc):
                    self.event(str(exc), "error")
                self.cached["workbench_error"] = str(exc)
                try:
                    self.system.stop()
                except Exception:
                    pass
            finally:
                self.lock.release()

    def snapshot(self):
        if self.lock.acquire(blocking=False):
            try:
                self.cached = self.system.snapshot()
                requirements = {}
                for module in self.config.to_dict()["modules"]:
                    try:
                        requirements[module["name"]] = self.system.requirements(module["name"])
                    except Exception as exc:
                        requirements[module["name"]] = [str(exc)]
                self.cached["requirements"] = requirements
            finally:
                self.lock.release()
        result = dict(self.cached)
        result.update(config=self.config.to_dict(), preferences=self.preferences.copy(),
                      events=list(self.events), jobs=list(self.jobs.values()), history=list(self.history),
                      now=time.monotonic())
        return result

    def set_config(self, data):
        if any(job["status"] == "running" for job in self.jobs.values()):
            raise ValueError("Stop the current setup operation before editing configuration.")
        config = self.config.updated(data)
        with self.lock:
            self.system.disconnect()
            self.usb.cancel()
            config.save(self.config_path)
            self.config = config
            self.system = SwerveSystem(config)
            self.history.clear()
            self.event("Configuration saved. Connect to apply it.")

    def commission(self, action: str, module: str, params: dict):
        if any(job["status"] == "running" for job in self.jobs.values()):
            raise ValueError("A setup operation is already running.")
        ident = secrets.token_hex(6)
        self.system.cancel_event.clear()
        job = {"id": ident, "action": action, "module": module, "status": "running", "message": "Working…"}
        self.jobs[ident] = job

        def execute():
            try:
                with self.lock:
                    result = self.system.commission(action, module, _preserve_cancel=True, **params)
                    self.config.save(self.config_path)
                message = "Complete"
                if isinstance(result, dict):
                    message = result.get("next") or ("Complete in simulation." if self.system.simulated else "Complete.")
                    if action == "assign_ids":
                        message = f"Steering ID {result['steering_id']} · drive ID {result['drive_id']}. {message}"
                    elif action == "readback":
                        message = json.dumps(result)
                job.update(status="complete", message=message, result=result)
                self.event(f"{module}: {action} complete")
            except Exception as exc:
                detail = getattr(exc, "details", None)
                message = str(exc) + (" · " + json.dumps(detail) if detail else "")
                job.update(status="failed", message=message)
                self.event(f"{module}: {exc}", "error")

        threading.Thread(target=execute, name="rone-commission", daemon=True).start()
        return {"job": ident}

    def action(self, route: str, body: dict):
        if route in {"stop", "disconnect"}:
            # Signal the single CAN owner before waiting for a commissioning transaction.
            self.system.request_cancel()
        elif any(job["status"] == "running" for job in self.jobs.values()):
            raise ValueError("A setup operation is running. Stop it before starting another action.")
        if route == "config":
            self.set_config(body["config"])
            return {"ok": True}
        if route == "preset":
            config = Config.default_module() if body.get("kind") == "module" else Config.default_vehicle()
            self.set_config(config.to_dict())
            return {"ok": True}
        if route == "commission":
            return self.commission(body["action"], body["module"], body.get("params", {}))
        with self.lock:
            if route in {"usb-ports", "usb-preview", "usb-save"}:
                if self.system.connected or self.system.running:
                    raise ValueError("Disconnect CAN before programming a driver.")
                simulation = self.config["can"]["backend"] == "simulator"
                if route == "usb-ports":
                    return {"ports": self.usb.ports(simulation)}
                if route == "usb-preview":
                    return self.usb.preview(simulation, body["port"], body["offset"], body.get("bitrate"))
                if body.get("confirm") is not True:
                    raise ValueError("Confirm the reviewed driver settings before writing.")
                result = self.usb.save(simulation, body.get("ticket"))
                self.event("Simulated USB settings verified" if simulation else "USB driver settings read back")
                return result
            if route == "connect":
                self.usb.cancel()
                self.system.connect()
                self.event(f"Connected using {self.config.to_dict()['can']['backend']}")
            elif route == "disconnect":
                self.system.disconnect()
                self.event("Disconnected")
            elif route == "discover":
                found = self.system.discover()
                self.event("Discovery completed")
                return {"devices": found.get("devices", [])}
            elif route == "start":
                self.system.start()
                if body.get("suppress_notice"):
                    self.preferences["suppress_motion_notice"] = True
                    self.preferences_path.write_text(json.dumps(self.preferences, indent=2), "utf-8")
                self.event("Manual control enabled")
            elif route == "stop":
                self.system.stop()
                self.system.cancel_event.clear()
                self.event("Motion stopped")
            elif route == "command":
                values = [float(body.get(key, 0)) for key in ("vx", "vy", "wz")]
                if not all(math.isfinite(value) for value in values):
                    raise ValueError("Commands must be finite")
                self.system.command(*values)
            elif route == "module":
                self.system.command_module(body["name"], float(body["angle_rad"]), float(body["speed_mps"]))
            elif route == "preferences":
                self.preferences["suppress_motion_notice"] = bool(body.get("suppress_motion_notice", False))
                self.preferences_path.write_text(json.dumps(self.preferences, indent=2), "utf-8")
            else:
                raise ValueError("Unknown action")
        return {"ok": True}

    def bundle(self):
        from .export import export_bundle
        with tempfile.TemporaryDirectory(prefix="rone-export-") as temp:
            with self.lock:
                export_bundle(self.config, Path(temp))
            output = io.BytesIO()
            with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as archive:
                for path in Path(temp).rglob("*"):
                    if path.is_file():
                        archive.write(path, path.relative_to(temp))
            return output.getvalue()

    def diagnostics(self):
        state = self.snapshot()
        with self.lock:
            frames = list(self.system.journal)
        return json.dumps({"version": "0.1.0", "recorded_at": time.time(), "state": state,
                           "can_frames": frames}, indent=2).encode()

    def exported_config(self):
        with self.lock:
            data = self.config.to_dict()
        for module in data['modules']:
            module['steering']['reference_confirmed'] = False
            module['steering'].pop('reference_shift_rad', None)
        return data

    def close(self):
        self.closed.set()
        self.system.request_cancel()
        self.thread.join(timeout=2)
        with self.lock:
            self.system.disconnect()


def handler_for(app: Workbench):
    class Handler(BaseHTTPRequestHandler):
        def valid_host(self):
            try:
                return urlparse('http://' + self.headers.get('Host', '')).hostname in {'127.0.0.1', 'localhost', '::1'}
            except ValueError:
                return False

        def log_message(self, *_):
            pass

        def respond(self, data, status=200, content_type="application/json", filename=None):
            if isinstance(data, (dict, list)):
                data = json.dumps(data, allow_nan=False).encode()
            elif isinstance(data, str):
                data = data.encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'")
            if filename:
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not self.valid_host():
                return self.respond({"error": "Workbench accepts localhost requests only"}, 403)
            path = urlparse(self.path).path
            try:
                if path == "/api/state":
                    return self.respond(app.snapshot())
                if path == "/api/download/config":
                    return self.respond(json.dumps(app.exported_config(), indent=2), filename="rone-config.json")
                if path == "/api/download/bundle":
                    return self.respond(app.bundle(), content_type="application/zip", filename="rone-integration.zip")
                if path == "/api/download/diagnostics":
                    return self.respond(app.diagnostics(), filename="rone-diagnostics.json")
                name = "index.html" if path == "/" else path.lstrip("/")
                if name not in {"index.html", "app.css", "app.js", "icon.svg"}:
                    return self.respond({"error": "Not found"}, 404)
                asset = files("rone_swerve").joinpath("web", name).read_bytes()
                if name == "index.html":
                    asset = asset.replace(b"__RONE_TOKEN__", app.token.encode())
                return self.respond(asset, content_type=mimetypes.guess_type(name)[0] or "text/plain")
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:
                self.respond({"error": str(exc)}, 500)

        def do_POST(self):
            if not self.valid_host():
                return self.respond({"error": "Workbench accepts localhost requests only"}, 403)
            # A random same-origin token prevents other websites from commanding localhost.
            if self.headers.get("X-Rone-Token") != app.token:
                return self.respond({"error": "Invalid workbench session"}, 403)
            origin = self.headers.get("Origin")
            if origin and urlparse(origin).netloc != self.headers.get("Host"):
                return self.respond({"error": "Cross-origin requests are not allowed"}, 403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if size < 0 or size > 8_000_000:
                    return self.respond({"error": "Request is too large"}, 413)
                body = json.loads(self.rfile.read(size) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("Expected a JSON object")
                route = urlparse(self.path).path.removeprefix("/api/")
                return self.respond(app.action(route, body))
            except Exception as exc:
                self.respond({"error": str(exc), "details": getattr(exc, "details", None)}, 400)

    return Handler


def main(argv=None):
    parser = argparse.ArgumentParser(description="RONE local commissioning workbench")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args(argv)
    app = Workbench(args.config)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(app))
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"RONE workbench: {url}", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        app.close()


if __name__ == "__main__":
    main()
