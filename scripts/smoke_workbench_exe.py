"""Exercise a frozen workbench over HTTP without installed SDK imports or hardware."""
from __future__ import annotations

import argparse
import io
import json
import os
import re
import socket
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", type=Path)
    args = parser.parse_args()
    executable = args.executable.resolve(strict=True)
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    base = f"http://127.0.0.1:{port}"
    with tempfile.TemporaryDirectory(prefix="rone-exe-smoke-") as directory:
        process = subprocess.Popen(
            [str(executable), "--no-browser", "--port", str(port), "--config",
             str(Path(directory) / "robot.json")],
            creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
        )
        token = ""

        def get(path: str) -> bytes:
            with urllib.request.urlopen(base + path, timeout=15) as response:
                return response.read()

        def post(route: str, body: dict | None = None):
            request = urllib.request.Request(
                base + "/api/" + route,
                data=json.dumps(body or {}).encode(),
                headers={"Content-Type": "application/json", "X-Rone-Token": token},
            )
            try:
                with urllib.request.urlopen(request, timeout=30) as response:
                    return json.loads(response.read())
            except urllib.error.HTTPError as exc:
                raise AssertionError(f"{route}: {exc.read().decode()}") from exc

        try:
            deadline = time.monotonic() + 45
            while True:
                try:
                    page = get("/").decode()
                    break
                except (OSError, urllib.error.URLError):
                    if process.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError("Frozen server failed to become ready; inspect ~/.rone/logs/workbench.log")
                    time.sleep(.2)
            token = re.search(r'name="rone-token" content="([^"]+)"', page).group(1)
            assert token and "__RONE_TOKEN__" not in page
            for asset in ("/app.js", "/app.css", "/icon.svg"):
                assert get(asset), f"missing frozen web asset {asset}"
            initial = json.loads(get("/api/state"))
            assert not initial["connected"] and not initial["running"]
            assert initial["config"]["can"]["bitrate"] == 1_000_000
            post("connect")
            post("discover")
            connected = json.loads(get("/api/state"))
            assert connected["connected"] and connected["backend"] == "simulator"
            assert len(connected["modules"]) == 4
            post("start")
            maximum_position = 0.0
            for _ in range(12):
                post("command", {"vx": .15, "vy": 0., "wz": 0.})
                time.sleep(.05)
                snapshot = json.loads(get("/api/state"))
                assert snapshot["running"], snapshot.get("fault")
                maximum_position = max(maximum_position, *(abs(row["drive_position_rad"] or 0)
                                                          for row in snapshot["modules"]))
            assert maximum_position > .01, "frozen native solver produced no measured simulated motion"
            post("stop")
            assert not json.loads(get("/api/state"))["running"]
            with zipfile.ZipFile(io.BytesIO(get("/api/download/bundle"))) as archive:
                exported = archive.namelist()
                assert len(exported) >= 3
            post("start")
            post("command", {"vx": .1, "vy": 0., "wz": 0.})
            time.sleep(.6)
            expired = json.loads(get("/api/state"))
            assert not expired["running"] and "timeout" in (expired.get("fault") or "").lower()
            post("disconnect")
            print(json.dumps({"result": "passed", "executable": str(executable),
                              "modules": 4, "maximum_wheel_position_rad": maximum_position,
                              "exports": exported,
                              "checks": ["offline startup", "web assets", "simulation discovery",
                                         "native commanded and measured motion", "stop",
                                         "integration export", "command timeout", "disconnect"]}, indent=2))
        finally:
            if process.poll() is None:
                if os.name == "nt":
                    subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
                else:
                    process.terminate()
                process.wait(timeout=10)


if __name__ == "__main__":
    main()
