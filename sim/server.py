#!/usr/bin/env python3
"""Zero-dependency local HTTP server bridging sim/index.html to sim/sim_bridge.exe."""

import argparse
import atexit
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import sys
import threading

SIM_DIR = Path(__file__).resolve().parent
INDEX_HTML = SIM_DIR / "index.html"
BRIDGE_EXE = SIM_DIR / ("sim_bridge.exe" if sys.platform == "win32" else "sim_bridge")


class BridgeProcess:
    """Thread-safe wrapper around the persistent sim_bridge executable."""

    def __init__(self, exe_path: Path) -> None:
        self._exe_path = exe_path
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._stderr_thread: threading.Thread | None = None
        self.boot_event: dict | None = None
        self.start()

    def _drain_stderr(self, proc: subprocess.Popen[str]) -> None:
        if proc.stderr is None:
            return
        for line in proc.stderr:
            sys.stderr.write(f"[sim_bridge stderr] {line}")
            sys.stderr.flush()

    def start(self) -> None:
        if not self._exe_path.is_file():
            raise FileNotFoundError(
                f"Bridge binary not found at {self._exe_path}. Compile sim/sim_bridge.cpp first."
            )
        proc = subprocess.Popen(
            [str(self._exe_path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
            cwd=str(SIM_DIR.parent),
        )
        self._proc = proc
        self._stderr_thread = threading.Thread(
            target=self._drain_stderr, args=(proc,), daemon=True
        )
        self._stderr_thread.start()

        assert proc.stdout is not None
        first_line = proc.stdout.readline()
        if not first_line:
            code = proc.poll()
            raise RuntimeError(f"sim_bridge exited immediately (code={code})")
        self.boot_event = json.loads(first_line)

    def _ensure_alive_locked(self) -> None:
        if self._proc is None or self._proc.poll() is not None:
            self.start()

    def send_command(self, line: str, blocking: bool = True) -> tuple[int, dict]:
        clean = line.strip()
        if not clean or "\n" in clean or "\r" in clean:
            return 400, {"ok": False, "error": "Command must be a single non-empty line"}

        acquired = self._lock.acquire(blocking=blocking)
        if not acquired:
            return 200, {"ok": True, "busy": True}
        try:
            self._ensure_alive_locked()
            assert self._proc is not None
            assert self._proc.stdin is not None
            assert self._proc.stdout is not None

            self._proc.stdin.write(clean + "\n")
            self._proc.stdin.flush()

            response_line = self._proc.stdout.readline()
            if not response_line:
                code = self._proc.poll()
                return 500, {
                    "ok": False,
                    "error": f"sim_bridge closed stdout unexpectedly (exit={code})",
                }
            return 200, json.loads(response_line)
        except json.JSONDecodeError as exc:
            return 500, {"ok": False, "error": f"Invalid JSON from sim_bridge: {exc}"}
        except OSError as exc:
            return 500, {"ok": False, "error": f"Bridge I/O error: {exc}"}
        finally:
            self._lock.release()

    def is_alive(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def close(self) -> None:
        proc = self._proc
        if proc is None:
            return
        self._proc = None
        if proc.poll() is None:
            try:
                if proc.stdin is not None:
                    proc.stdin.write("quit\n")
                    proc.stdin.flush()
                proc.wait(timeout=1.5)
            except Exception:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except Exception:
                    proc.kill()


def make_handler(bridge: BridgeProcess):
    class SimHandler(BaseHTTPRequestHandler):
        def _send_json(self, status: int, payload: dict) -> None:
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def _send_html(self, path: Path) -> None:
            if not path.is_file():
                self.send_error(404, "index.html not found")
                return
            data = path.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:
            route = self.path.split("?", 1)[0]
            if route in ("/", "/index.html"):
                self._send_html(INDEX_HTML)
                return
            if route == "/api/state":
                status, payload = bridge.send_command("status", blocking=False)
                self._send_json(status, payload)
                return
            if route == "/api/health":
                self._send_json(
                    200,
                    {
                        "ok": bridge.is_alive(),
                        "bridge": str(BRIDGE_EXE),
                        "boot": bridge.boot_event,
                    },
                )
                return
            self.send_error(404, "Not found")

        def do_POST(self) -> None:
            route = self.path.split("?", 1)[0]
            if route != "/api/cmd":
                self.send_error(404, "Not found")
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json(400, {"ok": False, "error": "Invalid Content-Length"})
                return
            if length <= 0 or length > 4096:
                self._send_json(400, {"ok": False, "error": "Invalid request body size"})
                return

            body = self.rfile.read(length).decode("utf-8", errors="replace").strip()
            ctype = self.headers.get("Content-Type", "").lower()

            cmd_line = body
            if "json" in ctype or body.startswith("{"):
                try:
                    parsed = json.loads(body)
                except json.JSONDecodeError:
                    self._send_json(400, {"ok": False, "error": "Invalid JSON body"})
                    return
                if not isinstance(parsed, dict) or not isinstance(parsed.get("cmd"), str):
                    self._send_json(400, {"ok": False, "error": "Missing string 'cmd' field"})
                    return
                if len(parsed) == 1 and " " in parsed["cmd"].strip():
                    cmd_line = parsed["cmd"].strip()
                else:
                    # Forward compact single-line JSON directly to sim_bridge.exe.
                    cmd_line = json.dumps(parsed, separators=(",", ":"))

            status, payload = bridge.send_command(cmd_line, blocking=True)
            self._send_json(status, payload)

        def log_message(self, fmt: str, *args) -> None:
            # Suppress noisy 1 Hz /api/state polls in terminal output.
            if self.path.startswith("/api/state"):
                return
            super().log_message(fmt, *args)

    return SimHandler


def main() -> int:
    parser = argparse.ArgumentParser(description="Rev D Chess Robot Local Web Simulator")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8080, help="Bind port (default: 8080)")
    args = parser.parse_args()

    try:
        bridge = BridgeProcess(BRIDGE_EXE)
    except Exception as exc:
        print(f"[ERROR] Failed to start sim_bridge: {exc}", file=sys.stderr)
        return 1

    atexit.register(bridge.close)

    server = ThreadingHTTPServer((args.host, args.port), make_handler(bridge))
    url = f"http://{args.host}:{args.port}/"
    print(f"Chess Robot Rev D Simulator running at {url}")
    print(f"Bridge executable: {BRIDGE_EXE}")
    if bridge.boot_event:
        print(
            f"Boot state: {bridge.boot_event.get('state')} "
            f"(firmware default valid={bridge.boot_event.get('firmware_default_valid')}, "
            f"sim calibration valid={bridge.boot_event.get('sim_calibration_valid')})"
        )
    print("Press Ctrl+C to stop.")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down simulator...")
    finally:
        server.server_close()
        bridge.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
