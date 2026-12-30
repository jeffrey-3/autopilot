#!/usr/bin/env python3
"""Firmware telemetry dashboard: IMU temperature plot plus BLDC motor toggle.

The STM32 UART link is not used yet. The backend generates fake data.
Python standard library only. No dependencies.

Endpoints:
  GET  /        dashboard page
  GET  /events  telemetry stream (Server-Sent Events, 10 Hz)
  POST /motor   {"on": true|false} set BLDC motor state
"""

import argparse
import json
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
RATE = 10.0        # telemetry stream rate (Hz)
BASE_TEMP = 28.0   # temperature with motor off (deg C)
MOTOR_HEAT = 6.0   # temperature rise with motor on (deg C)

lock = threading.Lock()
stop = threading.Event()
state = {"temp": 25.0, "motor": False}


def telemetry_loop():
    """Generate a fake IMU temperature: slow lag toward a target plus noise."""
    while not stop.is_set():
        with lock:
            target = BASE_TEMP + (MOTOR_HEAT if state["motor"] else 0.0)
            state["temp"] += (target - state["temp"]) * 0.02 + random.uniform(-0.15, 0.15)
        time.sleep(1.0 / RATE)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, body=b"", ctype="text/plain; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            self._send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            try:
                while not stop.is_set():
                    with lock:
                        data = json.dumps({
                            "temp": round(state["temp"], 2),
                            "motor": state["motor"],
                        })
                    self.wfile.write(("data: " + data + "\n\n").encode())
                    self.wfile.flush()
                    time.sleep(1.0 / RATE)
            except OSError:
                pass  # client closed the stream
        else:
            self._send(404, b"not found")

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            length = int(self.headers.get("Content-Length", "0") or 0)
        except ValueError:
            length = 0
        body = self.rfile.read(length) if length > 0 else b""
        if path == "/motor":
            try:
                on = json.loads(body).get("on")
                if not isinstance(on, bool):
                    raise ValueError
            except (ValueError, TypeError, AttributeError):
                self._send(400, b"bad input")
                return
            with lock:
                state["motor"] = on
                reply = json.dumps({"on": on}).encode()
            self._send(200, reply, "application/json")
        else:
            self._send(404, b"not found")


def main():
    ap = argparse.ArgumentParser(description="Firmware telemetry dashboard (fake data)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8001)
    args = ap.parse_args()

    threading.Thread(target=telemetry_loop, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    print(f"Telemetry dashboard: http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
