#!/usr/bin/env python3
"""Run the flying-wing simulator: real-time physics thread plus a small web server.

Endpoints:
  GET  /        first-person view page
  GET  /events  state stream (Server-Sent Events, 30 Hz)
  POST /input   {"left": -1..1, "right": -1..1, "throttle": 0..1}
  POST /reset   reset the aircraft to its initial state
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from sim import Sim

HERE = Path(__file__).resolve().parent
DT = 1.0 / 500.0   # physics step (s)
FPS = 30.0         # state stream rate (Hz)

sim = Sim()
lock = threading.Lock()
stop = threading.Event()


def physics_loop():
    """Step the sim in real time at DT; cap catch-up after stalls."""
    last = time.perf_counter()
    acc = 0.0
    while not stop.is_set():
        now = time.perf_counter()
        acc += min(now - last, 0.05)
        last = now
        with lock:
            n = 0
            while acc >= DT and n < 25:
                sim.step(DT)
                acc -= DT
                n += 1
        time.sleep(0.001)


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
                        data = json.dumps(sim.snapshot())
                    self.wfile.write(("data: " + data + "\n\n").encode())
                    self.wfile.flush()
                    time.sleep(1.0 / FPS)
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
        if path == "/input":
            try:
                d = json.loads(body)
                with lock:
                    sim.command(d.get("left", 0.0), d.get("right", 0.0), d.get("throttle", 0.0))
            except (ValueError, TypeError, AttributeError):
                self._send(400, b"bad input")
                return
            self._send(200, b"ok")
        elif path == "/reset":
            with lock:
                sim.reset()
            self._send(200, b"ok")
        else:
            self._send(404, b"not found")


def main():
    ap = argparse.ArgumentParser(description="Flying-wing 6DOF simulator")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()

    threading.Thread(target=physics_loop, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    print(f"Flying-wing simulator: http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
