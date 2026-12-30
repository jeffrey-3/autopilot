#!/usr/bin/env python3
"""Firmware telemetry dashboard: temperature, battery voltage and current plots plus BLDC motor toggle.

The STM32 streams data over a serial port (UART). The board and the PC send
ASCII lines ending in "\\r\\n" at 115200 8N1:
  board -> PC: "T <degC>"   IMU temperature
               "V <V>"      battery voltage
               "I <A>"      battery current
               "Z <n>"      BEMF zero-cross detections per second
               "M <0|1>"    motor state
  PC -> board: "M 1"        motor on
               "M 0"        motor off
Python standard library only. No dependencies.

Endpoints:
  GET  /        dashboard page
  GET  /events  telemetry stream (Server-Sent Events, 10 Hz)
  POST /motor   {"on": true|false} set BLDC motor state
"""

import argparse
import json
import os
import select
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
RATE = 10.0     # state stream rate to the browser (Hz)
STALE_S = 2.0   # no valid line for this long -> report disconnected


class Link:
    """Serial port shared by the reader thread and the HTTP handler."""

    def __init__(self, path, baud):
        self.path = path
        self.baud = baud
        self.fd = None
        self.lock = threading.Lock()

    def send(self, line):
        with self.lock:
            fd = self.fd
            if fd is None:
                return False
            try:
                os.write(fd, line.encode("ascii"))
                return True
            except OSError:
                return False


lock = threading.Lock()
stop = threading.Event()
state = {"temp": None, "voltage": None, "current": None, "zcps": None,
         "motor": False, "connected": False, "seen": 0.0}
link = None


def open_serial(path, baud):
    """Open a serial port in raw 8N1 mode. Raises OSError or ValueError."""
    speed = getattr(termios, f"B{baud}", None)
    if speed is None:
        raise ValueError(f"unsupported baud rate {baud}")
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0  # iflag: no translation
        attrs[1] = 0  # oflag: no translation
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0  # lflag: raw
        attrs[4] = speed  # ispeed
        attrs[5] = speed  # ospeed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except (OSError, termios.error):
        os.close(fd)
        raise
    return fd


def handle_line(raw):
    line = raw.decode("ascii", "ignore").strip()
    if line.startswith("T "):
        try:
            temp = float(line[2:])
        except ValueError:
            return
        with lock:
            state["temp"] = round(temp, 2)
            state["connected"] = True
            state["seen"] = time.monotonic()
    elif line.startswith("V "):
        try:
            voltage = float(line[2:])
        except ValueError:
            return
        with lock:
            state["voltage"] = round(voltage, 2)
            state["connected"] = True
            state["seen"] = time.monotonic()
    elif line.startswith("I "):
        try:
            current = float(line[2:])
        except ValueError:
            return
        with lock:
            state["current"] = round(current, 2)
            state["connected"] = True
            state["seen"] = time.monotonic()
    elif line.startswith("Z "):
        try:
            zcps = float(line[2:])
        except ValueError:
            return
        with lock:
            state["zcps"] = round(zcps, 2)
            state["connected"] = True
            state["seen"] = time.monotonic()
    elif line in ("M 0", "M 1"):
        with lock:
            state["motor"] = (line == "M 1")
            state["connected"] = True
            state["seen"] = time.monotonic()


def serial_loop():
    """Read serial lines forever; reopen the port after errors or unplug."""
    buf = b""
    last_error = None
    while not stop.is_set():
        with link.lock:
            fd = link.fd
        if fd is None:
            try:
                fd = open_serial(link.path, link.baud)
            except (OSError, ValueError) as e:
                msg = str(e)
                if msg != last_error:
                    print(f"serial: cannot open {link.path}: {msg} (retrying)", flush=True)
                    last_error = msg
                with lock:
                    state["connected"] = False
                    state["temp"] = None
                    state["voltage"] = None
                    state["current"] = None
                    state["zcps"] = None
                stop.wait(1.0)
                continue
            last_error = None
            with link.lock:
                link.fd = fd
            buf = b""
            print(f"serial: opened {link.path} at {link.baud} baud", flush=True)

        try:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if ready:
                data = os.read(fd, 256)
                if not data:
                    raise OSError("port closed")
                buf += data
                if len(buf) > 4096:
                    buf = b""  # garbage without newlines
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    handle_line(raw.strip())
            with lock:
                if state["connected"] and time.monotonic() - state["seen"] > STALE_S:
                    state["connected"] = False
                    state["temp"] = None
                    state["voltage"] = None
                    state["current"] = None
                    state["zcps"] = None
        except OSError as e:
            with link.lock:
                link.fd = None
                try:
                    os.close(fd)
                except OSError:
                    pass
            with lock:
                state["connected"] = False
                state["temp"] = None
                state["voltage"] = None
                state["current"] = None
                state["zcps"] = None
            print(f"serial: {link.path} lost: {e} (retrying)", flush=True)
            buf = b""
            stop.wait(1.0)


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
                            "temp": state["temp"],
                            "voltage": state["voltage"],
                            "current": state["current"],
                            "zcps": state["zcps"],
                            "motor": state["motor"],
                            "connected": state["connected"],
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
            if not link.send("M 1\r\n" if on else "M 0\r\n"):
                self._send(503, b'{"error": "serial not connected"}', "application/json")
                return
            self._send(200, b'{"ok": true}', "application/json")
        else:
            self._send(404, b"not found")


def main():
    global link
    ap = argparse.ArgumentParser(description="Firmware telemetry dashboard over serial")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8001, help="HTTP port")
    ap.add_argument("--serial", default="/dev/ttyACM0", help="serial port to the STM32")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    link = Link(args.serial, args.baud)
    threading.Thread(target=serial_loop, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    print(f"Telemetry dashboard: http://{args.host}:{args.port} "
          f"(serial {args.serial} @ {args.baud})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
