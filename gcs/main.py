#!/usr/bin/env python3
"""Controller web dashboard over Bluetooth LE.

The STM32 controller talks to an ESP32 running ESP-AT. The ESP32 advertises
as "ESP-AT" and sends ASCII lines as Bluetooth LE notifications on
characteristic 0xC305 (notify) of service 0xA002:
  "THR <n>"    throttle potentiometer, raw 12-bit ADC code 0..4095
  "JX <n>"     thumbstick X potentiometer, raw 12-bit ADC code
  "JY <n>"     thumbstick Y potentiometer, raw 12-bit ADC code
  "BTN <0|1>"  thumbstick button, 1 = pressed
  "LBTN <0|1>" left button, 1 = pressed
  "RBTN <0|1>" right button, 1 = pressed

Needs the bleak library:  pip install bleak

Endpoints:
  GET  /          dashboard page
  GET  /events    controller data stream (Server-Sent Events, 10 Hz)
  GET  /devices   nearby Bluetooth LE devices (JSON; ?scan=1 starts a scan)
  POST /connect   {"address": "AA:BB:CC:DD:EE:FF"} connect to a device
  POST /disconnect disconnect and stop reconnecting

Usage:
  python3 gcs/main.py
  python3 gcs/main.py --port 8002
"""

import argparse
import asyncio
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
SERVICE_UUID = "0000a002-0000-1000-8000-00805f9b34fb"
CHAR_UUID = "0000c305-0000-1000-8000-00805f9b34fb"
RATE = 10.0        # state stream rate to the browser (Hz)
STALE_S = 2.0      # no telemetry line for this long -> report offline
SCAN_TIME = 4.0    # Bluetooth scan time in seconds
DATA_KEYS = ("thr", "jx", "jy", "btn", "lbtn", "rbtn")

lock = threading.Lock()
stop = threading.Event()
state = {"thr": None, "jx": None, "jy": None, "btn": None, "lbtn": None,
         "rbtn": None, "connected": False, "ble_connected": False,
         "device": None, "status": "", "seen": 0.0}
scan_state = {"busy": False, "devices": [], "error": None}

ble_loop = asyncio.new_event_loop()
conn_task = None
char_uuid = CHAR_UUID


def expand_uuid(value):
    """Accept a full UUID or a 16-bit hex value such as A002 or 0xC305."""
    text = value.strip().lower()
    if text.startswith("0x"):
        text = text[2:]
    if len(text) <= 8 and all(c in "0123456789abcdef" for c in text):
        return f"0000{text.zfill(8)}-0000-1000-8000-00805f9b34fb"
    return text


def clear_values_locked():
    for key in DATA_KEYS:
        state[key] = None


def handle_line(raw):
    line = raw.strip()
    tag, _, value = line.partition(" ")
    if tag in ("THR", "JX", "JY"):
        try:
            number = int(value)
        except ValueError:
            return
        if not 0 <= number <= 4095:
            return
        with lock:
            state[tag.lower()] = number
            state["connected"] = True
            state["seen"] = time.monotonic()
            if state["device"]:
                state["status"] = f"connected to {state['device']}"
    elif tag in ("BTN", "LBTN", "RBTN") and value in ("0", "1"):
        with lock:
            state[tag.lower()] = (value == "1")
            state["connected"] = True
            state["seen"] = time.monotonic()
            if state["device"]:
                state["status"] = f"connected to {state['device']}"


async def connection_loop(address):
    """Stay connected to one device and reconnect when the link drops."""
    pending = ""
    while True:
        disconnected = asyncio.Event()
        try:
            async with BleakClient(address, disconnected_callback=lambda *_: disconnected.set()) as client:
                with lock:
                    state["ble_connected"] = True
                    state["connected"] = False
                    state["seen"] = 0.0
                    clear_values_locked()
                    state["status"] = f"connected to {address}, waiting for controller data"

                def on_data(_char, data):
                    nonlocal pending
                    pending += data.decode("ascii", "replace")
                    if len(pending) > 4096:
                        pending = ""  # garbage without newlines
                    while "\n" in pending:
                        line, pending = pending.split("\n", 1)
                        handle_line(line.rstrip("\r"))

                await client.start_notify(char_uuid, on_data)
                await disconnected.wait()
                with lock:
                    state["status"] = f"{address}: disconnected, reconnecting"
        except asyncio.CancelledError:
            with lock:
                state["status"] = ""
            raise
        except Exception as e:  # bleak raises several error types
            with lock:
                state["status"] = f"{address}: {e} (retrying)"
        finally:
            with lock:
                state["ble_connected"] = False
                state["connected"] = False
                state["seen"] = 0.0
                clear_values_locked()
            pending = ""
        await asyncio.sleep(1.0)


async def connect_async(address):
    global conn_task
    if conn_task is not None and not conn_task.done():
        conn_task.cancel()
        try:
            await conn_task
        except (asyncio.CancelledError, Exception):
            pass
    with lock:
        state["device"] = address
        state["ble_connected"] = False
        state["connected"] = False
        state["seen"] = 0.0
        clear_values_locked()
        state["status"] = f"connecting to {address}"
    conn_task = asyncio.create_task(connection_loop(address))


async def disconnect_async():
    global conn_task
    if conn_task is not None and not conn_task.done():
        conn_task.cancel()
        try:
            await conn_task
        except (asyncio.CancelledError, Exception):
            pass
    conn_task = None
    with lock:
        state["device"] = None
        state["ble_connected"] = False
        state["connected"] = False
        state["seen"] = 0.0
        clear_values_locked()
        state["status"] = ""


async def scan_async():
    try:
        found = await BleakScanner.discover(timeout=SCAN_TIME)
        devices = [{"address": d.address, "name": d.name or ""} for d in found]
        devices.sort(key=lambda d: ((d["name"] or "\uffff").lower(), d["address"]))
        with lock:
            scan_state["devices"] = devices
            scan_state["error"] = None
    except Exception as e:
        with lock:
            scan_state["error"] = str(e)
    finally:
        with lock:
            scan_state["busy"] = False


def request_scan():
    with lock:
        if scan_state["busy"]:
            return
        scan_state["busy"] = True
        scan_state["error"] = None
    asyncio.run_coroutine_threadsafe(scan_async(), ble_loop)


def ble_thread_main():
    asyncio.set_event_loop(ble_loop)
    ble_loop.run_forever()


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

    def _read_json(self):
        try:
            length = int(self.headers.get("Content-Length", "0") or 0)
        except ValueError:
            length = 0
        body = self.rfile.read(length) if length > 0 else b""
        try:
            data = json.loads(body)
        except (ValueError, TypeError):
            return None
        return data if isinstance(data, dict) else None

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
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
                        if state["connected"] and time.monotonic() - state["seen"] > STALE_S:
                            state["connected"] = False
                            clear_values_locked()
                            if state["device"]:
                                state["status"] = f"connected to {state['device']}, no controller data"
                        data = json.dumps({
                            "thr": state["thr"],
                            "jx": state["jx"],
                            "jy": state["jy"],
                            "btn": state["btn"],
                            "lbtn": state["lbtn"],
                            "rbtn": state["rbtn"],
                            "connected": state["connected"],
                            "ble_connected": state["ble_connected"],
                            "device": state["device"],
                            "status": state["status"],
                        })
                    self.wfile.write(("data: " + data + "\n\n").encode())
                    self.wfile.flush()
                    time.sleep(1.0 / RATE)
            except OSError:
                pass  # client closed the stream
        elif path == "/devices":
            if "scan=1" in parsed.query:
                request_scan()
            with lock:
                data = {
                    "busy": scan_state["busy"],
                    "devices": list(scan_state["devices"]),
                    "error": scan_state["error"],
                }
            self._send(200, json.dumps(data).encode(), "application/json")
        else:
            self._send(404, b"not found")

    def do_POST(self):
        path = urlparse(self.path).path
        data = self._read_json()
        if path == "/connect":
            address = (data or {}).get("address")
            if not isinstance(address, str) or not address.strip():
                self._send(400, b"bad input")
                return
            asyncio.run_coroutine_threadsafe(connect_async(address.strip()), ble_loop)
            self._send(200, b'{"ok": true}', "application/json")
        elif path == "/disconnect":
            asyncio.run_coroutine_threadsafe(disconnect_async(), ble_loop)
            self._send(200, b'{"ok": true}', "application/json")
        else:
            self._send(404, b"not found")


def main():
    global char_uuid, BleakClient, BleakScanner
    ap = argparse.ArgumentParser(description="Controller web dashboard over Bluetooth LE")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8002, help="HTTP port")
    ap.add_argument("--service", default=SERVICE_UUID, help="service UUID or 16-bit hex value")
    ap.add_argument("--char", default=CHAR_UUID, help="notify characteristic UUID or 16-bit hex value")
    args = ap.parse_args()

    try:
        import bleak  # noqa: F401
    except ImportError:
        print("bleak is not installed: pip install bleak", file=sys.stderr)
        sys.exit(1)

    char_uuid = expand_uuid(args.char)
    _ = expand_uuid(args.service)
    from bleak import BleakClient, BleakScanner

    threading.Thread(target=ble_thread_main, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    print(f"Controller dashboard: http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
