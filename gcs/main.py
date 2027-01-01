#!/usr/bin/env python3
"""View Bluetooth LE data from the controller.

The STM32 controller talks to an ESP32 running ESP-AT firmware. The ESP32
advertises as "ESP-AT" and sends data (for example "THR 3") as Bluetooth LE
notifications on characteristic 0xC305 (notify) of service 0xA002.

Needs the bleak library:  pip install bleak

Usage:
  python3 gcs/main.py                     connect to the device named ESP-AT
  python3 gcs/main.py --address AA:BB:..  connect to one Bluetooth address
  python3 gcs/main.py --scan              list nearby Bluetooth LE devices
"""

import argparse
import asyncio
import sys
import time

SERVICE_UUID = "0000a002-0000-1000-8000-00805f9b34fb"
CHAR_UUID = "0000c305-0000-1000-8000-00805f9b34fb"


def expand_uuid(value):
    """Accept a full UUID or a 16-bit hex value such as A002 or 0xC305."""
    text = value.strip().lower()
    if text.startswith("0x"):
        text = text[2:]
    if len(text) <= 8 and all(c in "0123456789abcdef" for c in text):
        return f"0000{text.zfill(8)}-0000-1000-8000-00805f9b34fb"
    return text


async def scan():
    from bleak import BleakScanner

    devices = await BleakScanner.discover(timeout=5.0)
    for dev in devices:
        print(f"{dev.address}  {dev.name or '(no name)'}")


async def find_by_name(name, timeout):
    from bleak import BleakScanner

    devices = await BleakScanner.discover(timeout=timeout)
    for dev in devices:
        if dev.name and dev.name.lower() == name.lower():
            return dev
    return None


async def run(args):
    from bleak import BleakClient

    service_uuid = expand_uuid(args.service)
    char_uuid = expand_uuid(args.char)

    while True:
        try:
            if args.address:
                device = args.address
            else:
                device = await find_by_name(args.name, args.scan_time)
                if device is None:
                    print(f"ble: device '{args.name}' not found, retrying", flush=True)
                    await asyncio.sleep(1.0)
                    continue

            disconnected = asyncio.Event()

            def on_disconnect(*_):
                disconnected.set()

            async with BleakClient(device, disconnected_callback=on_disconnect) as client:
                print(f"ble: connected to {device}", flush=True)

                pending = ""

                def on_data(_char, data):
                    nonlocal pending
                    pending += data.decode("ascii", "replace")
                    while "\n" in pending:
                        line, pending = pending.split("\n", 1)
                        print(f"{time.strftime('%H:%M:%S')} {line.rstrip(chr(13))}", flush=True)

                await client.start_notify(char_uuid, on_data)
                print(f"ble: listening on {char_uuid}", flush=True)
                await disconnected.wait()
                print("ble: disconnected, reconnecting", flush=True)
        except asyncio.CancelledError:
            raise
        except Exception as e:  # bleak raises several error types
            print(f"ble: {e} (retrying)", flush=True)
            await asyncio.sleep(1.0)


def main():
    ap = argparse.ArgumentParser(description="View Bluetooth LE data from the controller")
    ap.add_argument("--name", default="ESP-AT", help="Bluetooth device name (default: ESP-AT)")
    ap.add_argument("--address", default=None, help="Bluetooth address (skips the name search)")
    ap.add_argument("--service", default=SERVICE_UUID, help="service UUID or 16-bit hex value")
    ap.add_argument("--char", default=CHAR_UUID, help="notify characteristic UUID or 16-bit hex value")
    ap.add_argument("--scan-time", type=float, default=5.0, help="scan time in seconds")
    ap.add_argument("--scan", action="store_true", help="list nearby Bluetooth LE devices and exit")
    args = ap.parse_args()

    try:
        import bleak  # noqa: F401
    except ImportError:
        print("bleak is not installed: pip install bleak", file=sys.stderr)
        sys.exit(1)

    try:
        if args.scan:
            asyncio.run(scan())
        else:
            asyncio.run(run(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
