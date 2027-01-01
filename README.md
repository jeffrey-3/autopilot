# Autopilot

Bare-metal firmware for the STM32WLE5CC, plus PC tools to test it and view data.

## Firmware

- `src/platform/` — clock, GPIO, UART, ADC, I2C, PWM, startup and linker script.
- `src/common/` — chip drivers (ICM45686 IMU, MS5611 barometer, SAM-M10Q GPS, ESP-AT Bluetooth) and math/PID helpers.
- `src/board/<target>/` — pin and peripheral setup for each board.
- `src/app/<target>/` — application code for each board:
  - `autopilot` — reads the IMU, barometer and ADC inputs and prints them on UART.
  - `bldc_open` — runs a BLDC motor open-loop and sends temperature, voltage and current on UART.
  - `controller` — reads the throttle pot (PA10), thumbstick pots (PB2/PB3) and three buttons (PA6, PA11, PA1). It sends this data over Bluetooth LE through an ESP32 running ESP-AT on USART1 (PB6/PB7). USART2 (PA2/PA3) is the status console.

Build and flash. All targets share `build/`, so clean first when you change target:

```
make clean && make TARGET=controller
make TARGET=controller flash
```

Without `TARGET`, the build uses `autopilot`. You can also flash with `make flash-cube` (STM32CubeProgrammer).

## PC tools

All are plain Python 3 web servers that print their URL on start.

- `simulator/` — 6DOF flying-wing simulator with a browser view (default port 8000):
  `python3 simulator/main.py`
- `telemetry/` — serial dashboard for the `bldc_open` board. Shows plots and has a motor button (default port 8001):
  `python3 telemetry/main.py --serial /dev/ttyACM0`
- `gcs/` — Bluetooth LE dashboard for the `controller` board. Scan, pick a device (MAC and name) in the dropdown, press Connect, then see throttle, joystick and button data (default port 8002):
  `.venv/bin/python gcs/main.py`

`gcs/` needs the `bleak` library (`pip install bleak`). The other tools use only the Python standard library.
