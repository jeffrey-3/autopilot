# Flying-wing 6DOF simulator

Minimal 6DOF rigid-body flight simulator for a flying-wing RC aircraft.
It exists to test GNC algorithms. Python standard library only. No dependencies.

## Run

    python3 simulator/main.py

Open http://127.0.0.1:8000 (use `--port N` to change the port).

## Controls

- **Mouse**: elevons. Screen center = neutral. Right = roll right, down = pitch up.
  Full deflection at 25% of the smaller screen side from the center.
- **W / S**: throttle up / down.
- **R**: reset to the hand-launch state and set throttle to 50%.

Ground contact resets the aircraft to the hand-launch state and counts a crash.
The hand-launch state: 1.5 m altitude, 13 m/s, 10 degrees nose up, wings level,
elevons neutral, 50% throttle. Velocity is along the nose.

## Files

- `sim.py` - 6DOF model, aircraft parameters, `Sim.step(dt)`.
- `main.py` - physics thread (500 Hz), HTTP server, state stream (30 Hz),
  input and reset endpoints.
- `index.html` - first-person canvas view, HUD, mouse and keyboard input.

## Model

- Frames: body x forward, y right, z down. World NED. SI units, radians.
- State: NED position, body velocity, attitude quaternion, body rates.
- Inputs: left elevon, right elevon (-1..1, positive = trailing edge up),
  throttle (0..1). Elevon mixing: symmetric part = pitch, differential = roll.
- Forces: thrust, gravity, lift, drag, side force. Moments: roll, pitch, yaw.
- Integrator: semi-implicit Euler at 500 Hz. Actuators have first-order lag.
- Parameters are in `AIRCRAFT` in `sim.py`: mass, inertia, wing geometry,
  linear aero derivatives, thrust, actuator limits, initial state.

Not included yet: sensors, wind, UART / hardware in the loop.

## GNC hook

`Sim.command(left, right, throttle)` sets the inputs. `Sim.step(dt)` advances
the state. `Sim.snapshot()` returns the full state. A GNC block can call these
directly in Python; the HTTP layer is not required.
