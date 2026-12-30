"""Minimal 6DOF flight simulator core for a flying-wing RC aircraft.

Body frame: x forward, y right, z down (NED). World frame: NED.
SI units, angles in radians. No dependencies.

State: NED position, body velocity (u, v, w), attitude quaternion
(body -> NED), body rates (p, q, r), elevon deflections, throttle.

Elevon command: -1..+1, positive = trailing edge UP.
Inputs: left elevon, right elevon, throttle (0..1).
"""

import math

G = 9.81
RHO = 1.225

# Aircraft parameters: small flying wing, ~1.2 m span, 1 kg, cruise ~18 m/s.
AIRCRAFT = {
    # Mass and inertia (kg, kg*m^2)
    "mass": 1.0,
    "ixx": 0.08,
    "iyy": 0.025,
    "izz": 0.10,
    # Wing geometry (m, m^2)
    "wing_area": 0.28,
    "wing_span": 1.2,
    "mean_chord": 0.28,
    # Lift: CL = cl0 + cl_alpha*alpha + cl_q*q_hat + cl_elevon*de
    "cl0": 0.10,
    "cl_alpha": 4.0,
    "cl_q": 3.0,
    "cl_elevon": -0.30,
    # Drag polar: CD = cd0 + cd_k*CL^2
    "cd0": 0.025,
    "cd_k": 0.08,
    # Side force: CY = cy_beta*beta
    "cy_beta": -0.30,
    # Roll: Cl = cl_beta*beta + cl_p*p_hat + cl_da*da
    "cl_beta": -0.05,
    "cl_p": -0.45,
    "cl_da": 0.10,
    # Pitch: Cm = cm0 + cm_alpha*alpha + cm_q*q_hat + cm_elevon*de
    "cm0": 0.008,
    "cm_alpha": -0.40,
    "cm_q": -8.0,
    "cm_elevon": 0.25,
    # Yaw: Cn = cn_beta*beta + cn_r*r_hat
    "cn_beta": 0.06,
    "cn_r": -0.15,
    # Propulsion: thrust = max_thrust * throttle, first-order lag (N, s)
    "max_thrust": 8.0,
    "motor_tau": 0.20,
    # Elevon servo: max deflection (rad) and first-order lag (s)
    "elevon_max": 0.44,
    "elevon_tau": 0.06,
    # Initial state: just after a hand launch (thrown along the nose, nose up)
    "initial_speed": 13.0,                 # m/s
    "initial_altitude": 1.5,               # m
    "initial_pitch": math.radians(10.0),   # rad
    "initial_throttle": 0.50,
}


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _qrot(q, v):
    """Rotate vector v by quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


class Sim:
    def __init__(self, params=None):
        self.p = dict(AIRCRAFT if params is None else params)
        self.crashes = 0
        self.reset()

    def reset(self):
        p = self.p
        self.t = 0.0
        self.pos = [0.0, 0.0, -p["initial_altitude"]]
        self.vel = [p["initial_speed"], 0.0, 0.0]  # body frame (u, v, w)
        # Hand launch: aircraft released at initial pitch, velocity along the nose
        half = 0.5 * p["initial_pitch"]
        self.quat = (math.cos(half), 0.0, math.sin(half), 0.0)  # body -> NED
        self.rates = [0.0, 0.0, 0.0]               # p, q, r (rad/s)
        self.cmd = [0.0, 0.0, p["initial_throttle"]]  # left, right, throttle
        self.elevon = [0.0, 0.0]                   # actual deflection (rad)
        self.throttle = p["initial_throttle"]      # actual throttle (0..1)

    def command(self, left, right, throttle):
        """Set elevon commands (-1..1, up positive) and throttle (0..1)."""
        self.cmd[0] = max(-1.0, min(1.0, float(left)))
        self.cmd[1] = max(-1.0, min(1.0, float(right)))
        self.cmd[2] = max(0.0, min(1.0, float(throttle)))

    def step(self, dt):
        """Advance the state by dt seconds (semi-implicit Euler)."""
        p = self.p

        # Actuator lag: elevons and motor approach their commands.
        k_el = min(1.0, dt / p["elevon_tau"])
        self.elevon[0] += (self.cmd[0] * p["elevon_max"] - self.elevon[0]) * k_el
        self.elevon[1] += (self.cmd[1] * p["elevon_max"] - self.elevon[1]) * k_el
        k_m = min(1.0, dt / p["motor_tau"])
        self.throttle += (self.cmd[2] - self.throttle) * k_m

        u, v, w = self.vel
        p_rate, q_rate, r_rate = self.rates
        V = math.sqrt(u * u + v * v + w * w)
        V_safe = max(V, 0.1)
        alpha = math.atan2(w, u)
        beta = math.asin(max(-1.0, min(1.0, v / V_safe)))

        # Air data and non-dimensional rates.
        qbar = 0.5 * RHO * V * V
        S, b, c = p["wing_area"], p["wing_span"], p["mean_chord"]
        de = 0.5 * (self.elevon[0] + self.elevon[1])  # symmetric: pitch
        da = 0.5 * (self.elevon[1] - self.elevon[0])  # differential: roll
        p_hat = p_rate * b / (2.0 * V_safe)
        q_hat = q_rate * c / (2.0 * V_safe)
        r_hat = r_rate * b / (2.0 * V_safe)

        # Aerodynamic coefficients.
        CL = p["cl0"] + p["cl_alpha"] * alpha + p["cl_q"] * q_hat + p["cl_elevon"] * de
        CD = p["cd0"] + p["cd_k"] * CL * CL
        CY = p["cy_beta"] * beta
        Cl = p["cl_beta"] * beta + p["cl_p"] * p_hat + p["cl_da"] * da
        Cm = p["cm0"] + p["cm_alpha"] * alpha + p["cm_q"] * q_hat + p["cm_elevon"] * de
        Cn = p["cn_beta"] * beta + p["cn_r"] * r_hat

        # Aero forces in body axes (small-beta approximation).
        lift = qbar * S * CL
        drag = qbar * S * CD
        side = qbar * S * CY
        ca, sa = math.cos(alpha), math.sin(alpha)
        fx_aero = -drag * ca + lift * sa
        fy_aero = side
        fz_aero = -lift * ca - drag * sa

        # Thrust and gravity (gravity rotated from world into body).
        thrust = p["max_thrust"] * self.throttle
        q = self.quat
        gx, gy, gz = _qrot((q[0], -q[1], -q[2], -q[3]), (0.0, 0.0, G))
        m = p["mass"]
        fx = thrust + fx_aero + m * gx
        fy = fy_aero + m * gy
        fz = fz_aero + m * gz

        # Translational acceleration (body frame).
        u_dot = fx / m - (q_rate * w - r_rate * v)
        v_dot = fy / m - (r_rate * u - p_rate * w)
        w_dot = fz / m - (p_rate * v - q_rate * u)

        # Aero moments and rotational acceleration (diagonal inertia).
        l_mom = qbar * S * b * Cl
        m_mom = qbar * S * c * Cm
        n_mom = qbar * S * b * Cn
        ixx, iyy, izz = p["ixx"], p["iyy"], p["izz"]
        p_dot = (l_mom + (iyy - izz) * q_rate * r_rate) / ixx
        q_dot = (m_mom + (izz - ixx) * r_rate * p_rate) / iyy
        r_dot = (n_mom + (ixx - iyy) * p_rate * q_rate) / izz

        # Integrate rates and velocities.
        p_rate += p_dot * dt
        q_rate += q_dot * dt
        r_rate += r_dot * dt
        u += u_dot * dt
        v += v_dot * dt
        w += w_dot * dt
        self.rates = [p_rate, q_rate, r_rate]
        self.vel = [u, v, w]

        # Integrate attitude quaternion: q_dot = 0.5 * q (x) omega_body.
        qw, qx, qy, qz = self.quat
        dqw, dqx, dqy, dqz = _qmul((qw, qx, qy, qz), (0.0, p_rate, q_rate, r_rate))
        qw += 0.5 * dqw * dt
        qx += 0.5 * dqx * dt
        qy += 0.5 * dqy * dt
        qz += 0.5 * dqz * dt
        norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        self.quat = (qw / norm, qx / norm, qy / norm, qz / norm)

        # Integrate position in NED.
        vx, vy, vz = _qrot(self.quat, (u, v, w))
        self.pos[0] += vx * dt
        self.pos[1] += vy * dt
        self.pos[2] += vz * dt
        self.t += dt

        # Ground contact: reset (z is down, so z >= 0 is at or below ground).
        if self.pos[2] >= 0.0:
            self.crashes += 1
            self.reset()

    def snapshot(self):
        """JSON-ready view of the state for the browser."""
        w, x, y, z = self.quat
        roll = math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))))
        yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        u, v, wv = self.vel
        V = math.sqrt(u * u + v * v + wv * wv)
        alpha = math.degrees(math.atan2(wv, u))
        beta = math.degrees(math.asin(max(-1.0, min(1.0, v / max(V, 1e-6)))))
        em = self.p["elevon_max"]
        return {
            "t": round(self.t, 3),
            "pos": [round(c, 3) for c in self.pos],
            "quat": [round(c, 6) for c in self.quat],
            "euler": [round(roll, 2), round(pitch, 2), round(yaw, 2)],
            "rates": [round(math.degrees(r), 2) for r in self.rates],
            "airspeed": round(V, 2),
            "alpha": round(alpha, 2),
            "beta": round(beta, 2),
            "altitude": round(-self.pos[2], 2),
            "throttle": round(self.throttle, 3),
            "elevons": [round(self.elevon[0] / em, 3), round(self.elevon[1] / em, 3)],
            "crashes": self.crashes,
        }
