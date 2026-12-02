"""
sim.py - Mecanum drivebase physics + control (no UI, no I/O).

Python port of the original sim.js. Same model, same constants, same units.

Model summary
 - Chassis: planar rigid body (x, y, theta), fixed-step integration (default 4 kHz).
 - Rollers: floor force acts only along each wheel's contact-roller axis (+/-45 deg).
     slip s = v_contact.a - r*w*a_x
     F = -mu(s)*N*tanh(s / VS),  mu(s) = muk + (mus - muk)*exp(-|s| / 0.08)
 - Motors: brushed DC, L di/dt = d*V_bus - R i - Ke*G*w (implicit Euler).
 - Wheel: J w' = eta G Kt i - r F a_x - rolling resistance - viscous loss
          (stiff friction term integrated implicitly).
 - Load transfer from body-frame acceleration and CG height.
 - Walls: chassis corners vs. room walls, spring-damper + Coulomb friction.
 - Control (100 Hz): pose controller -> accel-limited body velocity ->
          mecanum inverse kinematics -> per-wheel PI (+feed-forward) or open-loop,
          with duty clamped to respect the current limit.
 - Odometry, two sources (both always integrated; `odom_source` picks which one drives
   navigation and the drift readouts):
     'encoder'   forward kinematics from the drive motors' wheel encoders (slip shows up as drift)
     'deadwheel' three free-rolling pods on the chassis that feel only body translation
                 and rotation, never motor torque (two parallel pods + one perpendicular pod)

Coordinates: world x right, y up, origin at the room's lower-left corner.
Body frame: +x forward, +y left. Wheels ordered FL, FR, RL, RR.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

# ----------------------------------------------------------------- constants

def clamp(v: float, a: float, b: float) -> float:
    return a if v < a else b if v > b else v


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def js_round(x: float) -> int:
    """Math.round semantics (half rounds up), used so step counts match the JS original."""
    return int(math.floor(x + 0.5))


H2 = math.sqrt(0.5)
WHEELS = ["FL", "FR", "RL", "RR"]
# Sign of (x, y) position for each wheel in the body frame.
WHEEL_POS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
# Unit vector of each wheel's ground-contact roller axis (X configuration).
ROLLER_AXIS = [(H2, -H2), (H2, H2), (H2, H2), (H2, -H2)]

# User-adjustable parameters and their defaults.
BASE: Dict[str, float] = dict(m=15, h=0.08, mus=0.9, muk=0.65, Vbat=12.6, G=13.7,
                              Ilim=20, alim=4, vmax=1.5, room=4)

# Fixed hardware parameters (SI units).
HARDWARE: Dict[str, float] = dict(
    lx=0.168,   # half wheelbase (m)
    ly=0.2,     # half track (m)
    r=0.048,    # wheel radius (m)
    Rbat=0.03,  # battery internal resistance (ohm)
    eta=0.9,    # gearbox efficiency
    Ke=0.0191,  # back-EMF constant = Kt (V*s/rad, N*m/A)
    R=0.6,      # motor winding resistance (ohm)
    L=0.0006,   # motor inductance (H)
    Jr=2e-6,    # rotor inertia (kg*m^2)
    Jw=3e-4,    # wheel inertia (kg*m^2)
    bm=1e-5,    # motor viscous loss (N*m*s/rad)
    crr=0.015,  # rolling resistance coefficient
    BX=0.23,    # collision half-length (m)
    BY=0.235,   # collision half-width (m)
    # External dead-wheel pods (free-rolling, not driven). Positions in the body frame.
    dw_yl=0.12,   # left parallel pod: lateral offset (m), measures forward speed
    dw_yr=-0.12,  # right parallel pod: lateral offset (m), measures forward speed
    dw_xp=-0.12,  # perpendicular pod: longitudinal offset (m), measures lateral speed
    dw_scale=1.0, # pod calibration: 1.0 = perfect; 1.01 = 1 % over-reading
)

PRESETS: Dict[str, Dict[str, float]] = {
    "base": BASE,
    "slick": dict(mus=0.35, muk=0.22),
    "aggr": dict(alim=12, vmax=2.2, Ilim=60),
    "heavy": dict(m=35, h=0.25),
}

# alim at or above this value means "no acceleration limit".
ALIM_OFF = 12

# Routes in normalized room coordinates [u, v, heading deg].
ROUTES: Dict[str, Dict[str, Any]] = {
    "star": {
        "name": "Five-point star",
        "pts": [[0.5 + 0.5 * math.cos(a), 0.5 + 0.5 * math.sin(a), 0]
                for a in (math.pi / 2 + k * 2 * math.pi / 5 for k in [0, 2, 4, 1, 3])],
    },
    "perimeter": {"name": "Perimeter, fixed heading (strafes)",
                  "pts": [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]},
    "diamond": {"name": "Diamond while turning",
                "pts": [[0.5, 0, 0], [1, 0.5, 90], [0.5, 1, 180], [0, 0.5, 270]]},
    "zigzag": {"name": "Lawn-mower sweep",
               "pts": [[0, 0, 0], [1, 0, 0], [1, 0.25, 0], [0, 0.25, 0], [0, 0.5, 0], [1, 0.5, 0],
                       [1, 0.75, 0], [0, 0.75, 0], [0, 1, 0], [1, 1, 0]]},
}


# --------------------------------------------------------------- state

class State:
    """Mutable physical state. Lists are per wheel in FL, FR, RL, RR order."""

    def __init__(self, P: Dict[str, float]):
        z = lambda: [0.0, 0.0, 0.0, 0.0]
        self.x = P["room"] / 2
        self.y = P["room"] / 2
        self.th = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.w = 0.0
        self.wh = z()   # wheel angular speed (rad/s)
        self.i = z()    # motor current (A)
        self.d = z()    # duty cycle [-1, 1]
        self.sl = z()   # roller-axis slip velocity (m/s)
        self.F = z()    # floor friction force along roller axis (N)
        self.N = z()    # normal load (N)
        self.I = z()    # PI integrator per wheel
        self.axf = 0.0  # filtered body-frame acceleration
        self.ayf = 0.0
        self.vbus = P["Vbat"]
        self.ib = 0.0   # battery current (A)
        self.dist = 0.0
        self.E = 0.0    # energy (J)
        self.t = 0.0
        self.pk = 0.0   # peak motor current (A)
        self.hit = -9.0 # last wall-contact time (s)
        self.n = 0      # control tick counter (for trail decimation)
        # Encoder odometry estimate and start point.
        self.ox = self.x0 = self.x
        self.oy = self.y0 = self.y
        self.oth = 0.0
        # Dead-wheel odometry estimate.
        self.dwx = self.x
        self.dwy = self.y
        self.dwth = 0.0


# ---------------------------------------------------------------- sim

class Sim:
    """
    Usage:
        sim = Sim(params={"m": 20}, dt=1/4000, control_period=0.01, log_seconds=10)
        sim.set_route("perimeter")
        sim.advance(1/60)        # real-time pacing for a render loop
        sim.run(5)               # simulate 5 s as fast as possible
    """

    VS = 0.03          # slip velocity scale for tanh friction (m/s)
    SLIP = 0.05        # slip threshold for "slipping" flag (m/s)
    TRAIL_EVERY = 3    # record a trail point every N control ticks
    TRAIL_MAX = 4000

    def __init__(self, params: Optional[Dict[str, float]] = None, dt: float = 1 / 4000,
                 control_period: float = 0.01, log_seconds: Optional[float] = 10):
        self.P: Dict[str, float] = {**HARDWARE, **BASE, **(params or {})}
        self.dt = dt or 1 / 4000
        self.CT = control_period or 0.01
        self.ctrl_steps = max(1, js_round(self.CT / self.dt))
        self.log_seconds = 10 if log_seconds is None else log_seconds

        self.mode = "route"        # 'route' | 'click' | 'manual'
        self.route = "star"
        self.nav = "odom"          # 'odom' | 'truth'
        self.odom_source = "encoder"  # 'encoder' | 'deadwheel'
        self.loop = "pi"           # 'pi' | 'open'
        self.field_centric = False
        self.target: Optional[Dict[str, float]] = None  # {x, y, th} for 'click' mode
        # Manual input, each in [-1, 1]: forward, left, rotate (CCW).
        self.input = {"forward": 0.0, "left": 0.0, "rotate": 0.0}

        # Sequence counters never reset, so clients can ask for "anything new".
        # `epoch` bumps whenever the trail/log is cleared, telling clients to start over.
        self.log_seq = 0
        self.trail_seq = 0
        self.epoch = 0
        self.wpi = 0
        self._acc = 0.0
        self._ctr = 0
        self.reset()

    # ------------------------------------------------------------- setup

    def reset(self) -> None:
        self.S = State(self.P)
        self.log: List[Dict[str, Any]] = []
        self.trail: List[tuple] = []   # (seq, x, y, ex, ey, dwx, dwy)
        self.wpi = 0
        self.cmd = {"x": 0.0, "y": 0.0, "w": 0.0}
        self.tw = [0.0, 0.0, 0.0, 0.0]
        self._ctr = 0
        self._acc = 0.0
        self.epoch += 1

    def set_params(self, p: Dict[str, float]) -> None:
        """Update one or more parameters. Handles room resizing safely."""
        self.P.update(p)
        if "room" in p:
            S, R = self.S, self.P["room"]
            S.x = clamp(S.x, 0.4, R - 0.4)
            S.y = clamp(S.y, 0.4, R - 0.4)
            self.reset_odometry()
            self.trail = []
            self.target = None
            self.epoch += 1

    def apply_preset(self, name: str) -> None:
        self.set_params({**BASE, **PRESETS[name]})

    def set_mode(self, m: str) -> None:
        self.mode = m
        if m == "click" and self.target is None:
            self.target = {"x": self.S.x, "y": self.S.y, "th": self.S.th}

    def set_route(self, r: str) -> None:
        self.route = r
        self.wpi = 0
        self.set_mode("route")

    def set_nav(self, n: str) -> None:
        self.nav = n

    def set_odom_source(self, src: str) -> None:
        self.odom_source = src

    def reset_odometry(self) -> None:
        """Zero the drift on both odometry estimates by snapping them to the true pose now."""
        S = self.S
        S.ox, S.oy, S.oth = S.x, S.y, S.th
        S.dwx, S.dwy, S.dwth = S.x, S.y, S.th

    def odom_est(self) -> Dict[str, float]:
        """Pose estimate from the selected odometry source."""
        S = self.S
        if self.odom_source == "deadwheel":
            return {"x": S.dwx, "y": S.dwy, "th": S.dwth}
        return {"x": S.ox, "y": S.oy, "th": S.oth}

    def set_loop(self, l: str) -> None:
        self.loop = l
        self.S.I = [0.0, 0.0, 0.0, 0.0]

    def go_to(self, x: float, y: float, th: Optional[float] = None) -> None:
        """Send the robot to (x, y) in world metres; keeps heading snapped to 90 deg."""
        R = self.P["room"]
        if th is None:
            if self.mode == "click" and self.target:
                th = self.target["th"]
            else:
                th = js_round(self.S.th / (math.pi / 2)) * math.pi / 2
        self.target = {"x": clamp(x, 0.3, R - 0.3), "y": clamp(y, 0.3, R - 0.3), "th": th}
        self.set_mode("click")

    def waypoint(self, p: List[float]) -> Dict[str, float]:
        """World-frame waypoint from a normalized route point."""
        mg, R = 0.45, self.P["room"]
        return {"x": mg + p[0] * (R - 2 * mg), "y": mg + p[1] * (R - 2 * mg), "th": p[2] * math.pi / 180}

    def route_waypoints(self) -> List[Dict[str, float]]:
        return [self.waypoint(p) for p in ROUTES[self.route]["pts"]]

    def active_waypoint_index(self) -> int:
        return self.wpi % len(ROUTES[self.route]["pts"])

    # -------------------------------------------------------- simulation

    def advance(self, seconds: float, max_steps: int = 12000) -> int:
        """Advance by `seconds` of simulated time (accumulates sub-step remainders)."""
        self._acc += seconds
        n = 0
        while self._acc >= self.dt and n < max_steps:
            self.step(self.dt)
            self._acc -= self.dt
            n += 1
        return n

    def run(self, seconds: float) -> None:
        """Run for `seconds` without real-time pacing (for headless use)."""
        n = js_round(seconds / self.dt)
        for _ in range(n):
            self.step(self.dt)

    def controller(self) -> None:
        P, S, CT = self.P, self.S, self.CT
        k = P["lx"] + P["ly"]
        wmax = P["vmax"] / k
        vx = vy = w = 0.0

        if self.mode == "manual":
            f = clamp(self.input["forward"], -1, 1)
            l = clamp(self.input["left"], -1, 1)
            r = clamp(self.input["rotate"], -1, 1)
            w = r * wmax * 0.6
            if self.field_centric:
                gx, gy = -l * P["vmax"], f * P["vmax"]
                c, s = math.cos(S.th), math.sin(S.th)
                vx, vy = c * gx + s * gy, -s * gx + c * gy
            else:
                vx, vy = f * P["vmax"], l * P["vmax"]
        else:
            if self.nav == "odom":
                pose = self.odom_est()
            else:
                pose = {"x": S.x, "y": S.y, "th": S.th}
            pts = ROUTES[self.route]["pts"]
            tg = self.target if self.mode == "click" else self.waypoint(pts[self.wpi % len(pts)])
            if tg:
                ex, ey = tg["x"] - pose["x"], tg["y"] - pose["y"]
                d = math.hypot(ex, ey)
                eth = wrap(tg["th"] - pose["th"])
                ae = P["alim"] if P["alim"] < ALIM_OFF else 8
                sp = min(P["vmax"], 2.2 * d, math.sqrt(2 * 0.8 * ae * d))
                gx = ex / d * sp if d > 1e-6 else 0.0
                gy = ey / d * sp if d > 1e-6 else 0.0
                c, s = math.cos(pose["th"]), math.sin(pose["th"])
                vx, vy = c * gx + s * gy, -s * gx + c * gy
                w = clamp(3.5 * eth, -wmax * 0.6, wmax * 0.6)
                if d < 0.05 and abs(eth) < 0.06 and self.mode == "route":
                    self.wpi = (self.wpi + 1) % len(pts)

        # Acceleration (slew-rate) limit on the commanded body velocity.
        if P["alim"] < ALIM_OFF:
            c = self.cmd
            dx, dy = vx - c["x"], vy - c["y"]
            dm = math.hypot(dx, dy)
            lim = P["alim"] * CT
            if dm > lim:
                c["x"] += dx / dm * lim
                c["y"] += dy / dm * lim
            else:
                c["x"], c["y"] = vx, vy
            wl = P["alim"] / k * CT
            c["w"] += clamp(w - c["w"], -wl, wl)
        else:
            self.cmd = {"x": vx, "y": vy, "w": w}

        # Inverse kinematics -> wheel speed targets, desaturated to free speed.
        tw, cmd = self.tw, self.cmd
        mx = 0.0
        for i in range(4):
            px = WHEEL_POS[i][0] * P["lx"]
            py = WHEEL_POS[i][1] * P["ly"]
            a = ROLLER_AXIS[i]
            tw[i] = ((cmd["x"] - cmd["w"] * py) * a[0] + (cmd["y"] + cmd["w"] * px) * a[1]) / (P["r"] * a[0])
            mx = max(mx, abs(tw[i]))
        lim = 0.95 * P["Vbat"] / (P["Ke"] * P["G"])
        if mx > lim:
            for i in range(4):
                tw[i] *= lim / mx

        # Per-wheel velocity loop with current-limit duty clamp.
        wf = S.vbus / (P["Ke"] * P["G"])
        for i in range(4):
            e = tw[i] - S.wh[i]
            d = tw[i] / wf
            if self.loop == "pi":
                d += 0.02 * e + S.I[i]
            wm = P["G"] * S.wh[i]
            lo = max(-1.0, (P["Ke"] * wm - P["Ilim"] * P["R"]) / S.vbus)
            hi = max(lo, min(1.0, (P["Ke"] * wm + P["Ilim"] * P["R"]) / S.vbus))
            dc = clamp(clamp(d, lo, hi), -1, 1)
            if self.loop == "pi" and dc == d:
                S.I[i] = clamp(S.I[i] + 0.5 * e * CT, -0.5, 0.5)
            S.d[i] = dc

    def step(self, dt: float) -> None:
        P, S, VS = self.P, self.S, self.VS
        c, s = math.cos(S.th), math.sin(S.th)
        vbx = c * S.vx + s * S.vy
        vby = -s * S.vx + c * S.vy
        w = S.w
        mg = P["m"] * 9.81
        J = P["Jw"] + P["G"] * P["G"] * P["Jr"]
        Fx = Fy = M = Ib = 0.0

        for i in range(4):
            px = WHEEL_POS[i][0] * P["lx"]
            py = WHEEL_POS[i][1] * P["ly"]
            a = ROLLER_AXIS[i]
            # Normal load with longitudinal and lateral load transfer.
            N = max(0.0, mg / 4 - WHEEL_POS[i][0] * P["m"] * S.axf * P["h"] / (4 * P["lx"])
                    - WHEEL_POS[i][1] * P["m"] * S.ayf * P["h"] / (4 * P["ly"]))
            # Contact-point velocity and slip along the roller axis.
            vcx = vbx - w * py
            vcy = vby + w * px
            sl = vcx * a[0] + vcy * a[1] - P["r"] * S.wh[i] * a[0]
            mu = P["muk"] + (P["mus"] - P["muk"]) * math.exp(-abs(sl) / 0.08)
            th = math.tanh(sl / VS)
            F = -N * mu * th
            S.N[i] = N
            S.sl[i] = sl
            S.F[i] = F
            fx, fy = F * a[0], F * a[1]
            Fx += fx
            Fy += fy
            M += px * fy - py * fx
            # Motor electrical (implicit).
            wm = P["G"] * S.wh[i]
            S.i[i] = (S.i[i] + dt / P["L"] * (S.d[i] * S.vbus - P["Ke"] * wm)) / (1 + dt * P["R"] / P["L"])
            Ib += S.d[i] * S.i[i]
            # Wheel rotational dynamics (implicit in the stiff friction term).
            K = N * mu * (1 - th * th) * P["r"] * P["r"] * a[0] * a[0] / VS
            Q = (P["G"] * P["eta"] * P["Ke"] * S.i[i] - P["r"] * fx
                 - P["crr"] * N * P["r"] * math.tanh(S.wh[i] / 0.5) - P["bm"] * P["G"] * P["G"] * S.wh[i])
            S.wh[i] += dt * Q / (J + dt * K)
            S.pk = max(S.pk, abs(S.i[i]))

        # Body forces to world frame, then wall contacts at the chassis corners.
        Wx = c * Fx - s * Fy
        Wy = s * Fx + c * Fy
        BX, BY, room = P["BX"], P["BY"], P["room"]
        for bx, by in ((BX, BY), (BX, -BY), (-BX, BY), (-BX, -BY)):
            rx = c * bx - s * by
            ry = s * bx + c * by
            qx, qy = S.x + rx, S.y + ry
            ux = S.vx - w * ry
            uy = S.vy + w * rx
            for d, nx, ny in ((-qx, 1, 0), (qx - room, -1, 0), (-qy, 0, 1), (qy - room, 0, -1)):
                if d <= 0:
                    continue
                vn = ux * nx + uy * ny
                vt = -ux * ny + uy * nx
                Fn = max(0.0, 3e4 * d - 400 * vn)
                Ft = -0.3 * Fn * math.tanh(vt / 0.01)
                fx = Fn * nx - Ft * ny
                fy = Fn * ny + Ft * nx
                Wx += fx
                Wy += fy
                M += rx * fy - ry * fx
                S.hit = S.t

        # Rigid-body integration (semi-implicit Euler).
        Iz = P["m"] * ((2 * BX) ** 2 + (2 * BY) ** 2) / 12
        ax, ay = Wx / P["m"], Wy / P["m"]
        S.vx += ax * dt
        S.vy += ay * dt
        S.w += M / Iz * dt
        dx, dy = S.vx * dt, S.vy * dt
        S.x += dx
        S.y += dy
        S.th += S.w * dt
        S.dist += math.hypot(dx, dy)
        # Filtered body-frame acceleration (drives load transfer).
        f = min(1.0, dt / 0.02)
        S.axf += (c * ax + s * ay - S.axf) * f
        S.ayf += (-s * ax + c * ay - S.ayf) * f
        # Battery.
        S.ib = Ib
        S.vbus = P["Vbat"] - P["Rbat"] * Ib
        S.E += S.vbus * Ib * dt
        # Wheel odometry (forward kinematics).
        q, r4 = S.wh, P["r"] / 4
        ovx = r4 * (q[0] + q[1] + q[2] + q[3])
        ovy = r4 * (-q[0] + q[1] + q[2] - q[3])
        ow = r4 / (P["lx"] + P["ly"]) * (-q[0] + q[1] - q[2] + q[3])
        oc, os_ = math.cos(S.oth), math.sin(S.oth)
        S.ox += (oc * ovx - os_ * ovy) * dt
        S.oy += (os_ * ovx + oc * ovy) * dt
        S.oth += ow * dt
        # Dead-wheel odometry. Pods are free-rolling, so they read only the chassis motion
        # at their mounts: v_pod = v_body + w x r. Two parallel pods give vx and w,
        # the perpendicular pod gives vy.
        c2, s2 = math.cos(S.th), math.sin(S.th)
        bvx = c2 * S.vx + s2 * S.vy
        bvy = -s2 * S.vx + c2 * S.vy
        yl, yr, xp, k = P["dw_yl"], P["dw_yr"], P["dw_xp"], P["dw_scale"]
        vl = k * (bvx - S.w * yl)
        vr = k * (bvx - S.w * yr)
        vp = k * (bvy + S.w * xp)
        wd = -(vl - vr) / ((yl - yr) * k)
        vxd = vl / k + wd * yl
        vyd = vp / k - wd * xp
        dc, ds = math.cos(S.dwth), math.sin(S.dwth)
        S.dwx += (dc * vxd - ds * vyd) * dt
        S.dwy += (ds * vxd + dc * vyd) * dt
        S.dwth += wd * dt
        S.t += dt

        self._ctr += 1
        if self._ctr >= self.ctrl_steps:
            self._ctr = 0
            self.controller()
            self.record()

    def record(self) -> None:
        S, cmd = self.S, self.cmd
        self.log_seq += 1
        est = self.odom_est()
        self.log.append({
            "seq": self.log_seq, "t": S.t, "I": S.i[:], "sl": S.sl[:],
            "v": math.hypot(S.vx, S.vy), "vc": math.hypot(cmd["x"], cmd["y"]),
            "ax": S.axf, "ay": S.ayf,
            "x": S.x - S.x0, "y": S.y - S.y0, "disp": math.hypot(S.x - S.x0, S.y - S.y0),
            "drift": math.hypot(S.x - est["x"], S.y - est["y"]) * 100,   # selected source
            "hd": abs(wrap(S.th - est["th"])) * 180 / math.pi,
            "vbus": S.vbus, "ib": S.ib,
            # Absolute poses for export: true, encoder and dead-wheel.
            "px": S.x, "py": S.y, "pth": S.th,
            "ex": S.ox, "ey": S.oy, "eth": S.oth,
            "dwx": S.dwx, "dwy": S.dwy, "dwth": S.dwth,
            "drift_enc": math.hypot(S.x - S.ox, S.y - S.oy) * 100,
            "drift_dw": math.hypot(S.x - S.dwx, S.y - S.dwy) * 100,
            "src": self.odom_source,
        })
        if self.log_seconds > 0:
            mx = math.ceil(self.log_seconds / self.CT)
            if len(self.log) > mx * 1.2:
                del self.log[: len(self.log) - mx]
        if S.n % self.TRAIL_EVERY == 0:
            self.trail_seq += 1
            self.trail.append((self.trail_seq, S.x, S.y, S.ox, S.oy, S.dwx, S.dwy))
            if len(self.trail) > self.TRAIL_MAX:
                del self.trail[:500]
        S.n += 1

    def log_since(self, seq: int) -> List[Dict[str, Any]]:
        """Log records with sequence number greater than `seq`, oldest first."""
        out = []
        for r in reversed(self.log):
            if r["seq"] <= seq:
                break
            out.append(r)
        out.reverse()
        return out

    def trail_since(self, seq: int) -> List[tuple]:
        """Trail points (seq, x, y, ex, ey, dwx, dwy) with sequence number greater than `seq`."""
        out = []
        for p in reversed(self.trail):
            if p[0] <= seq:
                break
            out.append(p)
        out.reverse()
        return out

    # ------------------------------------------------------------ outputs

    def telemetry(self) -> Dict[str, Any]:
        """Snapshot of headline telemetry."""
        S = self.S
        slipping = [abs(v) > self.SLIP for v in S.sl]
        est = self.odom_est()
        return {
            "t": S.t,
            "pose": {"x": S.x, "y": S.y, "th": S.th},
            "odom_pose": est,   # selected source
            "odom_source": self.odom_source,
            "odom_sources": {
                "encoder": {"x": S.ox, "y": S.oy, "th": S.oth},
                "deadwheel": {"x": S.dwx, "y": S.dwy, "th": S.dwth},
            },
            "drift_cm_by_source": {
                "encoder": math.hypot(S.x - S.ox, S.y - S.oy) * 100,
                "deadwheel": math.hypot(S.x - S.dwx, S.y - S.dwy) * 100,
            },
            "velocity": {"x": S.vx, "y": S.vy},
            "speed": math.hypot(S.vx, S.vy),
            "accel": math.hypot(S.axf, S.ayf),
            "accel_body": {"x": S.axf, "y": S.ayf},
            "total_current": sum(abs(v) for v in S.i),
            "battery_current": S.ib,
            "bus_voltage": S.vbus,
            "net_displacement": math.hypot(S.x - S.x0, S.y - S.y0),
            "path_length": S.dist,
            "odom_drift_cm": math.hypot(S.x - est["x"], S.y - est["y"]) * 100,
            "energy_wh": S.E / 3600,
            "peak_current": S.pk,
            "wall_contact": S.t - S.hit < 0.15,
            "wheels": [
                {"name": name, "rpm": S.wh[i] * 60 / (2 * math.pi), "current": S.i[i], "duty": S.d[i],
                 "slip": S.sl[i], "load": S.N[i], "force": S.F[i], "slipping": slipping[i]}
                for i, name in enumerate(WHEELS)
            ],
            "slipping_count": sum(slipping),
        }

    def traction_summary(self) -> Dict[str, Any]:
        """Static traction vs. motor-force comparison for the current parameters."""
        P = self.P
        N = P["m"] * 9.81 / 4
        grip = P["mus"] * N * H2
        push = P["G"] * P["eta"] * P["Ke"] * min(P["Ilim"], P["Vbat"] / P["R"]) / P["r"]
        top_speed = P["Vbat"] / (P["Ke"] * P["G"]) * P["r"]
        return {"grip_n": grip, "push_n": push, "top_speed": top_speed, "can_slip": push > grip}

    def to_csv(self, seconds: Optional[float] = None) -> str:
        """Logged samples as CSV. `seconds` limits to the most recent window."""
        header = ("t_s," + ",".join(f"I_{n}_A" for n in WHEELS) + "," + ",".join(f"slip_{n}_mps" for n in WHEELS) +
                  ",speed_mps,cmd_speed_mps,ax_body_mps2,ay_body_mps2,dx_m,dy_m,net_disp_m,odom_drift_cm,"
                  "heading_drift_deg,vbus_V,ibatt_A")
        t1 = self.log[-1]["t"] if self.log else 0.0
        rows = []
        for r in self.log:
            if seconds is not None and r["t"] < t1 - seconds:
                continue
            rows.append(",".join([
                f"{r['t']:.3f}", *(f"{v:.3f}" for v in r["I"]), *(f"{v:.4f}" for v in r["sl"]),
                f"{r['v']:.4f}", f"{r['vc']:.4f}", f"{r['ax']:.3f}", f"{r['ay']:.3f}",
                f"{r['x']:.4f}", f"{r['y']:.4f}", f"{r['disp']:.4f}", f"{r['drift']:.2f}",
                f"{r['hd']:.2f}", f"{r['vbus']:.3f}", f"{r['ib']:.3f}",
            ]))
        return "\n".join([header, *rows])
