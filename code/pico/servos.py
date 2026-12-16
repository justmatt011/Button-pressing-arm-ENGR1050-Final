# servos.py - turns joint angles into servo pulses and moves the arm smoothly.
from machine import Pin, PWM
import json
import time

import config


def load_calibration():
    """config.SERVOS, overridden by calibration.json on the Pico if it exists."""
    cal = {}
    for j in config.JOINTS:
        cal[j] = dict(config.SERVOS[j])
    try:
        with open(config.CALIBRATION_FILE) as f:
            data = json.load(f)
        for j in config.JOINTS:
            if j in data:
                for k in data[j]:
                    if k != "pin":            # pins never come from a file
                        cal[j][k] = data[j][k]
        print("calibration.json loaded")
    except OSError:
        pass
    return cal


class Servo:
    """One servo: converts its joint angle to a pulse width and keeps it inside its limits."""

    def __init__(self, name, cal):
        self.name = name
        self.cal = cal
        self.pwm = None           # created on the first command, after the supply is on
        self.angle = None         # last angle sent (None = unknown)

    def pulse_for(self, deg):
        """Pulse width in microseconds for a joint angle."""
        c = self.cal
        return c["center_us"] + c["dir"] * c["us_per_deg"] * (deg - c["center_deg"])

    def angle_for(self, pulse_us):
        """Joint angle for a pulse width (the reverse of pulse_for)."""
        c = self.cal
        return c["center_deg"] + (pulse_us - c["center_us"]) / (c["dir"] * c["us_per_deg"])

    def clamp(self, deg):
        """Keep an angle inside min_deg..max_deg."""
        c = self.cal
        if deg < c["min_deg"]:
            deg = c["min_deg"]
        elif deg > c["max_deg"]:
            deg = c["max_deg"]
        return deg

    def write(self, deg):
        """Send the servo to an angle, kept inside its limits and the 500-2500 us pulse range."""
        d = self.clamp(deg)
        p = self.pulse_for(d)
        if p < config.PULSE_MIN_US:
            p = config.PULSE_MIN_US
        elif p > config.PULSE_MAX_US:
            p = config.PULSE_MAX_US
        if self.pwm is None:
            self.pwm = PWM(Pin(self.cal["pin"]))
            self.pwm.freq(config.PWM_FREQ)
        self.pwm.duty_ns(int(p * 1000))
        self.angle = d
        return d

    def off(self):
        """Stop sending pulses so the servo goes limp."""
        if self.pwm is not None:
            self.pwm.duty_ns(0)
        self.angle = None


class Arm:
    """The four servos together. Every move is split into 20 ms steps,
    and the safety check runs on every step."""

    def __init__(self, safety):
        self.safety = safety
        safety.arm = self
        cal = load_calibration()
        self.servos = {}
        for j in config.JOINTS:
            self.servos[j] = Servo(j, cal[j])
        self.speed = config.SPEED_DEG_S

    def angles(self):
        """Current angle of each joint."""
        a = {}
        for j in config.JOINTS:
            a[j] = self.servos[j].angle
        return a

    def known(self):
        """True once every servo has been sent a position."""
        for j in config.JOINTS:
            if self.servos[j].angle is None:
                return False
        return True

    def pwm_off(self):
        """Turn off all four servos."""
        for j in config.JOINTS:
            self.servos[j].off()

    def start(self):
        """First command after the supply comes on: go straight to the park pose.
        (Servos jump to their first position, so rest the arm near park before switching on.)"""
        for j in config.JOINTS:
            self.servos[j].write(config.PARK[j])
            time.sleep_ms(150)               # start the servos one at a time so the supply isn't overloaded

    def _ramp(self, joints, target, speed):
        """Move `joints` to `target` in small steps every STEP_MS, no faster than `speed`
        degrees per second, easing in and out."""
        start = {}
        span = 0.0
        for j in joints:
            start[j] = self.servos[j].angle
            goal = self.servos[j].clamp(target[j])
            span = max(span, abs(goal - start[j]))
        if span == 0:
            self.safety.check()
            return
        steps = int(span / (speed * config.STEP_MS / 1000.0)) + 1
        t_next = time.ticks_ms()
        for k in range(1, steps + 1):
            self.safety.check()                         # Stop and supply, every step
            f = k / steps
            if getattr(config, "EASE_MOVES", False):
                f = f * f * (3 - 2 * f)                 # smoothstep: slow at the start and end
            for j in joints:
                goal = self.servos[j].clamp(target[j])
                self.servos[j].write(start[j] + (goal - start[j]) * f)
            t_next = time.ticks_add(t_next, config.STEP_MS)
            wait = time.ticks_diff(t_next, time.ticks_ms())
            if wait > 0:
                time.sleep_ms(wait)

    def _ramp_base(self, full, speed):
        """Swing the turntable, then pause so the arm stops wobbling before the next move."""
        before = self.servos["base"].angle
        self._ramp(("base",), full, min(speed, getattr(config, "BASE_SPEED_DEG_S", speed)))
        if before is not None and abs(self.servos["base"].angle - before) > 2:
            t0 = time.ticks_ms()
            while time.ticks_diff(time.ticks_ms(), t0) < getattr(config, "BASE_SETTLE_MS", 0):
                self.safety.check()
                time.sleep_ms(10)

    def _ramp_arm(self, full, speed):
        """Move the shoulder, elbow and wrist together (or one at a time if
        ONE_JOINT_AT_A_TIME is set)."""
        if getattr(config, "ONE_JOINT_AT_A_TIME", False):
            for j in ("shoulder", "elbow", "wrist"):
                self._ramp((j,), full, speed)
        else:
            self._ramp(("shoulder", "elbow", "wrist"), full, speed)

    def move_to(self, target, speed=None):
        """Smooth move to `target` (joint -> degrees; joints left out stay put).
        The turntable swings first, then the rest of the arm moves."""
        if not self.known():
            raise RuntimeError("servo positions unknown: call start() (park) first")
        speed = speed or self.speed
        full = self.angles()
        for j in target:
            full[j] = target[j]
        self._ramp_base(full, speed)
        self._ramp_arm(full, speed)

    def move_joint(self, joint, deg, speed=None):
        """Smooth move of a single joint."""
        t = {}
        t[joint] = deg
        self.move_to(t, speed)

    def park(self, speed=None):
        """Return to the park pose: lift the arm first, then swing the turntable."""
        if not self.known():
            self.start()
            return
        speed = speed or self.speed
        full = self.angles()
        for j in ("shoulder", "elbow", "wrist"):
            full[j] = config.PARK[j]
        self._ramp_arm(full, speed)
        full["base"] = config.PARK["base"]
        self._ramp_base(full, speed)
