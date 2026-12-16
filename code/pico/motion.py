# motion.py - pressing a button and keeping score.
# Move above the button, push down until its own switch clicks (or a depth limit), then lift.
import json
import time

import config
import ik

HIT, WRONG, MISS, FAILED = "hit", "wrong", "miss", "failed"   # possible results of a press
VERSION = "2026-12-15e"    # printed at startup to confirm which files the Pico is running


def load_taught():
    """Read the taught angles: {button: {"hover": angles, "press": angles}}.
    Buttons that haven't been taught are left out."""
    out = {}
    try:
        with open(config.TAUGHT_FILE) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return out
    for i in (1, 2, 3, 4):
        b = data.get(str(i))
        if b and b.get("hover") and b.get("press"):
            out[i] = b
    return out


class Log:
    """Record of every press: button, result, time in ms, and where the angles came from."""

    def __init__(self):
        self.rows = []      # (button, result, time_ms, source)

    def add(self, button, result, time_ms, source):
        self.rows.append((button, result, time_ms, source))
        print("  press %d: %s in %d ms (%s)" % (button, result, time_ms, source))

    def summary(self, rows=None):
        """Returns (presses, hits, hit rate in %, average ms per hit)."""
        rows = self.rows if rows is None else rows
        n = len(rows)
        hits = [r for r in rows if r[1] == HIT]
        avg = sum(r[2] for r in hits) / len(hits) if hits else 0
        rate = 100.0 * len(hits) / n if n else 0.0
        return n, len(hits), rate, avg

    def save(self, rows=None):
        """Add the rows to the CSV log file on the Pico."""
        rows = self.rows if rows is None else rows
        if not config.LOG_FILE or not rows:
            return
        with open(config.LOG_FILE, "a") as f:
            for r in rows:
                f.write("%d,%s,%d,%s\n" % r)


class Presser:
    """Presses buttons and checks each press with the button's own switch."""

    def __init__(self, arm, panel, safety, log=None):
        self.arm = arm
        self.panel = panel
        self.safety = safety
        self.log = log or Log()
        self.taught = load_taught()
        self._guess = None      # last solution, used as Newton's next starting guess
        print("motion %s (no go before press), config %s, USE_IK=%s, TAUGHT_FIRST=%s, taught buttons %s" % (
            VERSION, getattr(config, "CODE_VERSION", "OLD (no CODE_VERSION)"), config.USE_IK,
            getattr(config, "TAUGHT_FIRST", "MISSING"), sorted(self.taught)))

    def ik_pose(self, button, extra):
        """Calculated joint angles for a tip `extra` mm above the button.
        Raises ik.Unreachable if there is no solution or it is outside the joint limits."""
        a = ik.solve_button(button, extra, self._guess)
        if not ik.within_limits(a, self._cal()):
            raise ik.Unreachable("pose outside the calibrated joint limits")
        self._guess = (a["shoulder"], a["elbow"])
        return a

    def _cal(self):
        """Calibration of each servo, for the limit check."""
        c = {}
        for j in config.JOINTS:
            c[j] = self.arm.servos[j].cal
        return c

    def plan(self, button):
        """The list of poses for one press, from hover down to the deepest allowed, and
        where they came from ("taught" or "ik"). Taught angles are used when the button has
        them; otherwise the angles are calculated every 1 mm with inverse kinematics."""
        n_hover = int(round(config.HOVER / config.PRESS_STEP_MM))
        n_deep = int(round(config.PRESS_DEPTH_MM / config.PRESS_STEP_MM))
        t = self.taught.get(button)
        if t is not None and getattr(config, "TAUGHT_FIRST", False):
            return self._taught_poses(t, n_hover, n_deep), "taught"
        if config.USE_IK:
            try:
                self._guess = None
                poses = []
                for k in range(n_hover + n_deep + 1):
                    poses.append(self.ik_pose(button, config.HOVER - k * config.PRESS_STEP_MM))
                return poses, "ik"
            except ik.Unreachable as e:
                print("  IK failed for button %d (%s): using taught angles" % (button, e))
        if t is None:
            return None, None
        return self._taught_poses(t, n_hover, n_deep), "taught"

    def _taught_poses(self, t, n_hover, n_deep):
        """Poses in even steps from the taught hover pose through the taught press pose,
        continuing a little past it to the depth limit."""
        h, p = t["hover"], t["press"]
        poses = []
        for k in range(n_hover + n_deep + 1):
            f = k / n_hover
            a = {}
            for j in config.JOINTS:
                a[j] = h[j] + (p[j] - h[j]) * f
            poses.append(a)
        return poses

    def game_buttons(self):
        """Buttons the games may pick: only the taught ones if GAMES_ONLY_TAUGHT is set."""
        if getattr(config, "GAMES_ONLY_TAUGHT", False) and self.taught:
            return sorted(self.taught)
        return [1, 2, 3, 4]

    def _settle_and_read(self):
        """Keep reading the switches for PRESS_SETTLE_MS, then return the buttons held down."""
        t0 = time.ticks_ms()
        while True:
            self.safety.check()
            down = self.panel.which_pressed()
            if time.ticks_diff(time.ticks_ms(), t0) >= config.PRESS_SETTLE_MS:
                return down
            time.sleep_ms(2)

    def _wait(self, ms):
        """Pause for ms milliseconds while keeping the safety checks running."""
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < ms:
            self.safety.check()
            time.sleep_ms(10)

    def _smooth_descend(self, poses, button, stuck):
        """Push down in one smooth, slow move through the press poses, reading the switches
        every 10 ms. Stops as soon as a switch clicks: the right one is a hit, any other is wrong."""
        seg_ms = config.PRESS_SEGMENT_MS
        n = len(poses) - 1
        total = n * seg_ms
        t0 = time.ticks_ms()
        while True:
            self.safety.check()
            el = time.ticks_diff(time.ticks_ms(), t0)
            x = min(el / seg_ms, n)        # how far along the list of poses we are
            k = min(int(x), n - 1)
            f = x - k
            a, b = poses[k], poses[k + 1]
            for j in config.JOINTS:
                self.arm.servos[j].write(a[j] + (b[j] - a[j]) * f)
            down = [q for q in self.panel.which_pressed() if q not in stuck]
            if button in down:
                return HIT
            if down:
                return WRONG
            if el >= total:
                break
            time.sleep_ms(10)
        down = [q for q in self._settle_and_read() if q not in stuck]   # a late click still counts
        if button in down:
            return HIT
        if down:
            return WRONG
        return MISS

    def _go_first(self, button):
        """Not used. Moves to the calculated hover pose of a button."""
        go = getattr(config, "GO_BEFORE_PRESS", None)
        if go is None:
            print("  go %d skipped (config.py on the Pico has no GO_BEFORE_PRESS: old file?)" % button)
            return
        if not go:
            print("  go %d off (GO_BEFORE_PRESS = False)" % button)
            return
        try:
            pose = self.ik_pose(button, config.HOVER)
        except ik.Unreachable as e:
            print("  go %d skipped (%s)" % (button, e))
            return
        print("  go %d -> base %.1f shoulder %.1f elbow %.1f wrist %.1f" % (
            button, pose["base"], pose["shoulder"], pose["elbow"], pose["wrist"]))
        self.arm.move_to(pose)
        self._wait(getattr(config, "HOVER_SETTLE_MS", 0))

    def press(self, button):
        """Light button 1-4, press it, and check with its own switch.
        Returns hit, wrong, miss or failed. A switch that already reads pressed at hover
        is ignored, so a stuck switch can't fake a hit."""
        t0 = time.ticks_ms()
        led_on_move = getattr(config, "LED_DURING_PRESS", True)
        self.panel.led(button, True)
        if not led_on_move:
            # show the target first, then keep the light off while the arm moves
            try:
                self._wait(getattr(config, "LED_SHOW_MS", 0))
            finally:
                self.panel.led(button, False)
        poses, source = self.plan(button)
        if poses is None:
            self.panel.led(button, False)
            print("  button %d: no IK solution and no taught angles" % button)
            self.log.add(button, FAILED, 0, "none")
            return FAILED
        result = MISS
        try:
            self.arm.move_to(poses[0])                    # move above the button
            t_h = time.ticks_ms()                         # let the arm settle before pressing
            while time.ticks_diff(time.ticks_ms(), t_h) < getattr(config, "HOVER_SETTLE_MS", 0):
                self.safety.check()
                time.sleep_ms(10)
            stuck = self._settle_and_read()
            if stuck:
                print("  warning: switch(es) %s read pressed at hover; ignoring them" % stuck)
            if getattr(config, "SMOOTH_PRESS", False):
                result = self._smooth_descend(poses, button, stuck)
            else:
                for pose in poses[1:]:
                    self.arm.move_to(pose)
                    down = [b for b in self._settle_and_read() if b not in stuck]
                    if button in down:
                        result = HIT
                        break
                    if down:
                        result = WRONG
                        break
            dt = time.ticks_diff(time.ticks_ms(), t0)
            self.arm.move_to(poses[0])                    # lift back to hover
        finally:
            self.panel.led(button, False)
        self.log.add(button, result, dt, source)
        return result
