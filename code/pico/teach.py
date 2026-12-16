# teach.py - teach mode: move the arm by typed commands and save its angles over each button
# into taught.json.
#
# Run from the Thonny shell:   import teach; teach.run()
#
# Commands (type, then Enter):
#   b / s / e / w      select base / shoulder / elbow / wrist
#   + / -              nudge the selected joint +1 / -1 degree
#   ++ / --            nudge +5 / -5 degrees
#   = 63.5             move the selected joint to 63.5 degrees
#   show               print the current angles and the saved ones
#   hover N / press N  record the current angles as the hover / press pose of button N (1..4)
#   go N               move to the calculated hover pose of button N (a starting point)
#   test N             run the press routine on button N with the taught angles
#   save               write taught.json        park    ramp to park        q   save and quit
import json
import time

import config
import ik
from panel import Panel
from safety import Safety, Abort, RailOff
from servos import Arm
import motion

NAMES = {"b": "base", "s": "shoulder", "e": "elbow", "w": "wrist"}


def _load():
    """Read taught.json, or start empty."""
    try:
        with open(config.TAUGHT_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def _save(data):
    """Write taught.json."""
    with open(config.TAUGHT_FILE, "w") as f:
        json.dump(data, f)
    print("saved", config.TAUGHT_FILE)


def _fmt(a):
    """Joint angles as one line of text."""
    return "  ".join("%s %7.2f" % (j, a[j]) for j in config.JOINTS if a[j] is not None)


def run(panel=None, safety=None, arm=None):
    """Read commands from the shell until q. Returns the taught angles."""
    panel = panel or Panel()
    safety = safety or Safety(panel)
    arm = arm or Arm(safety)
    panel.all_leds(False)
    safety.wait_for_rail()
    arm.start()
    data = _load()
    data["_note"] = "joint angles in degrees, recorded with teach.py"
    joint = "shoulder"
    print("teach mode: joint = %s. Commands: b s e w, + - ++ --, = deg, show, hover N, press N, go N, test N, save, park, q" % joint)
    while True:
        try:
            cmd = input("[%s] > " % joint).strip()
        except KeyboardInterrupt:
            cmd = "q"
        try:
            if cmd in NAMES:
                joint = NAMES[cmd]
            elif cmd in ("+", "-", "++", "--"):
                step = {"+": 1, "-": -1, "++": 5, "--": -5}[cmd]
                arm.move_joint(joint, arm.servos[joint].angle + step)
                print(_fmt(arm.angles()))
            elif cmd.startswith("="):
                arm.move_joint(joint, float(cmd[1:]))
                print(_fmt(arm.angles()))
            elif cmd == "show":
                print("now:", _fmt(arm.angles()))
                for k in (1, 2, 3, 4):
                    b = data.get(str(k), {})
                    print("  button %d  hover: %s" % (k, _fmt(b["hover"]) if b.get("hover") else "-"))
                    print("            press: %s" % (_fmt(b["press"]) if b.get("press") else "-"))
            elif cmd and cmd.split()[0] in ("hover", "press") and len(cmd.split()) == 2:
                what, n = cmd.split()
                n = int(n)
                if n not in (1, 2, 3, 4):
                    print("button must be 1..4")
                    continue
                b = data.get(str(n)) or {}
                b[what] = arm.angles()
                data[str(n)] = b
                print("button %d %s = %s" % (n, what, _fmt(b[what])))
                try:
                    ref = ik.solve_button(n, config.HOVER if what == "hover" else 0.0)
                    print("   (IK would give %s)" % _fmt(ref))
                except ik.Unreachable as e:
                    print("   (IK: %s)" % e)
            elif cmd.startswith("go "):
                n = int(cmd.split()[1])
                arm.move_to(ik.solve_button(n, config.HOVER))
                print(_fmt(arm.angles()))
            elif cmd.startswith("test "):
                n = int(cmd.split()[1])
                _save(data)
                keep = config.USE_IK
                config.USE_IK = False
                try:
                    p = motion.Presser(arm, panel, safety)
                    print("result:", p.press(n))
                finally:
                    config.USE_IK = keep
            elif cmd == "save":
                _save(data)
            elif cmd == "park":
                arm.park()
            elif cmd in ("q", "quit"):
                _save(data)
                arm.park()
                return data
            elif cmd:
                print("?  b s e w | + - ++ -- | = deg | show | hover N | press N | go N | test N | save | park | q")
        except Abort:
            print("STOP: parking")
            safety.stop_enabled = False
            try:
                arm.park()
            finally:
                safety.stop_enabled = True
            safety.wait_stop_released()
        except RailOff:
            print("6 V rail OFF: PWM stopped. Rest the arm near park, then switch on again.")
            safety.wait_for_rail()
            arm.start()
        except (ValueError, IndexError, KeyError, ik.Unreachable) as e:
            print("error:", e)
        time.sleep_ms(1)
