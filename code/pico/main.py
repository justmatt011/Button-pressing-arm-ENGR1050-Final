# main.py - runs on boot (CODE_SPEC section 12), so the demo works from a phone charger.
# Short press Start: next mode (its number blinks on LED 1, 2 or 3).
# Hold Start ~1 s: run the selected mode.   Stop: abort at any time -> park -> menu.
# Power-up order: plug in USB first, rest the arm near park, then the kill switch.
# For teach mode instead: stop main.py from Thonny/mpremote (Ctrl-C), then `import teach; teach.run()`.
import random
import time

import config
from panel import Panel
from safety import Safety, Abort, RailOff
from servos import Arm
from motion import Presser, HIT


def pick(p):
    """A random button from the ones the games may use (12/15d: taught ones only, see config)."""
    bs = p.game_buttons()
    return bs[random.randint(0, len(bs) - 1)]


def mode_target(ctx):
    """Target practice: a random button lights, the arm presses it, N times."""
    p = ctx["presser"]
    print("Target practice on buttons %s" % p.game_buttons())
    rows0 = len(p.log.rows)
    for _ in range(config.TARGET_N):
        p.press(pick(p))
    rows = p.log.rows[rows0:]
    n, hits, rate, avg = p.log.summary(rows)
    print("Target practice: %d/%d hits (%.0f%%), average %d ms per hit" % (hits, n, rate, avg))
    p.log.save(rows)


def show_sequence(ctx, seq):
    panel, safety = ctx["panel"], ctx["safety"]
    for b in seq:
        panel.led(b, True)
        _sleep(safety, config.SIMON_SHOW_MS)
        panel.led(b, False)
        _sleep(safety, config.SIMON_GAP_MS)


def mode_simon(ctx):
    """Simon: the LEDs show a growing sequence; the arm repeats it until a miss or the limit."""
    p = ctx["presser"]
    rows0 = len(p.log.rows)
    seq = []
    ok = True
    while ok and len(seq) < config.SIMON_MAX:
        seq.append(pick(p))
        print("Simon: length %d" % len(seq))
        show_sequence(ctx, seq)
        for b in seq:
            if p.press(b) != HIT:
                ok = False
                break
    print("Simon: reached length %d%s" % (len(seq) if ok else len(seq) - 1, "" if ok else " (missed)"))
    p.log.save(p.log.rows[rows0:])


def mode_copycat(ctx):
    """Copycat: a person presses a sequence (LEDs echo it), a pause ends it, the arm repeats it."""
    panel, safety, p = ctx["panel"], ctx["safety"], ctx["presser"]
    print("Copycat: press up to %d buttons; stop for %d s to finish" % (config.COPYCAT_MAX, config.COPYCAT_END_MS // 1000))
    seq = []
    timeout = config.COPYCAT_FIRST_MS
    while len(seq) < config.COPYCAT_MAX:
        b = panel.wait_any(timeout, poll=safety.check)
        if b is None:
            break
        seq.append(b)
        panel.led(b, True)                      # echo the press
        while panel.pressed(b):
            safety.check()
            time.sleep_ms(5)
        panel.led(b, False)
        timeout = config.COPYCAT_END_MS
    if not seq:
        print("Copycat: nothing entered")
        return
    print("Copycat: repeating", seq)
    _sleep(safety, 500)
    rows0 = len(p.log.rows)
    for b in seq:
        p.press(b)
    n, hits, rate, avg = p.log.summary(p.log.rows[rows0:])
    print("Copycat: %d/%d hits" % (hits, n))
    p.log.save(p.log.rows[rows0:])


MODE_FUNCS = (mode_target, mode_simon, mode_copycat)


def _sleep(safety, ms):
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        safety.check()
        time.sleep_ms(5)


def select_mode(ctx, mode):
    """Blink the selected mode's LED; short press = next mode, hold = run. Returns the mode index."""
    panel, safety = ctx["panel"], ctx["safety"]
    start = panel.start
    print("Mode %d: %s (short press Start = next, hold = run)" % (mode + 1, config.MODES[mode]))
    t_blink = time.ticks_ms()
    lit = False
    while True:
        if not safety.rail.update():
            ctx["arm"].pwm_off()                # rail dropped while parked in the menu
            raise RailOff()
        if panel.stop.requested():              # Stop in the menu: just clear it
            safety.wait_stop_released()
        if time.ticks_diff(time.ticks_ms(), t_blink) >= config.BLINK_MS:
            lit = not lit
            panel.all_leds(False)
            panel.led(mode + 1, lit)
            t_blink = time.ticks_ms()
        if start.pressed():
            t0 = time.ticks_ms()
            while start.pressed():
                if time.ticks_diff(time.ticks_ms(), t0) >= config.HOLD_START_MS:
                    panel.all_leds(False)
                    while start.pressed():      # wait for release before moving
                        time.sleep_ms(5)
                    return mode
                time.sleep_ms(5)
            mode = (mode + 1) % len(config.MODES)
            print("Mode %d: %s" % (mode + 1, config.MODES[mode]))
        time.sleep_ms(5)


def main():
    panel = Panel()
    panel.all_leds(False)                       # LEDs off, no PWM until the rail is on
    safety = Safety(panel)
    arm = Arm(safety)
    ctx = {"panel": panel, "safety": safety, "arm": arm, "presser": Presser(arm, panel, safety)}
    print("Button-pressing arm. USE_IK = %s, D_LAT = %.1f, H_CAP = %.1f" % (config.USE_IK, config.D_LAT, config.H_CAP))
    safety.wait_for_rail()
    arm.start()                                 # first pulse = park pose
    mode = 0
    while True:
        try:
            mode = select_mode(ctx, mode)
            print("Running:", config.MODES[mode])
            MODE_FUNCS[mode](ctx)
            arm.park()
        except Abort:
            print("STOP: aborting, parking")
            panel.all_leds(False)
            safety.stop_enabled = False         # don't let a held Stop abort the park itself
            try:
                arm.park()
            except RailOff:
                pass
            safety.stop_enabled = True
            safety.wait_stop_released()
        except RailOff:
            print("6 V rail OFF: PWM stopped. Rest the arm near park, then switch on again.")
            panel.all_leds(False)
        if not safety.rail.update():
            safety.wait_for_rail()
            arm.start()                         # servo positions unknown: first pulse = park


main()
