# panel.py - button LEDs, debounced button switches, Start and Stop (CODE_SPEC section 9).
# Switch/Start/Stop pins are INPUTS with pull-ups only (pressed = 0). Never make them outputs.
from machine import Pin
import time

import config


class Button:
    """One pull-up switch, pressed = 0, debounced: the state only changes after the raw
    reading has been stable for DEBOUNCE_MS. Call pressed()/update() often."""

    def __init__(self, pin_no):
        self.pin = Pin(pin_no, Pin.IN, Pin.PULL_UP)
        self.state = self.pin.value() == 0
        self._raw = self.state
        self._since = time.ticks_ms()
        self._edge = False          # latched press edge (released -> pressed)

    def update(self):
        raw = self.pin.value() == 0
        now = time.ticks_ms()
        if raw != self._raw:
            self._raw = raw
            self._since = now
        elif raw != self.state and time.ticks_diff(now, self._since) >= config.DEBOUNCE_MS:
            self.state = raw
            if raw:
                self._edge = True
        return self.state

    def pressed(self):
        return self.update()

    def took_press(self):
        """True once per press (edge detection, for copycat mode and menus)."""
        self.update()
        if self._edge:
            self._edge = False
            return True
        return False

    def clear(self):
        self.update()
        self._edge = False


class StopButton(Button):
    """Stop also latches on a falling-edge interrupt, so a short tap is never missed
    even while the code is busy (e.g. solving IK). A false trigger only parks the arm."""

    def __init__(self, pin_no):
        Button.__init__(self, pin_no)
        self.latched = False
        self.pin.irq(trigger=Pin.IRQ_FALLING, handler=self._irq)

    def _irq(self, _pin):
        self.latched = True

    def requested(self):
        return self.latched or self.pressed()

    def acknowledge(self):
        """Clear the latch once the Stop has been handled and the button is released."""
        self.latched = False
        self.clear()


class Panel:
    def __init__(self):
        self.leds = [Pin(p, Pin.OUT, value=0) for p in config.PIN_BUTTON_LED]
        self.switches = [Button(p) for p in config.PIN_BUTTON_SW]
        self.start = Button(config.PIN_START)
        self.stop = StopButton(config.PIN_STOP)

    # ---- LEDs (i = 1..4)
    def led(self, i, on):
        self.leds[i - 1].value(1 if on else 0)

    def all_leds(self, on):
        for l in self.leds:
            l.value(1 if on else 0)

    # ---- switches (i = 1..4)
    def pressed(self, i):
        return self.switches[i - 1].pressed()

    def which_pressed(self):
        """List of the button numbers currently pressed (debounced)."""
        return [i + 1 for i, s in enumerate(self.switches) if s.pressed()]

    def took_press(self):
        """Button number of a new press since the last call (edge), or None."""
        for i, s in enumerate(self.switches):
            if s.took_press():
                return i + 1
        return None

    def clear_edges(self):
        for s in self.switches:
            s.clear()
        self.start.clear()

    def wait_any(self, timeout_ms, poll=None):
        """Wait for a new press on any of buttons 1..4; returns its number, or None on timeout.
        poll() is called every loop (pass safety.check so Stop and the rail stay live)."""
        self.clear_edges()
        t0 = time.ticks_ms()
        while timeout_ms is None or time.ticks_diff(time.ticks_ms(), t0) < timeout_ms:
            if poll:
                poll()
            b = self.took_press()
            if b:
                return b
            time.sleep_ms(2)
        return None
