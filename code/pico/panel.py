# panel.py - the button lights, the button switches, and the Start and Stop buttons.
# Every switch is an input with a pull-up resistor, so it reads 0 when pressed.
from machine import Pin
import time

import config


class Button:
    """One switch, debounced: its state only changes after the reading has stayed the
    same for DEBOUNCE_MS, so contact bounce isn't counted as extra presses."""

    def __init__(self, pin_no):
        self.pin = Pin(pin_no, Pin.IN, Pin.PULL_UP)
        self.state = self.pin.value() == 0
        self._raw = self.state
        self._since = time.ticks_ms()
        self._edge = False          # remembers a new press until took_press() reads it

    def update(self):
        """Read the pin and update the debounced state."""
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
        """True while the switch is held down."""
        return self.update()

    def took_press(self):
        """True once for each new press."""
        self.update()
        if self._edge:
            self._edge = False
            return True
        return False

    def clear(self):
        """Forget any press not yet read."""
        self.update()
        self._edge = False


class StopButton(Button):
    """The Stop button also uses an interrupt, so even a quick tap is caught
    while the code is busy doing something else."""

    def __init__(self, pin_no):
        Button.__init__(self, pin_no)
        self.latched = False
        self.pin.irq(trigger=Pin.IRQ_FALLING, handler=self._irq)

    def _irq(self, _pin):
        self.latched = True

    def requested(self):
        """True if Stop was tapped or is being held."""
        return self.latched or self.pressed()

    def acknowledge(self):
        """Clear the Stop once it has been handled."""
        self.latched = False
        self.clear()


class Panel:
    """All the buttons and lights. Buttons are numbered 1-4."""

    def __init__(self):
        self.leds = [Pin(p, Pin.OUT, value=0) for p in config.PIN_BUTTON_LED]
        self.switches = [Button(p) for p in config.PIN_BUTTON_SW]
        self.start = Button(config.PIN_START)
        self.stop = StopButton(config.PIN_STOP)

    def led(self, i, on):
        """Turn button i's light on or off."""
        self.leds[i - 1].value(1 if on else 0)

    def all_leds(self, on):
        """Turn every button light on or off."""
        for l in self.leds:
            l.value(1 if on else 0)

    def pressed(self, i):
        """True while button i is held down."""
        return self.switches[i - 1].pressed()

    def which_pressed(self):
        """List of the buttons held down right now."""
        return [i + 1 for i, s in enumerate(self.switches) if s.pressed()]

    def took_press(self):
        """Number of a button newly pressed since the last call, or None."""
        for i, s in enumerate(self.switches):
            if s.took_press():
                return i + 1
        return None

    def clear_edges(self):
        """Forget presses that haven't been read yet."""
        for s in self.switches:
            s.clear()
        self.start.clear()

    def wait_any(self, timeout_ms, poll=None):
        """Wait for a press on any button and return its number, or None after timeout_ms.
        poll() runs every loop, so the safety checks keep running while waiting."""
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
