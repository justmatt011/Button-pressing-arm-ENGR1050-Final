# safety.py - watches the 6 V servo supply and the Stop button.
#  - Supply off: all servo pulses stop at once.
#  - No servo pulses until the supply is on; the first pose is always the park pose.
#  - Stop is checked during every step of every move: the arm aborts and parks.
from machine import ADC
import time

import config


class Abort(Exception):
    """Stop button pressed: abort the mode, park, go idle."""
    pass


class RailOff(Exception):
    """6 V rail went off (kill switch): PWM has already been stopped."""
    pass


class Rail:
    """Reads the 6 V servo supply through GP26 and reports whether it is on."""

    def __init__(self):
        self.adc = ADC(config.PIN_RAIL_ADC)
        self.on = False
        self.update()

    def volts(self):
        """Voltage at GP26 (3.3 V = 65535)."""
        return self.adc.read_u16() * config.ADC_VREF / 65535

    def rail_volts(self):
        """Actual supply voltage (undoes the 3:1 divider)."""
        return self.volts() * config.RAIL_DIVIDER

    def update(self):
        """Turn on above RAIL_ON_V and off below RAIL_OFF_V, so it never flickers in between."""
        v = self.volts()
        if self.on and v < config.RAIL_OFF_V:
            self.on = False
        elif not self.on and v > config.RAIL_ON_V:
            self.on = True
        return self.on


class Safety:
    """Ties the rail, the Stop button and the servos together.
    check() is called inside every ramp step and every waiting loop."""

    def __init__(self, panel, rail=None):
        self.panel = panel
        self.rail = rail or Rail()
        self.arm = None           # filled in by servos.Arm, so a supply drop can stop its pulses
        self.stop_enabled = True  # turned off only while parking after a Stop

    def check(self):
        """Raise RailOff if the supply dropped, or Abort if Stop was pressed."""
        if not self.rail.update():
            if self.arm is not None:
                self.arm.pwm_off()
            self.panel.all_leds(False)
            raise RailOff()
        if self.stop_enabled and self.panel.stop.requested():
            raise Abort()

    def wait_for_rail(self, report=True):
        """Wait, with the servos off, until the supply is on."""
        if self.arm is not None:
            self.arm.pwm_off()
        shown = False
        while not self.rail.update():
            if report and not shown:
                print("Waiting for the 6 V rail (kill switch). GP26 = %.2f V" % self.rail.volts())
                shown = True
            time.sleep_ms(50)
        time.sleep_ms(200)                # let the supply settle
        if report:
            print("6 V rail ON (%.2f V at GP26, ~%.1f V rail)" % (self.rail.volts(), self.rail.rail_volts()))

    def wait_stop_released(self):
        """Wait until Stop is let go, then clear it."""
        while self.panel.stop.pressed():
            time.sleep_ms(10)
        self.panel.stop.acknowledge()
