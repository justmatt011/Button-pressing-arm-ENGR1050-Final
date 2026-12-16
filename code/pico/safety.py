# safety.py - 6 V rail sense and the Stop button (CODE_SPEC section 8). Non-negotiable:
#  1. Rail OFF (GP26 < 1.0 V) -> all servo PWM stopped. ON again only above 1.5 V (hysteresis).
#  2. No PWM until the rail is ON; the first pulse after power-up is the park pose.
#  3. Stop (GP15) is checked inside every ramp step: abort, ramp to park, go idle.
#  5. GP26 and the switch pins are inputs only.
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
    def __init__(self):
        self.adc = ADC(config.PIN_RAIL_ADC)
        self.on = False
        self.update()

    def volts(self):
        """Voltage at GP26 (3.3 V = 65535)."""
        return self.adc.read_u16() * config.ADC_VREF / 65535

    def rail_volts(self):
        return self.volts() * config.RAIL_DIVIDER

    def update(self):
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
        self.arm = None           # set by servos.Arm so a rail drop can stop its PWM
        self.stop_enabled = True  # False only while parking after a Stop

    def check(self):
        if not self.rail.update():
            if self.arm is not None:
                self.arm.pwm_off()
            self.panel.all_leds(False)
            raise RailOff()
        if self.stop_enabled and self.panel.stop.requested():
            raise Abort()

    def wait_for_rail(self, report=True):
        """Block (servo PWM off) until the rail is ON. Stop is ignored here: nothing moves."""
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
        while self.panel.stop.pressed():
            time.sleep_ms(10)
        self.panel.stop.acknowledge()
