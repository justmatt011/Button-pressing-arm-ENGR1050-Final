# config.py - every tunable number for the button-pressing arm (CODE_SPEC v1.2).
# Pure data: no machine imports, so the laptop sim/tests can import it too.
# Units: mm and degrees. Values marked MEASURE are nominal until measured on the built arm.

CODE_VERSION = "2026-12-15h"   # 12/15: bump with every upload; motion.py prints it so you can see which files the Pico runs

# ---------------------------------------------------------------- pins (CODE_SPEC section 3)
PIN_BASE = 2          # base servo (MG90S) via NeoPXL8 Friend
PIN_SHOULDER = 3      # shoulder servo (#1142) via NeoPXL8 Friend
PIN_ELBOW = 4         # elbow servo (MG90S) via NeoPXL8 Friend
PIN_WRIST = 5         # wrist servo (MG90S) via NeoPXL8 Friend
# GP6 is the spare (gripper later): deliberately not configured anywhere.
PIN_BUTTON_SW = (10, 11, 12, 13)    # button 1..4 switch, other leg to GND, pull-up, pressed = 0
PIN_START = 14                       # Start / mode, pull-up, pressed = 0
PIN_STOP = 15                        # Stop, pull-up, pressed = 0
PIN_BUTTON_LED = (16, 17, 18, 19)   # 1 kOhm -> TIP31CG base, high = LED on
PIN_RAIL_ADC = 26                    # ADC0: 6 V rail through 20k / 10k divider

# ---------------------------------------------------------------- geometry (CODE_SPEC section 4)
AXIS_XY = (200.0, 190.0)   # rotation axis on the base plate (front-left corner origin)
SHOULDER_Z = 90.0          # shoulder axis above the base plate top
L1 = 110.0                 # upper link, shoulder -> elbow
L2 = 110.0                 # forearm, elbow -> wrist
LP = 60.0                  # pusher, wrist axis -> eraser tip
R_BTN = 150.0              # button centers from the rotation axis
BUTTON_DEG = (-45.0, -15.0, 15.0, 45.0)   # beta, CCW from straight forward (-y), seen from above
D_LAT = 44.5               # MEASURE: pencil sideways offset toward +s (right side seen from behind the arm)
H_CAP = 65.0               # MEASURED 12/15: button-cap top above the base plate top (was 50.0 nominal)
HOVER = 20.0               # hover height above the cap top
PANEL_R_IN = 125.0         # panel inner edge (park pose must stay inside)

# ---------------------------------------------------------------- IK (CODE_SPEC section 6)
USE_IK = True              # False -> always use the taught angles from taught.json
TAUGHT_FIRST = True        # 12/15d: a button with taught poses always uses them (games and test N); IK only for buttons not taught yet. False = IK first (spec), taught as fallback
GAMES_ONLY_TAUGHT = True   # 12/15d: target practice and Simon pick only buttons that have taught poses (all 4 if none are taught). False = any of the 4
IK_TOL_MM = 0.01           # Newton stop: |F| < 0.01 mm (32-bit floats: don't go tighter)
IK_MAX_IT = 20
IK_GUESS = (60.0, -90.0)   # (theta2, theta3) starting guess, degrees
IK_CHECK_DEG = 0.1         # Newton must agree with the closed form to this, else reject

# ---------------------------------------------------------------- servos (CODE_SPEC section 7)
# PLACEHOLDERS: every value except the pin comes from calibration (test_servo_sweep.py).
# pulse_us = center_us + dir * us_per_deg * (joint_deg - center_deg)
# Horn mounting: command center_us, then fit the horn so the joint sits at center_deg.
JOINTS = ("base", "shoulder", "elbow", "wrist")
SERVOS = {
    "base":     {"pin": PIN_BASE,     "center_us": 1250, "us_per_deg": 11.2, "dir": 1, "center_deg": 0,   "min_deg": -55,  "max_deg": 80},   # 12/15 max 55->80: stick sits ~20 deg CCW of where the arm points (D_LAT offset), so clear needs ~60+. Fit of 4 points by eye: red 750, green 1050, yellow 1500, clear 1700 us (fit error up to ~7 deg; teach mode corrects). Prev: 1500/6.7/c15/-40..75
    "shoulder": {"pin": PIN_SHOULDER, "center_us": 1500, "us_per_deg": 6.7,  "dir": 1, "center_deg": 30,  "min_deg": 20,   "max_deg": 100},   # 12/15 by eye (upper arm above horizontal): 1400->15, 1500->30, 1600->45; higher pulse raises. Prev: 10.0, c45
    "elbow":    {"pin": PIN_ELBOW,    "center_us": 1500, "us_per_deg": 10.0, "dir": 1, "center_deg": -85, "min_deg": -140, "max_deg": -40},   # 12/15 by eye (interior angle = 180 + deg): 1300->80, 1400->90, 1500->92, 1700->120; higher pulse opens. Prev: center_deg -90
    "wrist":    {"pin": PIN_WRIST,    "center_us": 1500, "us_per_deg": 6.8,  "dir": 1, "center_deg": -30, "min_deg": -120, "max_deg": 20},   # 12/15 by eye (forearm-pusher angle = 180 + deg): 1300->120, 1700->~179; higher pulse straightens. Prev: 10.0, c-45
}
CALIBRATION_FILE = "calibration.json"   # if present on the Pico, its values override SERVOS (same keys)
PWM_FREQ = 50
PULSE_MIN_US = 500         # absolute pulse window, never exceeded
PULSE_MAX_US = 2500
SWEEP_MIN_US = 1000        # first sweep tests: start here, widen slowly
SWEEP_MAX_US = 2000
SPEED_DEG_S = 150.0        # ramp speed cap (12/15h: 150, user wanted MUCH faster; 12/15g: 45, faster now the ground is fixed; 12/15: 30, was 60; the arm bounced ~8 mm at ~4-5 Hz for ~1 s after fast moves)
EASE_MOVES = True          # 12/15: ramps speed up and slow down gently instead of stopping dead
HOVER_SETTLE_MS = 120      # 12/15h: 120 (12/15g: 300, was 700). 12/15: wait at hover so any bounce dies out before the press starts
GO_BEFORE_PRESS = False    # 12/15e: NO LONGER USED: the go-before-press call was removed from motion.press() (user: it still went to go first). Kept so old notes make sense
ONE_JOINT_AT_A_TIME = False # 12/15: True = shoulder, then elbow, then wrist one by one; turned back off because the in-between poses dropped the tip onto the cap (bounced on button 4). False = together
BASE_SPEED_DEG_S = 120.0   # 12/15h: 120 (12/15g: 40, was 25). 12/15: slower base swings (the small base servo overshoots and wobbles at 60)
BASE_SETTLE_MS = 80        # 12/15h: 80 (12/15g: 200, was 400). 12/15: pause after a base swing before the arm moves
STEP_MS = 20               # ramp update period
PARK = {"base": 0.0, "shoulder": 80.0, "elbow": -110.0, "wrist": -60.0}   # pencil vertical, tip ~83 mm up

# ---------------------------------------------------------------- safety (CODE_SPEC section 8)
ADC_VREF = 3.3
RAIL_ON_V = 1.5            # GP26 above this -> rail ON
RAIL_OFF_V = 1.0           # GP26 below this -> rail OFF (hysteresis)
RAIL_DIVIDER = 3.0         # (20k + 10k) / 10k: rail volts = GP26 volts * 3

# ---------------------------------------------------------------- panel (CODE_SPEC section 9)
DEBOUNCE_MS = 20

# ---------------------------------------------------------------- press routine (CODE_SPEC section 10)
PRESS_STEP_MM = 1.0        # descend in 1 mm steps of z*
PRESS_DEPTH_MM = 8.0       # depth limit below the touch height
PRESS_SETTLE_MS = 60       # 12/15g: 60 (was 150; must stay > DEBOUNCE_MS = 20). pause after each descent step before reading the switches (12/15: was 30; slower press lets the servos catch up)
SMOOTH_PRESS = True        # 12/15: descend in one continuous slow move, reading the switch as it goes. False = old 1 mm step-and-pause
PRESS_SEGMENT_MS = 25      # 12/15h: 25 = ~0.7 s for the full 28 mm (12/15g: 60, was 120). 12/15: time per 1 mm of descent in the smooth press. Bigger = slower
LED_DURING_PRESS = True    # 12/15f: back ON (perf-to-Pico ground wire added, no more shaking with the LED lit). 12/15c: False = light the button's LED for LED_SHOW_MS, then keep it OFF while the arm moves/presses (the LED current made the servos shake: ground path, see CLAUDE.md). True = LED on for the whole press (spec behavior; use once the ground wire is fixed)
LED_SHOW_MS = 600          # 12/15c: how long the target LED shows before the arm moves (only when LED_DURING_PRESS = False)
LOG_FILE = "presses.csv"   # appended after each game (button,result,time_ms,source); None = memory only

# ---------------------------------------------------------------- teach mode (CODE_SPEC section 11)
TAUGHT_FILE = "taught.json"

# ---------------------------------------------------------------- game modes (CODE_SPEC section 12)
MODES = ("target practice", "simon", "copycat")
HOLD_START_MS = 1000       # hold Start this long to run the selected mode
TARGET_N = 10              # presses per target-practice game
SIMON_MAX = 8              # Simon length limit
SIMON_SHOW_MS = 500        # LED on-time when showing the sequence
SIMON_GAP_MS = 250
COPYCAT_MAX = 8            # longest sequence a person can enter
COPYCAT_END_MS = 3000      # this long with no press ends the input
COPYCAT_FIRST_MS = 15000   # wait this long for the first press, then give up
BLINK_MS = 300             # mode-select blink period
