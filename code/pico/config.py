# config.py - every tunable number for the button-pressing arm.
# Pure data with no hardware imports, so laptop tests can import it too.
# Units: millimeters and degrees.

CODE_VERSION = "2026-12-15h"   # printed at startup to confirm which files the Pico is running

# ---------------------------------------------------------------- pins
PIN_BASE = 2          # base (turntable) servo
PIN_SHOULDER = 3      # shoulder servo
PIN_ELBOW = 4         # elbow servo
PIN_WRIST = 5         # wrist servo
PIN_BUTTON_SW = (10, 11, 12, 13)    # switches of buttons 1-4, wired to GND (pressed reads 0)
PIN_START = 14                       # Start / mode button (pressed reads 0)
PIN_STOP = 15                        # Stop button (pressed reads 0)
PIN_BUTTON_LED = (16, 17, 18, 19)   # button LEDs, driven through transistors (high = on)
PIN_RAIL_ADC = 26                    # reads the 6 V servo supply through a 3:1 voltage divider

# ---------------------------------------------------------------- geometry
AXIS_XY = (200.0, 190.0)   # turntable axis on the base plate, measured from the front-left corner
SHOULDER_Z = 90.0          # shoulder axis height above the base plate
L1 = 110.0                 # upper arm length, shoulder to elbow
L2 = 110.0                 # forearm length, elbow to wrist
LP = 60.0                  # pusher length, wrist axis to pusher tip
R_BTN = 150.0              # distance from the turntable axis to each button center
BUTTON_DEG = (-45.0, -15.0, 15.0, 45.0)   # button directions, degrees counterclockwise from straight ahead
D_LAT = 44.5               # how far the pusher sits to the side of the arm's center line
H_CAP = 65.0               # height of the button tops above the base plate
HOVER = 20.0               # how high above a button the arm waits before pressing
PANEL_R_IN = 125.0         # inner edge of the button panel

# ---------------------------------------------------------------- joint angles (inverse kinematics)
USE_IK = True              # False = only use the taught angles from taught.json
TAUGHT_FIRST = True        # True = use taught angles when a button has them; calculate only for the rest
GAMES_ONLY_TAUGHT = True   # True = the games only pick buttons that have taught angles
IK_TOL_MM = 0.01           # Newton's method stops when the tip is this close to the target
IK_MAX_IT = 20             # most Newton iterations before giving up
IK_GUESS = (60.0, -90.0)   # starting guess for (shoulder, elbow), degrees
IK_CHECK_DEG = 0.1         # Newton's answer must match the exact formula to within this

# ---------------------------------------------------------------- servos
# pulse_us = center_us + dir * us_per_deg * (joint_deg - center_deg)
# center_us, us_per_deg and center_deg come from calibrating each servo on the arm.
# min_deg and max_deg keep each joint inside its safe range.
JOINTS = ("base", "shoulder", "elbow", "wrist")
SERVOS = {
    "base":     {"pin": PIN_BASE,     "center_us": 1250, "us_per_deg": 11.2, "dir": 1, "center_deg": 0,   "min_deg": -55,  "max_deg": 80},
    "shoulder": {"pin": PIN_SHOULDER, "center_us": 1500, "us_per_deg": 6.7,  "dir": 1, "center_deg": 30,  "min_deg": 20,   "max_deg": 100},  # angle above horizontal
    "elbow":    {"pin": PIN_ELBOW,    "center_us": 1500, "us_per_deg": 10.0, "dir": 1, "center_deg": -85, "min_deg": -140, "max_deg": -40},  # bend relative to the upper arm
    "wrist":    {"pin": PIN_WRIST,    "center_us": 1500, "us_per_deg": 6.8,  "dir": 1, "center_deg": -30, "min_deg": -120, "max_deg": 20},   # bend relative to the forearm
}
CALIBRATION_FILE = "calibration.json"   # optional file on the Pico that overrides SERVOS
PWM_FREQ = 50              # servo pulses per second
PULSE_MIN_US = 500         # shortest pulse ever sent
PULSE_MAX_US = 2500        # longest pulse ever sent
SWEEP_MIN_US = 1000        # pulse range for first-time servo sweep tests
SWEEP_MAX_US = 2000
SPEED_DEG_S = 150.0        # top joint speed, degrees per second
EASE_MOVES = True          # True = moves speed up and slow down smoothly
HOVER_SETTLE_MS = 120      # pause above a button so the arm is still before pressing
GO_BEFORE_PRESS = False    # not used
ONE_JOINT_AT_A_TIME = False  # True = move shoulder, elbow and wrist one after another
BASE_SPEED_DEG_S = 120.0   # top turntable speed, degrees per second
BASE_SETTLE_MS = 80        # pause after a turntable swing before the arm moves
STEP_MS = 20               # time between servo updates during a move
PARK = {"base": 0.0, "shoulder": 80.0, "elbow": -110.0, "wrist": -60.0}   # resting pose, pusher pointing down

# ---------------------------------------------------------------- safety
ADC_VREF = 3.3             # analog reference voltage of the Pico
RAIL_ON_V = 1.5            # GP26 above this = servo supply on
RAIL_OFF_V = 1.0           # GP26 below this = servo supply off (the gap stops flicker)
RAIL_DIVIDER = 3.0         # supply volts = GP26 volts * 3

# ---------------------------------------------------------------- panel
DEBOUNCE_MS = 20           # a switch must read the same for this long to count

# ---------------------------------------------------------------- pressing
PRESS_STEP_MM = 1.0        # spacing of the planned descent poses
PRESS_DEPTH_MM = 8.0       # how far below the button top the arm may push
PRESS_SETTLE_MS = 60       # how long to read the switches after a move (longer than DEBOUNCE_MS)
SMOOTH_PRESS = True        # True = one continuous descent; False = step down 1 mm at a time
PRESS_SEGMENT_MS = 25      # time per millimeter of descent (bigger = slower press)
LED_DURING_PRESS = True    # True = the button's light stays on for the whole press
LED_SHOW_MS = 600          # if LED_DURING_PRESS is False: how long the light shows before the arm moves
LOG_FILE = "presses.csv"   # every press is added here (button, result, time_ms, source); None = don't save

# ---------------------------------------------------------------- teach mode
TAUGHT_FILE = "taught.json"

# ---------------------------------------------------------------- games
MODES = ("target practice", "simon", "copycat")
HOLD_START_MS = 1000       # hold Start this long to run the selected mode
TARGET_N = 10              # presses per target-practice game
SIMON_MAX = 8              # longest Simon sequence
SIMON_SHOW_MS = 500        # how long each light stays on when showing the sequence
SIMON_GAP_MS = 250         # gap between lights
COPYCAT_MAX = 8            # longest sequence a person can enter
COPYCAT_END_MS = 3000      # a pause this long ends the person's sequence
COPYCAT_FIRST_MS = 15000   # give up if nobody presses a button for this long
BLINK_MS = 300             # blink speed of the mode-select light
