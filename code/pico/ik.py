# ik.py - inverse kinematics for the button-pressing arm (CODE_SPEC section 6).
# Pure Python (math only): the same file runs on the Pico (MicroPython) and the laptop.
# Units: mm inside, degrees at every interface. Joint names/conventions: CODE_SPEC section 5.
import math

import config

D2R = math.pi / 180.0
R2D = 180.0 / math.pi


class Unreachable(Exception):
    pass


# ---------------------------------------------------------------- planar 2-link solve
def closed_form(r, z, l1=config.L1, l2=config.L2):
    """Elbow-up (theta3 < 0) closed form for the wrist at (r, z) from the shoulder axis.
    Returns (theta2, theta3) in degrees. Raises Unreachable if |c| > 1."""
    c = (r * r + z * z - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c > 1.0 or c < -1.0:
        raise Unreachable("wrist target r=%.1f z=%.1f out of reach (c=%.3f)" % (r, z, c))
    t3 = -math.acos(c)
    t2 = math.atan2(z, r) + math.atan2(l2 * math.sin(-t3), l1 + l2 * math.cos(t3))
    return t2 * R2D, t3 * R2D


def newton(r, z, guess=config.IK_GUESS, tol=config.IK_TOL_MM, maxit=config.IK_MAX_IT,
           l1=config.L1, l2=config.L2):
    """Newton's method on F(theta) = 0 (CODE_SPEC section 6).
    guess = (theta2, theta3) in degrees. Returns (theta2, theta3, history, converged);
    history = residual |F| in mm at every evaluation, so len(history) is the iteration
    count used in the CODE_SPEC test-vector table."""
    t2 = guess[0] * D2R
    t3 = guess[1] * D2R
    hist = []
    converged = False
    for _ in range(maxit):
        c2 = math.cos(t2)
        s2 = math.sin(t2)
        c23 = math.cos(t2 + t3)
        s23 = math.sin(t2 + t3)
        f1 = l1 * c2 + l2 * c23 - r
        f2 = l1 * s2 + l2 * s23 - z
        res = math.sqrt(f1 * f1 + f2 * f2)
        hist.append(res)
        if res < tol:
            converged = True
            break
        j11 = -l1 * s2 - l2 * s23
        j12 = -l2 * s23
        j21 = l1 * c2 + l2 * c23
        j22 = l2 * c23
        det = j11 * j22 - j12 * j21
        if abs(det) < 1e-9:          # arm straight or folded: Jacobian singular
            break
        t2 -= (j22 * f1 - j12 * f2) / det
        t3 -= (-j21 * f1 + j11 * f2) / det
    return t2 * R2D, t3 * R2D, hist, converged


# ---------------------------------------------------------------- button targets
def reach():
    """(r_star, theta1 shift in degrees) from the sideways offset D_LAT."""
    if config.D_LAT >= config.R_BTN:
        raise Unreachable("D_LAT >= R_BTN")
    r_star = math.sqrt(config.R_BTN * config.R_BTN - config.D_LAT * config.D_LAT)
    return r_star, math.asin(config.D_LAT / config.R_BTN) * R2D


def wrist_target(extra):
    """(r*, z*) of the wrist from the shoulder axis. extra = 20 hover, 0 touch, < 0 pressing."""
    r_star, _ = reach()
    return r_star, config.H_CAP + extra + config.LP - config.SHOULDER_Z


def base_angle(button):
    """theta1 for button 1..4 (degrees)."""
    _, shift = reach()
    return config.BUTTON_DEG[button - 1] + shift


def solve(r, z, guess=None):
    """Solve the planar part with Newton, checked against the closed form.
    Returns (theta2, theta3, theta4, history). Raises Unreachable on any failure:
    the caller must never clamp a rejected target into a wrong pose."""
    c2, c3 = closed_form(r, z)          # also rejects |c| > 1
    t2, t3, hist, ok = newton(r, z, guess or config.IK_GUESS)
    if not ok:
        raise Unreachable("Newton did not converge in %d iterations" % len(hist))
    if t3 >= 0:
        raise Unreachable("Newton found the elbow-down branch")
    if abs(t2 - c2) > config.IK_CHECK_DEG or abs(t3 - c3) > config.IK_CHECK_DEG:
        raise Unreachable("Newton and closed form disagree")
    t4 = -90.0 - t2 - t3                 # pencil vertical
    return t2, t3, t4, hist


def solve_button(button, extra, guess=None):
    """Joint angles (dict, degrees) to put the eraser tip `extra` mm above the cap of
    button 1..4, pencil vertical. Raises Unreachable."""
    r, z = wrist_target(extra)
    t2, t3, t4, _ = solve(r, z, guess)
    return {"base": base_angle(button), "shoulder": t2, "elbow": t3, "wrist": t4}


def within_limits(angles, servos=None):
    """True if every joint angle is inside its calibrated [min_deg, max_deg]."""
    servos = servos or config.SERVOS
    for j in config.JOINTS:
        s = servos[j]
        if angles[j] < s["min_deg"] or angles[j] > s["max_deg"]:
            return False
    return True


# ---------------------------------------------------------------- forward kinematics (sim, checks)
def fk_plane(t2, t3, t4):
    """Points in the arm plane (r forward, z up) relative to the shoulder axis:
    shoulder, elbow, wrist, tip."""
    a2 = t2 * D2R
    a23 = (t2 + t3) * D2R
    a234 = (t2 + t3 + t4) * D2R
    e = (config.L1 * math.cos(a2), config.L1 * math.sin(a2))
    w = (e[0] + config.L2 * math.cos(a23), e[1] + config.L2 * math.sin(a23))
    t = (w[0] + config.LP * math.cos(a234), w[1] + config.LP * math.sin(a234))
    return [(0.0, 0.0), e, w, t]


def plane_to_plate(t1, r, s=None):
    """Base-plate (x, y) of a point r forward and s sideways (+s side) of the axis at base angle t1."""
    if s is None:
        s = config.D_LAT
    a = t1 * D2R
    fx, fy = math.sin(a), -math.cos(a)        # forward
    sx, sy = -math.cos(a), -math.sin(a)       # +s (right-hand side seen from behind the arm)
    return (config.AXIS_XY[0] + r * fx + s * sx, config.AXIS_XY[1] + r * fy + s * sy)


def tip_position(angles):
    """Eraser-tip (x, y, z) on the base plate for a joint-angle dict."""
    pts = fk_plane(angles["shoulder"], angles["elbow"], angles["wrist"])
    r, z = pts[3]
    x, y = plane_to_plate(angles["base"], r)
    return x, y, z + config.SHOULDER_Z


def button_xy(button):
    """Button center on the base plate (CODE_SPEC table)."""
    b = config.BUTTON_DEG[button - 1] * D2R
    return (config.AXIS_XY[0] + config.R_BTN * math.sin(b), config.AXIS_XY[1] - config.R_BTN * math.cos(b))
