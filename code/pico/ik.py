# ik.py - inverse kinematics: works out the joint angles that put the pusher tip on a button.
# Uses only math, so the same file runs on the Pico and on a laptop.
# Lengths in mm; angles in degrees going in and out.
import math

import config

D2R = math.pi / 180.0
R2D = 180.0 / math.pi


class Unreachable(Exception):
    """The target can't be reached, or the solution failed a check."""
    pass


# ---------------------------------------------------------------- planar 2-link solve
def closed_form(r, z, l1=config.L1, l2=config.L2):
    """Exact two-link formula (elbow up) for the wrist at (r, z) from the shoulder.
    Returns (shoulder, elbow) in degrees. Used to check Newton's answer."""
    c = (r * r + z * z - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c > 1.0 or c < -1.0:
        raise Unreachable("wrist target r=%.1f z=%.1f out of reach (c=%.3f)" % (r, z, c))
    t3 = -math.acos(c)
    t2 = math.atan2(z, r) + math.atan2(l2 * math.sin(-t3), l1 + l2 * math.cos(t3))
    return t2 * R2D, t3 * R2D


def newton(r, z, guess=config.IK_GUESS, tol=config.IK_TOL_MM, maxit=config.IK_MAX_IT,
           l1=config.L1, l2=config.L2):
    """Newton's method: start from a guess, measure how far the wrist misses (r, z),
    and correct both angles using the Jacobian, until the miss is under tol.
    Returns (shoulder, elbow, history, converged); history is the miss in mm at each try."""
    t2 = guess[0] * D2R
    t3 = guess[1] * D2R
    hist = []
    converged = False
    for _ in range(maxit):
        c2 = math.cos(t2)
        s2 = math.sin(t2)
        c23 = math.cos(t2 + t3)
        s23 = math.sin(t2 + t3)
        f1 = l1 * c2 + l2 * c23 - r     # how far the wrist misses, forward
        f2 = l1 * s2 + l2 * s23 - z     # and up
        res = math.sqrt(f1 * f1 + f2 * f2)
        hist.append(res)
        if res < tol:
            converged = True
            break
        j11 = -l1 * s2 - l2 * s23       # Jacobian: how the wrist moves per change in each angle
        j12 = -l2 * s23
        j21 = l1 * c2 + l2 * c23
        j22 = l2 * c23
        det = j11 * j22 - j12 * j21
        if abs(det) < 1e-9:          # arm straight or folded: Jacobian singular
            break
        t2 -= (j22 * f1 - j12 * f2) / det     # Newton step (inverse of the 2x2 Jacobian)
        t3 -= (-j21 * f1 + j11 * f2) / det
    return t2 * R2D, t3 * R2D, hist, converged


# ---------------------------------------------------------------- button targets
def reach():
    """Because the pusher sits D_LAT to the side, the arm reaches r_star forward and turns
    a little extra. Returns (r_star, extra turn in degrees)."""
    if config.D_LAT >= config.R_BTN:
        raise Unreachable("D_LAT >= R_BTN")
    r_star = math.sqrt(config.R_BTN * config.R_BTN - config.D_LAT * config.D_LAT)
    return r_star, math.asin(config.D_LAT / config.R_BTN) * R2D


def wrist_target(extra):
    """Where the wrist must be, relative to the shoulder, for the tip to be `extra` mm
    above the button top (20 = hover, 0 = touching, negative = pressing in)."""
    r_star, _ = reach()
    return r_star, config.H_CAP + extra + config.LP - config.SHOULDER_Z


def base_angle(button):
    """Turntable angle for button 1-4, in degrees."""
    _, shift = reach()
    return config.BUTTON_DEG[button - 1] + shift


def solve(r, z, guess=None):
    """Solve shoulder and elbow with Newton's method, check against the exact formula,
    then set the wrist so the pusher points straight down.
    Returns (shoulder, elbow, wrist, history). Raises Unreachable on any failure."""
    c2, c3 = closed_form(r, z)          # also rejects targets out of reach
    t2, t3, hist, ok = newton(r, z, guess or config.IK_GUESS)
    if not ok:
        raise Unreachable("Newton did not converge in %d iterations" % len(hist))
    if t3 >= 0:
        raise Unreachable("Newton found the elbow-down branch")
    if abs(t2 - c2) > config.IK_CHECK_DEG or abs(t3 - c3) > config.IK_CHECK_DEG:
        raise Unreachable("Newton and closed form disagree")
    t4 = -90.0 - t2 - t3                 # pusher pointing straight down
    return t2, t3, t4, hist


def solve_button(button, extra, guess=None):
    """All four joint angles that put the pusher tip `extra` mm above button 1-4."""
    r, z = wrist_target(extra)
    t2, t3, t4, _ = solve(r, z, guess)
    return {"base": base_angle(button), "shoulder": t2, "elbow": t3, "wrist": t4}


def within_limits(angles, servos=None):
    """True if every joint angle is inside its allowed range."""
    servos = servos or config.SERVOS
    for j in config.JOINTS:
        s = servos[j]
        if angles[j] < s["min_deg"] or angles[j] > s["max_deg"]:
            return False
    return True


# ---------------------------------------------------------------- forward kinematics (for checks)
def fk_plane(t2, t3, t4):
    """Positions of the shoulder, elbow, wrist and tip (forward, up) for given angles."""
    a2 = t2 * D2R
    a23 = (t2 + t3) * D2R
    a234 = (t2 + t3 + t4) * D2R
    e = (config.L1 * math.cos(a2), config.L1 * math.sin(a2))
    w = (e[0] + config.L2 * math.cos(a23), e[1] + config.L2 * math.sin(a23))
    t = (w[0] + config.LP * math.cos(a234), w[1] + config.LP * math.sin(a234))
    return [(0.0, 0.0), e, w, t]


def plane_to_plate(t1, r, s=None):
    """Base-plate (x, y) of a point r forward and s to the side of the turntable axis."""
    if s is None:
        s = config.D_LAT
    a = t1 * D2R
    fx, fy = math.sin(a), -math.cos(a)        # forward
    sx, sy = -math.cos(a), -math.sin(a)       # sideways (to the right, seen from behind the arm)
    return (config.AXIS_XY[0] + r * fx + s * sx, config.AXIS_XY[1] + r * fy + s * sy)


def tip_position(angles):
    """Pusher-tip (x, y, z) above the base plate for a set of joint angles."""
    pts = fk_plane(angles["shoulder"], angles["elbow"], angles["wrist"])
    r, z = pts[3]
    x, y = plane_to_plate(angles["base"], r)
    return x, y, z + config.SHOULDER_Z


def button_xy(button):
    """Center of button 1-4 on the base plate."""
    b = config.BUTTON_DEG[button - 1] * D2R
    return (config.AXIS_XY[0] + config.R_BTN * math.sin(b), config.AXIS_XY[1] - config.R_BTN * math.cos(b))
