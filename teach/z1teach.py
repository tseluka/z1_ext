"""Shared code for teach-in-sim / replay-on-real: program files, the Z1 model, the safety checker.

Runs in the z1sim container (Python 3.8, Ubuntu 20.04). The host's Python 3.14 build of
unitree_arm_interface segfaults inside Unitree's closed libZ1_SDK (built against Eigen 3,
Arch ships Eigen 5), so everything here uses the py38 module from z1_sdk/lib.
"""
import ctypes
import datetime
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
SDK_LIB = os.path.join(REPO, "z1_sdk", "lib")
PROGRAM_DIR = os.path.join(HERE, "programs")
LOG_DIR = os.path.join(HERE, "logs")

FORMAT_VERSION = 1
MOVES = ("J", "L")
DEFAULT_SPEED = {"J": 0.8, "L": 0.2}     # J: rad/s (fastest joint), L: m/s (tool)
MAX_SPEED = {"J": 3.0, "L": 0.5}         # checker refuses anything faster
GRIPPER_MIN, GRIPPER_MAX = -math.pi / 2, 0.0   # z1_description const.xacro
RAIL_MIN, RAIL_MAX = -0.50, 0.50               # soft limits, same as RailTeleop
JOINT_MARGIN = 0.02                            # rad kept away from each joint limit

ARM_JOINTS = ["joint%d" % i for i in range(1, 7)]
GRIPPER_JOINT = "jointGripper"
RAIL_JOINT = "rail_joint"


# ---------------------------------------------------------------- SDK / model
_sdk = None


def sdk():
    """Import unitree_arm_interface from z1_sdk/lib (preloads libZ1_SDK so no LD_LIBRARY_PATH is needed)."""
    global _sdk
    if _sdk is None:
        ctypes.CDLL(os.path.join(SDK_LIB, "libZ1_SDK_x86_64.so"), mode=ctypes.RTLD_GLOBAL)
        if SDK_LIB not in sys.path:
            sys.path.insert(0, SDK_LIB)
        import unitree_arm_interface
        _sdk = unitree_arm_interface
    return _sdk


def gripper_model():
    """Z1 model with the Unitree gripper, the same frame ArmInterface(hasGripper=True) uses."""
    u = sdk()
    return u.Z1Model(np.array([0.0382, 0.0, 0.0]), 0.80225,
                     np.array([0.0037, 0.0014, -0.0003]),
                     np.diag([0.00057593, 0.00099960, 0.00106337]))


def posture_of(model, q):
    """[roll, pitch, yaw, x, y, z] of the tool for joint angles q (arm base frame)."""
    return np.asarray(sdk().homoToPosture(model.forwardKinematics(np.asarray(q, float), 6)), float)


# ---------------------------------------------------------------- program files
def new_program(name, source="sim"):
    return {"version": FORMAT_VERSION, "name": name,
            "created": datetime.datetime.now().isoformat(timespec="seconds"),
            "source": source, "tool": "unitree_gripper", "waypoints": []}


def make_waypoint(move, q, gripper, rail, posture=None, speed=None, dwell=0.0):
    wp = {"move": move,
          "q": [round(float(x), 6) for x in q],
          "gripper": round(float(gripper), 6),
          "rail": None if rail is None else round(float(rail), 6),
          "speed": DEFAULT_SPEED[move] if speed is None else float(speed),
          "dwell": float(dwell)}
    if posture is not None:
        wp["posture"] = [round(float(x), 6) for x in posture]
    return wp


def program_path(name_or_path):
    if os.sep in name_or_path or name_or_path.endswith(".json"):
        return os.path.abspath(name_or_path)
    return os.path.join(PROGRAM_DIR, name_or_path + ".json")


def load_program(path):
    with open(path) as f:
        return json.load(f)


def save_program(prog, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(prog, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)


def format_waypoint(i, wp):
    q = " ".join("%6.3f" % x for x in wp["q"])
    rail = "  -   " if wp.get("rail") is None else "%+.3f" % wp["rail"]
    unit = "rad/s" if wp["move"] == "J" else "m/s"
    return "%3d %s q=[%s] grip=%6.3f rail=%s speed=%.2f%s dwell=%.1fs" % (
        i, wp["move"], q, wp["gripper"], rail, wp["speed"], unit, wp.get("dwell", 0.0))


# ---------------------------------------------------------------- checker
def _interp_line(p0, p1, n):
    """Positions/orientations linearly interpolated between two postures (n+1 samples incl. ends)."""
    return [p0 + (p1 - p0) * (k / float(n)) for k in range(n + 1)]


def check_program(prog, min_z=0.02, samples=25):
    """Return (errors, warnings), lists of strings. Empty errors means the program may be replayed."""
    errors, warnings = [], []
    if prog.get("version") != FORMAT_VERSION:
        errors.append("unsupported format version %r (expected %d)" % (prog.get("version"), FORMAT_VERSION))
        return errors, warnings
    wps = prog.get("waypoints") or []
    if not wps:
        errors.append("program has no waypoints")
        return errors, warnings

    u = sdk()
    model = gripper_model()
    qmin = np.array(model.getJointQMin()) + JOINT_MARGIN
    qmax = np.array(model.getJointQMax()) - JOINT_MARGIN

    def bad_joints(q):
        return [j + 1 for j in range(6) if not (qmin[j] <= q[j] <= qmax[j])]

    prev_q = None
    for i, wp in enumerate(wps):
        tag = "wp %d" % i
        move = wp.get("move")
        if move not in MOVES:
            errors.append("%s: move must be J or L, got %r" % (tag, move))
            continue
        try:
            q = np.array(wp["q"], float)
            assert q.shape == (6,) and np.all(np.isfinite(q))
        except Exception:
            errors.append("%s: q must be 6 finite numbers" % tag)
            continue
        out = bad_joints(q)
        if out:
            errors.append("%s: joint(s) %s outside limits (with %.2f rad margin)" % (tag, out, JOINT_MARGIN))
        g = wp.get("gripper", 0.0)
        if not (GRIPPER_MIN - 1e-6 <= g <= GRIPPER_MAX + 1e-6):
            errors.append("%s: gripper %.3f outside [%.3f, %.3f]" % (tag, g, GRIPPER_MIN, GRIPPER_MAX))
        rail = wp.get("rail")
        if rail is not None and not (RAIL_MIN <= rail <= RAIL_MAX):
            errors.append("%s: rail %.3f outside [%.2f, %.2f] m" % (tag, rail, RAIL_MIN, RAIL_MAX))
        speed = wp.get("speed", DEFAULT_SPEED[move])
        if not (0 < speed <= MAX_SPEED[move]):
            errors.append("%s: %s speed %.3f outside (0, %.2f]" % (tag, move, speed, MAX_SPEED[move]))
        if wp.get("dwell", 0.0) < 0:
            errors.append("%s: negative dwell" % tag)

        z = posture_of(model, q)[5]
        if z < min_z:
            errors.append("%s: tool z %.3f m below --min-z %.3f m" % (tag, z, min_z))

        if prev_q is None:
            if move == "L":
                warnings.append("wp 0 is L; replay reaches the first waypoint with a joint move anyway")
        elif move == "J" or out:
            low = min(posture_of(model, prev_q + (q - prev_q) * (k / float(samples)))[5]
                      for k in range(samples + 1))
            if low < min_z:
                errors.append("%s: J move from wp %d dips to tool z %.3f m (< %.3f)" % (tag, i - 1, low, min_z))
        else:
            # L: walk the straight line with IK, tracking the previous solution like the controller does
            p0, p1 = posture_of(model, prev_q), posture_of(model, q)
            q_track = prev_q.copy()
            for k, p in enumerate(_interp_line(p0, p1, samples)[1:], 1):
                if p[5] < min_z:
                    errors.append("%s: L move from wp %d dips to tool z %.3f m (< %.3f)" % (tag, i - 1, p[5], min_z))
                    break
                ok, q_k = model.inverseKinematics(u.postureToHomo(p), q_track, False)
                if not ok:
                    errors.append("%s: L move from wp %d has no IK solution at %d%% of the line" % (tag, i - 1, 100 * k // samples))
                    break
                q_k = np.array(q_k, float)
                if np.max(np.abs(q_k - q_track)) > 0.5:
                    errors.append("%s: L move from wp %d flips arm configuration at %d%% of the line" % (tag, i - 1, 100 * k // samples))
                    break
                if model.checkInSingularity(q_k):
                    errors.append("%s: L move from wp %d passes near a singularity at %d%% of the line" % (tag, i - 1, 100 * k // samples))
                    break
                q_track = q_k
            else:
                if np.max(np.abs(q_track - q)) > 0.05:
                    errors.append("%s: L move from wp %d ends in a different arm configuration than recorded "
                                  "(max joint diff %.2f rad); use J" % (tag, i - 1, np.max(np.abs(q_track - q))))
        prev_q = q
    return errors, warnings
