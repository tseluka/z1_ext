#!/usr/bin/env python3
"""Record waypoints in the Gazebo sim while you jog the arm with sim_ctrl k (or the gamepad).

Run in the z1sim container, with z1_rail.launch and sim_ctrl k already running:

  python3 /z1_ext/teach/teach_record.py pick_demo      # -> teach/programs/pick_demo.json

Keys (this terminal must be focused):
  j  save current pose as a J waypoint (joint move, exact arm configuration)
  l  save current pose as an L waypoint (straight-line tool move)
  d  set dwell (pause, seconds) on the last waypoint
  s  set speed of the last waypoint (J: rad/s, L: m/s)
  u  undo last waypoint
  p  print waypoints
  w  write the file
  h  help
  q  quit
An existing file is loaded and appended to.
"""
import argparse
import os
import select
import sys
import termios
import threading
import tty

import rospy
from sensor_msgs.msg import JointState

import z1teach as zt

HELP = __doc__[__doc__.index("Keys"):__doc__.index("An existing")]


class JointListener:
    def __init__(self):
        self.lock = threading.Lock()
        self.pos = {}
        self.stamp = None
        rospy.Subscriber("/z1_gazebo/joint_states", JointState, self._cb, queue_size=1)

    def _cb(self, msg):
        with self.lock:
            self.pos = dict(zip(msg.name, msg.position))
            self.stamp = rospy.get_time()

    def snapshot(self):
        with self.lock:
            pos, stamp = dict(self.pos), self.stamp
        if stamp is None or any(j not in pos for j in zt.ARM_JOINTS):
            return None
        return ([pos[j] for j in zt.ARM_JOINTS],
                pos.get(zt.GRIPPER_JOINT, 0.0),
                pos.get(zt.RAIL_JOINT))


class Terminal:
    """cbreak mode for single keys, cooked mode for line prompts."""

    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)

    def __enter__(self):
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *a):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)

    def key(self, timeout=0.1):
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if r else None

    def prompt(self, text):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
        try:
            return input(text)
        finally:
            tty.setcbreak(self.fd)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program", help="program name (saved in teach/programs/) or path to a .json file")
    args = ap.parse_args()

    path = zt.program_path(args.program)
    if os.path.exists(path):
        prog = zt.load_program(path)
        print("loaded %s (%d waypoints); new ones are appended" % (path, len(prog["waypoints"])))
    else:
        prog = zt.new_program(os.path.splitext(os.path.basename(path))[0])
        print("new program %s" % path)

    try:
        model = zt.gripper_model()
    except Exception as e:  # posture is optional; replay recomputes it from q
        print("note: Z1 model unavailable (%s); posture will not be stored" % e)
        model = None

    rospy.init_node("teach_record", anonymous=True, disable_signals=True)
    joints = JointListener()
    print("waiting for /z1_gazebo/joint_states ...")
    while joints.snapshot() is None and not rospy.is_shutdown():
        rospy.sleep(0.1)
    print(HELP)

    dirty = False
    with Terminal() as term:
        while not rospy.is_shutdown():
            k = term.key()
            if k is None:
                continue
            wps = prog["waypoints"]
            if k in "jl":
                snap = joints.snapshot()
                if snap is None or rospy.get_time() - joints.stamp > 1.0:
                    print("no fresh joint states; is Gazebo running and unpaused?")
                    continue
                q, grip, rail = snap
                move = k.upper()
                posture = zt.posture_of(model, q) if model else None
                wps.append(zt.make_waypoint(move, q, grip, rail, posture))
                dirty = True
                print("saved", zt.format_waypoint(len(wps) - 1, wps[-1]))
            elif k == "d" and wps:
                try:
                    wps[-1]["dwell"] = max(0.0, float(term.prompt("dwell for wp %d [s]: " % (len(wps) - 1))))
                    dirty = True
                    print(zt.format_waypoint(len(wps) - 1, wps[-1]))
                except ValueError:
                    print("not a number")
            elif k == "s" and wps:
                m = wps[-1]["move"]
                unit = "rad/s" if m == "J" else "m/s"
                try:
                    v = float(term.prompt("speed for wp %d (%s, max %.2f) [%s]: " % (len(wps) - 1, m, zt.MAX_SPEED[m], unit)))
                    if 0 < v <= zt.MAX_SPEED[m]:
                        wps[-1]["speed"] = v
                        dirty = True
                        print(zt.format_waypoint(len(wps) - 1, wps[-1]))
                    else:
                        print("out of range")
                except ValueError:
                    print("not a number")
            elif k == "u" and wps:
                print("removed", zt.format_waypoint(len(wps) - 1, wps.pop()))
                dirty = True
            elif k == "p":
                for i, wp in enumerate(wps):
                    print(zt.format_waypoint(i, wp))
                if not wps:
                    print("(no waypoints)")
            elif k == "w":
                zt.save_program(prog, path)
                dirty = False
                print("wrote %s (%d waypoints)" % (path, len(wps)))
            elif k == "h":
                print(HELP)
            elif k == "q":
                if dirty and term.prompt("unsaved changes, write them? [Y/n] ").strip().lower() != "n":
                    zt.save_program(prog, path)
                    print("wrote %s (%d waypoints)" % (path, len(prog["waypoints"])))
                break
    rospy.signal_shutdown("done")


if __name__ == "__main__":
    main()
