#!/usr/bin/env python3
"""Replay a taught program on the sim (sim_ctrl, SDK mode) or the real Z1 (z1_ctrl, SDK mode).

Run in the z1sim container (it shares the host network, so it reaches z1_ctrl on the host too):

  python3 /z1_ext/teach/teach_replay.py pick_demo --target sim
  python3 /z1_ext/teach/teach_replay.py pick_demo --target real --step --speed-scale 0.2

The controller must be running in SDK mode (no `k`): ./sim_ctrl  or  sudo ./z1_ctrl
J waypoints are streamed as smooth joint paths (exact recorded configuration);
L waypoints use MoveL (straight tool line) and are checked against the recorded joints afterwards.
Rail positions are replayed in the sim only; the real run skips them.
"""
import argparse
import csv
import datetime
import os
import sys
import time

import numpy as np

import z1teach as zt

GRIPPER_SPEED = 1.5        # rad/s
MIN_MOVE_TIME = 0.4        # s
Q_TOL = {"J": 0.05, "L": 0.08}   # rad: stop if the arm ends further than this from the recorded joints
RAIL_SPEED, RAIL_ACCEL, RAIL_TOL = 0.2, 0.5, 0.005


class Abort(Exception):
    pass


# ---------------------------------------------------------------- sim rail
class SimRail:
    def __init__(self):
        import rospy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64
        self.rospy, self.Float64 = rospy, Float64
        rospy.init_node("teach_replay", anonymous=True, disable_signals=True)
        self.pos = None
        rospy.Subscriber("/z1_gazebo/joint_states", JointState, self._cb, queue_size=1)
        self.pub = rospy.Publisher("/z1_gazebo/rail_controller/command", Float64, queue_size=1)
        t0 = time.monotonic()
        while self.pos is None:
            if time.monotonic() - t0 > 5:
                raise Abort("no rail_joint in /z1_gazebo/joint_states (is z1_rail.launch running?)")
            time.sleep(0.05)

    def _cb(self, msg):
        if zt.RAIL_JOINT in msg.name:
            self.pos = msg.position[msg.name.index(zt.RAIL_JOINT)]

    def move(self, target, hold):
        """Trapezoidal profile like RailTeleop; hold() keeps the arm commanded meanwhile."""
        x, v, dt = self.pos, 0.0, 0.01
        sign = 1.0 if target > x else -1.0
        while abs(target - x) > 1e-6:
            d = abs(target - x)
            v = min(RAIL_SPEED, v + RAIL_ACCEL * dt, (2 * RAIL_ACCEL * d) ** 0.5)
            x = target if v * dt >= d else x + sign * v * dt
            self.pub.publish(self.Float64(x))
            hold()
            time.sleep(dt)
        t0 = time.monotonic()
        while abs(self.pos - target) > RAIL_TOL and time.monotonic() - t0 < 3.0:
            self.pub.publish(self.Float64(target))
            hold()
            time.sleep(dt)
        return self.pos


# ---------------------------------------------------------------- arm helpers
def quintic(T, t):
    s = min(max(t / T, 0.0), 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, (30 * s**2 - 60 * s**3 + 30 * s**4) / T


class Replayer:
    def __init__(self, args, prog):
        self.args, self.prog = args, prog
        self.u = zt.sdk()
        self.arm = self.u.ArmInterface(hasGripper=True)
        self.dt = self.arm._ctrlComp.dt
        self.model = self.arm._ctrlComp.armModel
        self.tracking = False
        self.rail = None
        self.rail_warned = False
        self.log_rows = []

    # -- state
    def q(self):
        return np.array(self.arm.lowstate.getQ(), float)

    def grip(self):
        return float(np.array(self.arm.lowstate.getGripperQ()).ravel()[0])

    def wait_for_controller(self, timeout=3.0):
        valid = set(int(v) for v in self.u.ArmFSMState.__members__.values()) - {int(self.u.ArmFSMState.INVALID)}
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            try:
                if int(self.arm.getCurrentState()) in valid:
                    return
            except (TypeError, ValueError):
                pass
            time.sleep(0.05)
        raise Abort("no answer from the controller on 127.0.0.1:8071. Start it in SDK mode "
                    "(./sim_ctrl or sudo ./z1_ctrl, without k)")

    # -- motion
    def start_track(self):
        self.arm.q, self.arm.qd = self.q(), np.zeros(6)
        self.arm.gripperQ = self.grip()
        self.arm.startTrack(self.u.ArmFSMState.JOINTCTRL)
        self.tracking = True
        self.hold_q, self.hold_g = self.q(), self.grip()

    def hold(self):
        if self.tracking:
            self.arm.setArmCmd(self.hold_q, np.zeros(6), np.zeros(6))
            self.arm.setGripperCmd(self.hold_g, 0.0, 0.0)

    def sleep_holding(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.hold()
            time.sleep(self.dt)

    def move_j(self, q1, g1, speed):
        if not self.tracking:
            self.start_track()
        q0, g0 = self.hold_q.copy(), self.hold_g
        dq, dg = q1 - q0, g1 - g0
        # quintic peak velocity = 1.875 * delta / T
        T = max(MIN_MOVE_TIME, 1.875 * np.max(np.abs(dq)) / speed, 1.875 * abs(dg) / GRIPPER_SPEED)
        t0 = time.monotonic()
        nxt = t0
        while True:
            t = time.monotonic() - t0
            s, sd = quintic(T, t)
            self.arm.setArmCmd(q0 + dq * s, dq * sd, np.zeros(6))
            self.arm.setGripperCmd(g0 + dg * s, dg * sd, 0.0)
            if t >= T:
                break
            nxt += self.dt
            time.sleep(max(0.0, nxt - time.monotonic()))
        self.hold_q, self.hold_g = q1.copy(), g1
        self.sleep_holding(0.3)   # settle
        return T

    def move_l(self, q1, g1, speed):
        posture = zt.posture_of(self.model, q1)
        self.tracking = False
        t0 = time.monotonic()
        self.arm.MoveL(posture, g1, speed)   # blocks until done; FSM returns to JOINTCTRL
        T = time.monotonic() - t0
        self.start_track()                   # hold where MoveL ended
        return T

    # -- program
    def run(self):
        a = self.args
        wps = self.prog["waypoints"]
        has_rail = any(wp.get("rail") is not None for wp in wps)
        if a.target == "sim" and has_rail and not a.no_rail:
            self.rail = SimRail()

        self.arm.loopOn()
        try:
            self.wait_for_controller()
        except Abort as e:
            self.arm.loopOff()
            print("STOP:", e)
            return 1
        try:
            print("controller answered; moving to start pose")
            self.arm.backToStart()
            self.start_track()
            for loop in range(a.loop):
                for i, wp in enumerate(wps):
                    self.waypoint(loop, i, wp)
            print("program done")
            if not a.no_home:
                print("back to start")
                self.tracking = False
                self.arm.backToStart()
            return 0
        except (KeyboardInterrupt, Abort) as e:
            self.stop(e)
            return 1
        finally:
            self.arm.loopOff()
            self.write_log()

    def waypoint(self, loop, i, wp):
        a = self.args
        move = "J" if i == 0 else wp["move"]          # first waypoint: always reach it by a joint move
        q1, g1 = np.array(wp["q"], float), float(wp.get("gripper", 0.0))
        speed = wp.get("speed", zt.DEFAULT_SPEED[wp["move"]])
        speed = (speed if move == wp["move"] else zt.DEFAULT_SPEED["J"]) * a.speed_scale
        print(zt.format_waypoint(i, wp) + ("  [loop %d]" % (loop + 1) if a.loop > 1 else ""))
        if a.step:
            input("  Enter = go, Ctrl+C = stop ")

        rail_meas = None
        if wp.get("rail") is not None:
            if self.rail:
                rail_meas = self.rail.move(wp["rail"], self.hold)
            elif not self.rail_warned:
                print("  (rail positions skipped on this target)")
                self.rail_warned = True

        T = self.move_j(q1, g1, speed) if move == "J" else self.move_l(q1, g1, speed)
        q_meas = self.q()
        err = float(np.max(np.abs(q_meas - q1)))
        msg = "  %s %.2fs  max joint error %.4f rad" % (move, T, err)
        if rail_meas is not None:
            msg += "  rail error %.1f mm" % (1000 * abs(rail_meas - wp["rail"]))
        print(msg)
        self.log_rows.append([loop, i, move, round(T, 3), err] + list(q1) + list(q_meas)
                             + [g1, self.grip(), wp.get("rail"), rail_meas])
        if err > Q_TOL[move]:
            raise Abort("wp %d: arm is %.3f rad away from the recorded joints, stopping" % (i, err))
        if wp.get("dwell", 0.0) > 0:
            self.sleep_holding(wp["dwell"])

    def stop(self, why):
        print("\nSTOP: %s" % (why if str(why) else "Ctrl+C"))
        if self.tracking:
            self.hold_q, self.hold_g = self.q(), self.grip()
            self.sleep_holding(0.2)
            print("holding current pose")
        try:
            ans = input("move back to start pose now? [y/N] ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            ans = ""
        if ans == "y":
            self.tracking = False
            self.arm.backToStart()

    def write_log(self):
        if not self.log_rows:
            return
        os.makedirs(zt.LOG_DIR, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        path = os.path.join(zt.LOG_DIR, "%s_%s_%s.csv" % (self.prog.get("name", "prog"), self.args.target, stamp))
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["loop", "wp", "move", "time_s", "max_err_rad"]
                       + ["q%d_cmd" % j for j in range(1, 7)] + ["q%d_meas" % j for j in range(1, 7)]
                       + ["grip_cmd", "grip_meas", "rail_cmd", "rail_meas"])
            w.writerows(self.log_rows)
        print("log:", path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program", help="program name (in teach/programs/) or path to a .json file")
    ap.add_argument("--target", choices=["sim", "real"], required=True)
    ap.add_argument("--speed-scale", type=float, default=None,
                    help="multiply every waypoint speed (default 1.0 sim, 0.3 real; max 1.0)")
    ap.add_argument("--step", action="store_true", help="press Enter before each waypoint")
    ap.add_argument("--loop", type=int, default=1, help="repeat the program N times")
    ap.add_argument("--min-z", type=float, default=0.02, help="checker: lowest tool height, m")
    ap.add_argument("--no-rail", action="store_true", help="ignore rail positions in the sim too")
    ap.add_argument("--no-home", action="store_true", help="stay at the last waypoint instead of backToStart")
    args = ap.parse_args()
    if args.speed_scale is None:
        args.speed_scale = 1.0 if args.target == "sim" else 0.3
    if not (0 < args.speed_scale <= 1.0):
        ap.error("--speed-scale must be in (0, 1]")
    if args.loop < 1:
        ap.error("--loop must be >= 1")

    path = zt.program_path(args.program)
    prog = zt.load_program(path)
    errors, warnings = zt.check_program(prog, min_z=args.min_z)
    for w in warnings:
        print("WARNING:", w)
    if errors:
        for e in errors:
            print("ERROR:", e)
        print("checker failed; fix the program (teach_check.py shows details). Not moving.")
        return 1
    print("%s: %d waypoints, checker OK, target=%s, speed x%.2f"
          % (path, len(prog["waypoints"]), args.target, args.speed_scale))

    if args.target == "real":
        print("\nREAL ARM. The sim does not know your table, fixtures or obstacles.")
        print("  - e-stop in your hand, nobody inside the arm's reach")
        print("  - first run: --step and --speed-scale 0.2 or lower")
        print("  - Ctrl+C stops between control steps; during an L move only the e-stop stops at once")
        if input("type yes to start: ").strip() != "yes":
            print("not started")
            return 1

    return Replayer(args, prog).run()


if __name__ == "__main__":
    sys.exit(main())
