#!/usr/bin/env python3
"""Teach mode for the Gazebo Z1: record a take and save it as a real Z1 teach file.

Run on the host, in its own terminal next to sim_ctrl (or z1_gamepad.py):

    python3 z1_controller/sim/z1_teach_sim.py

    s       start / stop recording
    q       quit (Ctrl-C also quits; a take in progress is discarded)

Move the arm with sim_ctrl as usual (2 = joint space, 3 = Cartesian, or the gamepad). This
script only listens to the joint states and never commands the arm. When you stop, it asks
for a name and writes

    z1_controller/config/Traj_<name>.csv

which is the file the real teach mode (key 7) writes and teach-repeat (key 8) reads.

Format (what libZ1's State_Teach writes), one row per 4 ms control tick:

    <i>, q1..q6, gripperQ, qd1..qd6, gripperQd,

q and qd are low-passed at 3 Hz, the same as LowlevelState::getQFiltered()/getQdFiltered() on
the real arm. The sim's IOROS doesn't apply that filter, which is why Unitree's own key 7 in sim
records zeros. The gripper columns are raw. Ticks follow sim time (/clock), so replay on the
real arm runs at the speed you jogged. The rail isn't recorded.
"""
import math
import os
import re
import select
import sys
import termios
import threading
import time
import tty

DT = 1.0 / 250.0        # controller tick (ctrlComp->dt)
FILTER_FC = 3.0         # Hz, LowlevelState's LPFilter cutoff
MIN_ROWS = 50           # 0.2 s; shorter takes are dropped
NAME_RE = re.compile(r"^[A-Za-z0-9_-]+$")   # Unitree reads the name with `cin >>`

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_DIR = os.path.normpath(os.path.join(HERE, "..", "config"))
CONTAINER = "z1sim"
CONTAINER_SCRIPT = "/z1_ext/z1_controller/sim/z1_teach_sim.py"
ROS_ENV = "source /opt/ros/noetic/setup.bash && source ~/catkin_ws/devel/setup.bash"
JOINT_NAMES = ["Joint0%d" % i for i in range(1, 7)] + ["gripper"]
TOPICS = ["/z1_gazebo/Joint0%d_controller/state" % i for i in range(1, 7)] + \
         ["/z1_gazebo/gripper_controller/state"]

RST, DIM = "\033[0m", "\033[2m"
RED_BAR, GREEN_BAR = "\033[1;97;41m", "\033[1;97;42m"
YELLOW = "\033[1;33m"


def say(msg=""):
    sys.stdout.write("\r\033[K" + msg + "\r\n")
    sys.stdout.flush()


ANSI_RE = re.compile(r"\033\[[0-9;]*m")


def status(msg):
    """Redraw the one-line status in place. Cut to the terminal width so it never wraps."""
    try:
        width = os.get_terminal_size().columns - 1
    except OSError:
        width = 79
    out, visible, pos = [], 0, 0
    for m in ANSI_RE.finditer(msg):
        text = msg[pos:m.start()][:max(0, width - visible)]
        out.append(text)
        visible += len(text)
        out.append(m.group())
        pos = m.end()
    out.append(msg[pos:][:max(0, width - visible)])
    sys.stdout.write("\r\033[K" + "".join(out) + RST)
    sys.stdout.flush()


def banner(text, style):
    try:
        width = os.get_terminal_size().columns
    except OSError:
        width = 80
    say(style + text.center(min(width, 100)) + RST)


class Recorder:
    """Keeps the filtered joint state on sim time and appends a row every 4 ms while recording."""

    def __init__(self, rospy, MotorState, Clock):
        self.lock = threading.Lock()
        self.q = [0.0] * 7
        self.dq = [0.0] * 7
        self.seen_t = [-1e9] * 7       # wall time of each joint's last message
        self.w = 1.0 / (1.0 + 1.0 / (2.0 * math.pi * DT * FILTER_FC))
        self.qf = self.dqf = None
        self.next_tick = None
        self.last_tick = 0.0           # wall time of the last recorded tick
        self.last_clock = 0.0          # wall time of the last /clock message
        self.recording = False
        self.rows = []
        for i, t in enumerate(TOPICS):
            rospy.Subscriber(t, MotorState, self._on_joint, i, queue_size=1)
        rospy.Subscriber("/clock", Clock, self._on_clock, queue_size=10)

    def _on_joint(self, msg, i):
        with self.lock:
            self.q[i], self.dq[i] = msg.q, msg.dq
            self.seen_t[i] = time.monotonic()

    def _on_clock(self, msg):
        now = msg.clock.to_sec()
        with self.lock:
            self.last_clock = time.monotonic()
            if self._missing():
                return
            if self.next_tick is None or now < self.next_tick - 1.0:   # first tick / sim reset
                self.next_tick = now
            while self.next_tick <= now:
                self._tick()
                self.next_tick += DT
            self.last_tick = time.monotonic()

    def _missing(self):
        """Arm joints with no state message in the last 0.5 s (the gripper is optional)."""
        now = time.monotonic()
        return [JOINT_NAMES[i] for i in range(6) if now - self.seen_t[i] > 0.5]

    def _tick(self):
        q, dq = self.q[:6], self.dq[:6]
        if self.qf is None:
            self.qf, self.dqf = list(q), list(dq)
        else:
            w = self.w
            self.qf = [w * a + (1 - w) * b for a, b in zip(q, self.qf)]
            self.dqf = [w * a + (1 - w) * b for a, b in zip(dq, self.dqf)]
        if self.recording:
            self.rows.append(self.qf + [self.q[6]] + self.dqf + [self.dq[6]])

    def start(self):
        with self.lock:
            self.rows = []
            self.recording = True

    def stop(self):
        with self.lock:
            self.recording = False
            return self.rows

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            if now - self.last_tick < 1.0:
                state = "live"
            elif now - self.last_clock < 1.0:
                state = "no_joints:" + ",".join(self._missing())   # sim runs, joints silent
            else:
                state = "no_clock"      # Gazebo not running or paused
            return state, len(self.rows), list(self.qf or [0.0] * 6)


def write_traj(path, rows):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        for i, row in enumerate(rows):
            f.write("%d, " % i + "".join("%.6f, " % v for v in row) + "\n")
    os.replace(tmp, path)
    # The container runs as root; give the file to whoever owns config/ on the host.
    st = os.stat(CONFIG_DIR)
    try:
        os.chown(path, st.st_uid, st.st_gid)
    except OSError:
        pass


def ask(prompt, old_attrs):
    """Read a line in normal (cooked) terminal mode."""
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attrs)
    try:
        return input(prompt).strip()
    finally:
        tty.setcbreak(sys.stdin)


def save_dialog(rows, old_attrs):
    secs = len(rows) * DT
    if len(rows) < MIN_ROWS:
        say(YELLOW + "Take too short (%.2f s), discarded." % secs + RST)
        return
    say("Recorded %d rows (%.2f s)." % (len(rows), secs))
    while True:
        name = ask("Type in the name of this record: ", old_attrs)
        if not name:
            if ask("Discard this take? [y/N] ", old_attrs).lower() == "y":
                say(YELLOW + "Discarded." + RST)
                return
            continue
        if not NAME_RE.match(name):
            say(YELLOW + "Use letters, digits, _ and - only." + RST)
            continue
        path = os.path.join(CONFIG_DIR, "Traj_%s.csv" % name)
        if os.path.exists(path) and ask("Traj_%s.csv exists. Overwrite? [y/N] " % name,
                                        old_attrs).lower() != "y":
            continue
        break
    write_traj(path, rows)
    host_path = os.path.join("z1_controller/config", os.path.basename(path))
    banner("SAVED  %s" % host_path, GREEN_BAR)
    say("Replay: in sim_ctrl / z1_ctrl press 2, then 8, then type %s" % name)
    if len(name) > 10:
        say(DIM + "(SDK teachRepeat() only takes names up to 10 characters; keys 7/8 are fine.)" + RST)


def run():
    import rospy
    from rosgraph_msgs.msg import Clock
    from unitree_legged_msgs.msg import MotorState

    rospy.init_node("z1_teach_sim", anonymous=True, disable_signals=True)
    rec = Recorder(rospy, MotorState, Clock)

    old_attrs = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin)
    try:
        say("Z1 sim teach recorder  ->  %s/Traj_<name>.csv" % CONFIG_DIR)
        say(DIM + "s = start/stop recording   q = quit" + RST)
        waited = time.monotonic()
        idle_shown = False
        while True:
            state, n, qf = rec.snapshot()
            live = state == "live"
            if rec.recording:
                status(RED_BAR + " ● REC " + RST + " %6.2f s  %5d rows   q: %s"
                       % (n * DT, n, " ".join("%+.2f" % v for v in qf)))
            elif not live:
                if time.monotonic() - waited < 3.0:
                    status(DIM + "waiting for Gazebo..." + RST)
                elif state == "no_clock":
                    status(YELLOW + "No sim clock: start Gazebo / press Play" + RST)
                else:
                    status(YELLOW + "No state from %s: restart the sim (one roslaunch only)"
                           % state.split(":", 1)[1] + RST)
                idle_shown = False
            elif not idle_shown:
                status(DIM + "IDLE  -  press s to record, q to quit" + RST)
                idle_shown = True

            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            key = sys.stdin.read(1)
            if key == "s":
                if not rec.recording:
                    if not live:
                        continue
                    rec.start()
                    sys.stdout.write("\a")
                    say()
                    banner("●  RECORDING  -  move the arm, press s to stop", RED_BAR)
                else:
                    rows = rec.stop()
                    sys.stdout.write("\a")
                    say()
                    banner("■  STOPPED", GREEN_BAR)
                    save_dialog(rows, old_attrs)
                    say()
                    idle_shown = False
            elif key == "q" and not rec.recording:
                break
    except KeyboardInterrupt:
        if rec.recording:
            say()
            say(YELLOW + "Take discarded." + RST)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attrs)
        say()
        rospy.signal_shutdown("quit")


def main():
    try:
        import rospy  # noqa: F401  (only available inside the container)
    except ImportError:
        cmd = "%s && exec python3 %s" % (ROS_ENV, CONTAINER_SCRIPT)
        os.execvp("docker", ["docker", "exec", "-it", CONTAINER, "bash", "-c", cmd])
    run()


if __name__ == "__main__":
    main()
