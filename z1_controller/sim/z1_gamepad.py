#!/usr/bin/env python3
"""Run sim_ctrl k / z1_ctrl k with the USB gamepad as an extra keyboard (Z1 Cartesian mode).

Run on the host, in place of the terminal you would start the controller in:

    python3 z1_gamepad.py              # sim: starts sim_ctrl k in z1sim
    python3 z1_gamepad.py --real       # real arm: starts ../build/z1_ctrl k on this PC
    python3 z1_gamepad.py --identify   # print button/axis numbers
    python3 z1_gamepad.py --dry-run    # print pad keys instead of running a controller

--real is untested on hardware: keep the e-stop in reach. Releasing every pad
button (or the pad/script dying) stops the motion within 80 ms, because the
controller treats a key as released once characters stop arriving.

The script starts the controller inside its own pseudo-terminal, passes your keyboard
through unchanged, and writes the pad's keys straight into that terminal. No
window focus or fake keyboard is involved.

Unitree's keyboard reader treats a key as released after 80 ms without a
character and handles one key at a time, so held pad keys repeat every 25 ms
and only the most recently pressed one is sent.

Stepper rail (TB6600 + Uno running ~/Arduino/jk_stepper/jk_stepper.ino): if the Uno is plugged in
(auto-detected, or --rail PORT), L1 / R1 also drive the real rail left / right while held, alongside
the sim rail's z / x and at the same time as arm motion. Keyboard z / x drive it too (held is
detected from auto-repeat, so a quick tap gives a ~0.7 s move). Releasing stops it; so does the
script exiting. --no-rail turns this off. Close the Arduino Serial Monitor first.

Python stdlib only.
"""
import argparse
import errno
import fcntl
import glob
import os
import pty
import select
import shlex
import signal
import struct
import sys
import termios
import time
import tty

DEVICE = "/dev/input/js0"
REPEAT_HZ = 40          # must stay well above 1/80 ms = 12.5 Hz
AXIS_THRESHOLD = 16000  # D-pad axes report -32767 / 0 / +32767

SIM_CMD = [
    "docker", "exec", "-it", "z1sim", "bash", "-c",
    "source /opt/ros/noetic/setup.bash && source ~/catkin_ws/devel/setup.bash"
    " && cd /z1_ext/z1_controller/build_sim && exec ./sim_ctrl k",
]

# z1_ctrl reads ../config/, so it must start from z1_controller/build.
ARM_BUILD = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build"))
ARM_CMD = ["sh", "-c", f"cd {shlex.quote(ARM_BUILD)} && exec ./z1_ctrl k"]

# ---- Mapping ---------------------------------------------------------------
# Button index -> (normal key, key while SHIFT is held).
# Indices are the usual ones for this Microntek pad; check with --identify.
SHIFT_BUTTON = 6        # L2: hold for rotation
START_BUTTON = 9        # Start -> "3" (enter Cartesian), sent once per press

BUTTONS = {
    0: ("y", "e"),        # face top:    Z+   | yaw +
    2: ("h", "d"),        # face bottom: Z-   | yaw -
    3: ("Up", "Up"),      # face left:   gripper (up)
    1: ("Down", "Down"),  # face right:  gripper (down)
    4: ("z", "z"),        # L1: rail -x
    5: ("x", "x"),        # R1: rail +x
    # 7 (R2), 8 (Select): free
}

# Buttons that also drive the stepper rail: 'j' = left (-x), 'k' = right (+x), as in jk_stepper.
RAIL_BUTTONS = {4: "j", 5: "k"}
RAIL_KEYS = {"z": "j", "x": "k"}    # keyboard keys (also passed to the controller)

# (axis, direction) -> (normal key, shifted key). Axis 0 = left/right,
# axis 1 = up/down (up is negative).
AXES = {
    (1, -1): ("r", "w"),  # D-pad up:    X+ | pitch +
    (1, +1): ("f", "s"),  # D-pad down:  X- | pitch -
    (0, -1): ("t", "q"),  # D-pad left:  Y+ | roll +
    (0, +1): ("g", "a"),  # D-pad right: Y- | roll -
}
# ---------------------------------------------------------------------------

KEY_BYTES = {"Up": b"\x1b[A", "Down": b"\x1b[B"}

RAIL_HEARTBEAT_S = 0.05     # resend the held direction (the Uno stops after 200 ms of silence)
RAIL_FIRST_HOLD_S = 0.70    # keyboard: wait this long for auto-repeat to start (> repeat_delay)
RAIL_REPEAT_GAP_S = 0.12    # keyboard: once repeating, a gap this long means the key was released

JS_EVENT = struct.Struct("IhBB")  # time(ms), value, type, number
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80


def read_events(fd):
    data = os.read(fd, JS_EVENT.size * 64)
    if not data:
        raise OSError(errno.ENODEV, "device closed")
    for off in range(0, len(data) - JS_EVENT.size + 1, JS_EVENT.size):
        yield JS_EVENT.unpack_from(data, off)


def find_uno():
    """First Arduino in /dev/serial/by-id, else the first /dev/ttyACM*, else /dev/ttyACM0."""
    ports = sorted(glob.glob("/dev/serial/by-id/*Arduino*")) or sorted(glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else "/dev/ttyACM0"


def open_serial(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[2] |= termios.CLOCAL | termios.CREAD          # cflag
    attrs[4] = attrs[5] = termios.B115200                # ispeed, ospeed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


class Rail:
    """Drives the jk_stepper Uno: 'j' / 'k' repeated while held, 's' on release."""

    def __init__(self, write):
        self.write = write      # called with bytes for the Uno
        self.pad_held = []      # 'j' / 'k' held on the pad, most recent last
        self.kb_held = None
        self.kb_repeating = False
        self.kb_last = 0.0
        self.sent = None
        self.last_beat = 0.0
        self.buf = b""

    def button(self, num, value):
        d = RAIL_BUTTONS[num]
        if d in self.pad_held:
            self.pad_held.remove(d)
        if value:
            self.pad_held.append(d)

    def keys(self, data, now):
        for ch in data.decode(errors="ignore"):
            d = RAIL_KEYS.get(ch)
            if d is None:
                continue
            if d == self.kb_held:
                self.kb_repeating = True
            else:
                self.kb_held, self.kb_repeating = d, False
            self.kb_last = now

    def release_pad(self):
        self.pad_held.clear()

    def tick(self, now):
        if self.kb_held and now - self.kb_last > (RAIL_REPEAT_GAP_S if self.kb_repeating else RAIL_FIRST_HOLD_S):
            self.kb_held = None
        want = self.pad_held[-1] if self.pad_held else self.kb_held
        if want != self.sent:
            self.write(want.encode() if want else b"s")
            self.sent, self.last_beat = want, now
        elif want and now - self.last_beat >= RAIL_HEARTBEAT_S:
            self.write(want.encode())
            self.last_beat = now

    def lines(self, data):
        """Feed bytes read from the Uno; returns complete lines."""
        *lines, self.buf = (self.buf + data).split(b"\n")
        return [l.decode(errors="replace").strip() for l in lines if l.strip()]


class Pad:
    """Turns joystick events into one held key at a time."""

    def __init__(self, emit, rail=None):
        self.emit = emit        # called with a key name
        self.rail = rail        # Rail or None
        self.shift = False
        self.stack = []         # [(input id, key)], last = most recent
        self.axis_dir = {}      # axis -> -1 / 0 / +1

    def current(self):
        return self.stack[-1][1] if self.stack else None

    def press(self, ident, pair):
        # The key is fixed at press time, so letting go of SHIFT mid-hold
        # doesn't switch axes under you.
        self.release(ident)
        self.stack.append((ident, pair[1] if self.shift else pair[0]))
        self.emit(self.current())

    def release(self, ident):
        self.stack = [s for s in self.stack if s[0] != ident]

    def release_all(self):
        self.stack.clear()
        self.axis_dir.clear()
        self.shift = False
        if self.rail:
            self.rail.release_pad()

    def handle(self, value, etype, num):
        if etype & JS_INIT:
            return
        if etype == JS_BUTTON:
            if self.rail and num in RAIL_BUTTONS:
                self.rail.button(num, value)    # and fall through: z / x still go to the controller
            if num == SHIFT_BUTTON:
                self.shift = bool(value)
            elif num == START_BUTTON:
                if value:
                    self.emit("3")
            elif num in BUTTONS:
                if value:
                    self.press(("b", num), BUTTONS[num])
                else:
                    self.release(("b", num))
        elif etype == JS_AXIS:
            d = -1 if value < -AXIS_THRESHOLD else (1 if value > AXIS_THRESHOLD else 0)
            old = self.axis_dir.get(num, 0)
            if d == old:
                return
            self.axis_dir[num] = d
            if old:
                self.release(("a", num, old))
            if d and (num, d) in AXES:
                self.press(("a", num, d), AXES[(num, d)])

    def tick(self):
        if self.stack:
            self.emit(self.current())


def identify(fd):
    print("Press buttons / D-pad (Ctrl-C to quit). Buttons that print nothing")
    print("are handled inside the pad (Turbo/Clear).", flush=True)
    while True:
        for _, value, etype, num in read_events(fd):
            if etype & JS_INIT:
                continue
            if etype == JS_BUTTON:
                print(f"button {num}: {'down' if value else 'up'}", flush=True)
            elif etype == JS_AXIS:
                print(f"axis {num}: {value}", flush=True)


def dry_run(fd):
    t0 = time.monotonic()
    rail = Rail(lambda b: print(f"{time.monotonic() - t0:7.3f} rail {b.decode()}", flush=True))
    pad = Pad(lambda k: print(f"{time.monotonic() - t0:7.3f} {k}", flush=True), rail)
    period = 1.0 / REPEAT_HZ
    next_tick = time.monotonic() + period
    while True:
        ready, _, _ = select.select([fd], [], [], max(0.0, next_tick - time.monotonic()))
        if ready:
            for _, value, etype, num in read_events(fd):
                pad.handle(value, etype, num)
        rail.tick(time.monotonic())
        if time.monotonic() >= next_tick:
            pad.tick()
            next_tick = time.monotonic() + period


def copy_winsize(src_fd, dst_fd):
    try:
        size = fcntl.ioctl(src_fd, termios.TIOCGWINSZ, b"\0" * 8)
        fcntl.ioctl(dst_fd, termios.TIOCSWINSZ, size)
    except OSError:
        pass


def note(msg):
    os.write(sys.stdout.fileno(), f"\r\n[gamepad] {msg}\r\n".encode())


def run(cmd, device, uno=None):
    try:
        js = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as e:
        print(f"[gamepad] cannot open {device}: {e}; keyboard only", file=sys.stderr)
        js = None

    pid, master = pty.fork()
    if pid == 0:
        try:
            os.execvp(cmd[0], cmd)
        finally:
            os._exit(127)

    stdin, stdout = sys.stdin.fileno(), sys.stdout.fileno()
    is_tty = os.isatty(stdin)
    if is_tty:
        copy_winsize(stdin, master)
        signal.signal(signal.SIGWINCH, lambda *_: copy_winsize(stdin, master))
        old_attrs = termios.tcgetattr(stdin)
        tty.setraw(stdin)

    def emit(key):
        os.write(master, KEY_BYTES.get(key, key.encode()))

    def uno_write(b):
        try:
            os.write(uno, b)
        except OSError:
            pass

    rail = Rail(uno_write) if uno is not None else None
    pad = Pad(emit, rail)
    period = 1.0 / REPEAT_HZ
    next_tick = time.monotonic() + period
    stdin_open = True
    try:
        while True:
            fds = ([master] + ([stdin] if stdin_open else []) + ([js] if js is not None else [])
                   + ([uno] if rail else []))
            try:
                ready, _, _ = select.select(fds, [], [], max(0.0, next_tick - time.monotonic()))
            except InterruptedError:
                continue
            if master in ready:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    data = b""
                if not data:
                    break  # sim_ctrl exited
                os.write(stdout, data)
            if stdin_open and stdin in ready:
                data = os.read(stdin, 1024)
                if data:
                    if rail:
                        rail.keys(data, time.monotonic())
                    os.write(master, data)
                else:
                    stdin_open = False
            if js is not None and js in ready:
                try:
                    for _, value, etype, num in read_events(js):
                        pad.handle(value, etype, num)
                except BlockingIOError:
                    pass
                except OSError:
                    os.close(js)
                    js = None
                    pad.release_all()
                    note("pad disconnected; keyboard still works")
            if rail and uno in ready:
                try:
                    for line in rail.lines(os.read(uno, 256)):
                        note("rail: " + line)
                except BlockingIOError:
                    pass
                except OSError:
                    rail = pad.rail = None
                    note("rail Uno disconnected")
            if rail:
                rail.tick(time.monotonic())
            if time.monotonic() >= next_tick:
                pad.tick()
                next_tick = time.monotonic() + period
    finally:
        if uno is not None:
            uno_write(b"s")
        if is_tty:
            termios.tcsetattr(stdin, termios.TCSAFLUSH, old_attrs)
        if js is not None:
            os.close(js)
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    _, status = os.waitpid(pid, 0)
    return os.waitstatus_to_exitcode(status)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--device", default=DEVICE)
    ap.add_argument("--identify", action="store_true", help="print raw button/axis numbers")
    ap.add_argument("--dry-run", action="store_true", help="print pad keys instead of running a controller")
    ap.add_argument("--real", action="store_true", help="drive the real arm (z1_ctrl k) instead of the sim")
    ap.add_argument("--rail", metavar="PORT", help="stepper Uno serial port (default: auto-detect)")
    ap.add_argument("--no-rail", action="store_true", help="don't drive the stepper rail")
    ap.add_argument("--cmd", help=argparse.SUPPRESS)  # testing: run this instead of the controller
    args = ap.parse_args()

    if not (args.identify or args.dry_run):
        if args.cmd:
            cmd = ["sh", "-c", args.cmd]
        elif args.real:
            if not os.access(os.path.join(ARM_BUILD, "z1_ctrl"), os.X_OK):
                sys.exit(f"z1_ctrl not found in {ARM_BUILD}; build it first")
            print("[gamepad] REAL ARM: keep the e-stop in reach. Releasing all buttons stops motion.")
            cmd = ARM_CMD
        else:
            cmd = SIM_CMD
        uno = None
        if not args.no_rail:
            port = args.rail or find_uno()
            try:
                uno = open_serial(port)
                print(f"[gamepad] rail: {os.path.realpath(port)}, waiting for the Uno to restart...")
                time.sleep(2)                           # opening the port resets the Uno
            except OSError as e:
                print(f"[gamepad] *** NO RAIL ({port}: {e.strerror}): the stepper will NOT move ***")
                time.sleep(2)                           # give the warning a moment before the controller output
        try:
            sys.exit(run(cmd, args.device, uno))
        finally:
            if uno is not None:
                os.close(uno)

    try:
        fd = os.open(args.device, os.O_RDONLY)
    except OSError as e:
        sys.exit(f"cannot open {args.device}: {e}")
    try:
        identify(fd) if args.identify else dry_run(fd)
    except KeyboardInterrupt:
        pass
    except OSError as e:
        sys.exit(f"device error: {e}")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
