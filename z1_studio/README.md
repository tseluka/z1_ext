# Z1 Studio

A desktop app to pose, teach and drive the Unitree Z1 on the z1_ext rail without Gazebo.
C++17 / Qt 6 / Qt Quick 3D, for Linux and Windows. It doesn't need ROS or Unitree's
Linux-only SDK.

- **Connect** (top): once the arm's state arrives, drags, sliders and keys drive the connected
  arm, `z1_ctrl` (real) or `sim_ctrl` (Gazebo), over UDP the same way the SDK does. Not
  connected, the 3D model moves on its own.
- **Teach IRL** (under **Start recording**): recording saves the real arm's measured motion.
  Unchecked, it saves the model's motion.

Either way the take is `Traj_<name>.csv`, the real teach-mode file, so `2` → `8` → `<name>`
replays it on `z1_ctrl` or `sim_ctrl`. Clicking a saved take previews it on the model (not
while connected).

## Build

Linux (Arch):

```bash
sudo pacman -S --needed qt6-base qt6-declarative qt6-quick3d qt6-shadertools cmake
cmake -S z1_studio -B z1_studio/build -DCMAKE_BUILD_TYPE=Release
cmake --build z1_studio/build -j
z1_studio/build/z1_studio
```

Windows: install Qt 6.5 or newer with the online installer (tick **Qt Quick 3D** and
**Qt Shader Tools**), Visual Studio 2022 (C++ workload) and CMake. Then:

```bat
cmake -S z1_studio -B z1_studio\build -DCMAKE_PREFIX_PATH=C:\Qt\6.8.3\msvc2022_64
cmake --build z1_studio\build --config Release
cmake --install z1_studio\build --config Release --prefix z1_studio\dist
```

`dist\bin` then holds `z1_studio.exe`, the Qt runtime and `assets\`. Zip it to share.
`cmake --install` produces the same layout on Linux, so you can feed it to linuxdeploy for an
AppImage.

## Using it

| Do | How |
|---|---|
| Turn a joint | Left-drag the part. Facing you, it turns like a dial under the pointer; edge-on, it follows the pointer. While the button is held, the joint follows at the speed limit. Releasing the button brakes it within ~40 ms (≤ ~1.6° on), connected or not. Sliders work the same way. |
| Slide the rail | Left-drag the carriage (or the arm base) |
| Orbit / pan / zoom | Left-drag empty space or the rail / right-drag / wheel. Double-click empty space resets the view. |
| Keyboard (optional) | Joint-mode keys of `z1_ctrl k`, hold to move, release to stop: `q`/`a` `w`/`s` `e`/`d` `r`/`f` `t`/`g` `y`/`h` move joints 1–6 (+/−) at 0.5 rad/s; `↓`/`↑` gripper (+/−) at 1 rad/s; `x`/`z` rail (+/−) at 0.2 m/s. `` ` `` back to start, `=` calibration (below). Ignored while typing in a text field; losing window focus stops everything. |
| Back to start (`` ` `` or **Home**) | Not connected: the model's joints to 0. Connected: asks the controller for BACKTOSTART (works from PASSIVE or joint mode). The app stops sending targets while z1_ctrl moves, then takes control back from where the arm ends. |
| Calibration (`=`) | Not connected: sends the carriage to its calibration position (−0.498 m, like `sim_ctrl`). Connected: asks first, then makes the arm PASSIVE (limp) and requests CALIBRATION, which takes the current pose as zero, then takes control again where the arm is. `libZ1` only accepts calibration from PASSIVE. `sim_ctrl` also homes its carriage. |
| Gamepad | Plug in a USB pad (it's picked up within a second; the side panel shows its name). Cartesian jog of the jaw tips, like `z1_ctrl k` mode 3 driven by [`z1_gamepad.py`](../z1_controller/sim/z1_gamepad.py): D-pad up/down x ±, left/right y ±, face top/bottom z ± in the arm base frame. Hold **L2** for pitch / roll / yaw instead (about the base axes, turning around the tips). Joints never go faster than with the keys (0.5 rad/s), so the tips move at up to 0.2 m/s / 0.3 rad/s and slower where that would need more. Face left/right: gripper close/open. **L1 / R1**: rail − / +. Hold to move, release to stop (brakes like the keys); several at once move diagonally. L2 counts when an input is pressed, so letting go of it mid-hold doesn't switch axes. Works on the model and, connected, on the arm (joint targets through the same limits). If a joint limit stops the tips going straight that way, they hold still and a notice says which joint. The pad works whatever window has focus; unplugging it stops everything. Button numbers are the Microntek pad's (`z1_gamepad.py --identify`). |
| Real rail (Uno) | Pick the jk_stepper Uno's port under **Gamepad and rail** and click **Connect** (close the Arduino Serial Monitor first; on Linux you need the `uucp`/`dialout` group). Once it has restarted, rail jogs (`z`/`x`, L1/R1) also drive the real carriage, the same way as `z1_gamepad.py`: `j`/`k` every 50 ms while held, `s` on release. The Uno stops by itself after 200 ms without a command, so a frozen or closed app stops the carriage. It's open loop: the Uno has no position feedback and runs faster than the model's 0.2 m/s rail, so the on-screen rail doesn't match the real carriage, and sliders / drags / playback don't move it. |
| Sliders | One per joint in the side panel, plus Speed. Clicking doesn't jump; dragging moves the value by the distance dragged, and the handle shows the joint's real value. Hovering a part, or jogging it with a key, highlights its row. The `↺` button at the end of a row brings that joint back to 0 at the speed limit (follows **Speed**), on the arm too when connected. |

The model never moves faster than the speed limits allow, so a recorded take is one the arm can
follow:
- arm joints: 1.5–2.5 rad/s
- rail: 0.2 m/s, 0.5 m/s²

Lower the **Speed** slider to slow everything down.

**Teach files** go to `z1_controller/config` when the app runs from this repo; otherwise they go
to `Documents/Z1 Studio`. Change it with **Folder…**.
- `Traj_<name>.csv`: `i, q1..q6, gripperQ, qd1..qd6, gripperQd,` at 4 ms per row. q and qd are
  low-passed at 3 Hz like the real arm's teach mode.
- `Rail_<name>.csv`: `i, x, xd,`, written only when the carriage moved. The arm's file format has
  no rail column, and nothing replays this file yet.

**Driving the real arm:**
- **Local real arm (Linux)**. Build `z1_controller/build/z1_ctrl` once. Leave the IP at
  `127.0.0.1` and **Use external controller** unchecked, then click **Connect**. Studio
  runs `./z1_ctrl` from its build directory in SDK mode, or reuses the same executable
  running without arguments. **Disconnect** and closing Studio send Ctrl+C to that
  controller, including a manually started instance. Studio also stops it if no arm
  state arrives within five seconds. Allow shutdown to finish before reconnecting.
- **Gazebo or independently managed controller**. Select **Use external controller**
  before connecting to `127.0.0.1`. Studio leaves this process running. For Gazebo, run
  `roslaunch z1_ext_gazebo z1_rail.launch sim_ctrl:=false`, then
  `cd /z1_ext/z1_controller/build_sim && ./sim_ctrl` in the host-networked container.
- **Remote IP or Windows**. Start the controller separately in SDK mode, enter its IP
  and click **Connect**. Studio manages only the UDP link.

As soon as the arm's state arrives, the model jumps to the arm's pose and drags,
sliders and keys move the arm through the speed limiter. The app only accepts state
from the address you connected to.

Safety:
- If the controller's state stops arriving for 100 ms, control is released, and taken again
  from the arm's pose once state returns.
- Support the arm or home it before disconnecting or quitting. The arm can go limp
  when the controller stops or loses SDK packets.
- The rail has no UDP channel. Connected, it moves on screen and is recorded, but isn't sent; only
  the rail Uno (above) moves the real carriage, and only from jogs.

## How it works

| File | Role |
|---|---|
| `src/Kinematics.*` | Loads `assets/model.json` and computes forward kinematics (URDF frame) |
| `src/MeshGeometry.*` | Loads the baked `.z1m` link meshes for Qt Quick 3D |
| `src/Controller.*` | 4 ms tick: speed limiter, recording, playback, live link (`Studio` in QML) |
| `src/CartesianJog.*` | Gamepad Cartesian jog: damped least-squares on the jaw tips' geometric Jacobian, goal pose in the arm base frame |
| `src/KeyJog.*`, `src/PadJog.*` | Keyboard and gamepad input (`/dev/input/js*` on Linux, winmm on Windows; `Pad` in QML) |
| `src/RailLink.*` | Serial link to the jk_stepper Uno (POSIX termios / Win32, no Qt SerialPort) |
| `src/Z1Link.*`, `src/Z1Protocol.h` | SDK UDP protocol: packed `SendCmd` / `RecvState`, port 8072 → 8071 |
| `src/TrajFile.*` | Teach-file read/write |
| `qml/RobotView.qml` | Scene, orbit camera, mouse picking and joint dragging |
| `tools/flatten_urdf.sh`, `tools/bake_model.py` | Rebuild `assets/` from `z1_ext_gazebo/urdf/z1_on_rail.xacro` and unitree_ros' meshes (needs the `z1sim` container) |

The live protocol was taken from `libZ1_SDK` (`CtrlComponents::sendRecv`):
- header `0xFE 0xFF`
- JOINTCTRL with `track` carries q/dq in `jointCmd[i].Pos/.W`

Z1 Studio uses JOINTCTRL tracking rather than LOWCMD, so `z1_ctrl` keeps its own gains and joint
protection.

Arm meshes: unitree_ros `z1_description` (BSD-3-Clause, Unitree Robotics).

## Tests

```bash
cmake -S z1_studio -B z1_studio/build -DZ1_STUDIO_TESTS=ON && cmake --build z1_studio/build
z1_studio/build/z1_studio_selftest z1_studio/assets 0 1.5 -1 0.54 0 0   # FK, Cartesian jog, files, protocol sizes
z1_studio/build/z1_studio_linktest 127.0.0.1                           # needs sim_ctrl in SDK mode
z1_studio/build/z1_studio_localtest z1_studio/assets  # Linux: fake controller on UDP 8071/8072
z1_studio/build/z1_studio_padtest z1_studio/assets    # Linux: synthetic pad events, fake Uno on a pty
# Drives the real window with mouse events; add Z1_STUDIO_UITEST_LIVE=127.0.0.1 for Teach IRL:
Z1_STUDIO_UITEST=/tmp/z1uitest z1_studio/build/z1_studio
```

## Explore the codebase

Install Graphify once with `uv tool install --python 3.12 graphifyy==0.9.129`.
For optional Codex access, run `graphify install --platform codex` and start a new session.

From the `z1_studio` directory, run `python3 tools/graphify_studio.py` to build
or refresh the graph. Open [the interactive graph](graphify-out/graph.html)
and search for `Main.qml` or `Controller`. The same folder contains
`GRAPH_REPORT.md` and `graph.json`. Keep `vis-network.min.js` beside the HTML
for offline viewing. The first build downloads and verifies this viewer library.

The script scans code locally without an API key. It supplements Graphify's
parser with line-based matches for local QML components, MeshGeometry and
the C++ singletons registered in main.cpp. These show the first use per
component and can miss dynamic references. Use the script for updates so
the QML links stay current. It replaces the generated graph on each run.
