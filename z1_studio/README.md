# Z1 Studio

A desktop app to pose, teach and drive the Unitree Z1 on the z1_ext rail without Gazebo.
C++17 / Qt 6 / Qt Quick 3D, for Linux and Windows. It doesn't need ROS or Unitree's
Linux-only SDK.

The connection controls (IP, Connect, status, **In Control**) are always at the top of the
panel. The **Teach IRL** checkbox under **Start recording** decides where motion goes:

- **Unchecked:** the 3D model is the robot and no commands are sent. Drag a part with the mouse to
  turn its joint, record, and save `Traj_<name>.csv`. That's the real teach-mode file, so `2` →
  `8` → `<name>` replays it on `z1_ctrl` or `sim_ctrl`. Clicking a saved take previews it on the
  model. A connected arm is still mirrored as the blue ghost.
- **Checked:** drags, keys and recording use the real arm: `z1_ctrl` (real arm) or `sim_ctrl`
  (Gazebo), over UDP the same way the SDK does. After you check **In Control**, dragging moves
  the arm, and recording saves the arm's measured motion. Unchecking Teach IRL stops commanding
  but stays connected.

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
| Turn a joint | Left-drag the part. Facing you, it turns like a dial under the pointer; edge-on, it follows the pointer. While the button is held, the joint follows at the speed limit. Releasing the button brakes it within ~40 ms (≤ ~1.6° on), with Teach IRL on or off. Sliders work the same way. |
| Slide the rail | Left-drag the carriage (or the arm base) |
| Orbit / pan / zoom | Left-drag empty space or the rail / right-drag / wheel. Double-click empty space resets the view. |
| Keyboard (optional) | Joint-mode keys of `z1_ctrl k`, hold to move, release to stop: `q`/`a` `w`/`s` `e`/`d` `r`/`f` `t`/`g` `y`/`h` move joints 1–6 (+/−) at 0.5 rad/s; `↓`/`↑` gripper (+/−) at 1 rad/s; `x`/`z` rail (+/−) at 0.2 m/s. `` ` `` back to start, `=` calibration (below). Ignored while typing in a text field; losing window focus stops everything. |
| Back to start (`` ` `` or **Home**) | Teach IRL off: all joints to 0. On: asks the controller for BACKTOSTART (works from PASSIVE or joint mode). If **In Control** is checked it stays checked; the app stops sending targets while z1_ctrl moves, then takes control back from where the arm ends. |
| Calibration (`=`) | Teach IRL off: sends the carriage to its calibration position (−0.498 m, like `sim_ctrl`). On: asks first, then makes the arm PASSIVE (limp) and requests CALIBRATION, which takes the current pose as zero. `libZ1` only accepts calibration from PASSIVE. `sim_ctrl` also homes its carriage. |
| Sliders | One per joint in the side panel, plus Speed. Clicking doesn't jump; dragging moves the value by the distance dragged, and the handle shows the joint's real value. Hovering a part, or jogging it with a key, highlights its row. |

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

**Teach IRL (real arm):**
1. Start the controller in SDK mode, without `k`:
   - sim: `roslaunch z1_ext_gazebo z1_rail.launch sim_ctrl:=false`, then
     `cd /z1_ext/z1_controller/build_sim && ./sim_ctrl` in the container
   - real arm: `./z1_ctrl`
2. In the app, enter the controller's IP (`127.0.0.1` for the container, which uses
   `--net=host`) and click **Connect**. The ghost follows the arm. Check **Teach IRL**.
3. Check **In Control** (under the connection status). The model jumps to the arm's pose, then
   drags, sliders and keys move the arm through the speed limiter. Unchecking it makes the arm
   hold where it is. The app only accepts state from the address you connected to.

Safety:
- If the controller's state stops arriving for 100 ms, control is released.
- When the app disconnects or quits, `z1_ctrl` stops getting SDK packets and goes **PASSIVE**: the
  arm goes limp. Support it, or home it first.
- The rail has no UDP channel yet. With Teach IRL it moves on screen and is recorded, but isn't sent.

## How it works

| File | Role |
|---|---|
| `src/Kinematics.*` | Loads `assets/model.json` and computes forward kinematics (URDF frame) |
| `src/MeshGeometry.*` | Loads the baked `.z1m` link meshes for Qt Quick 3D |
| `src/Controller.*` | 4 ms tick: speed limiter, recording, playback, live link (`Studio` in QML) |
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
z1_studio/build/z1_studio_selftest z1_studio/assets 0 1.5 -1 0.54 0 0   # FK, files, protocol sizes
z1_studio/build/z1_studio_linktest 127.0.0.1                           # needs sim_ctrl in SDK mode
# Drives the real window with mouse events; add Z1_STUDIO_UITEST_LIVE=127.0.0.1 for Teach IRL:
Z1_STUDIO_UITEST=/tmp/z1uitest z1_studio/build/z1_studio
```
