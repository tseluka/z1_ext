# z1_ext

Unitree Z1 arm workspace: vendored copies of the official controller and SDK, set up to build on a current Arch Linux system.

| Directory | Upstream | Commit |
|---|---|---|
| `z1_controller/` | https://github.com/unitreerobotics/z1_controller | `639bb773bd11b0e8495faf40eadc9e8eb8bc8400` |
| `z1_sdk/` | https://github.com/unitreerobotics/z1_sdk | `f1af2b42f2a39a5010946e049ad3fe324e2e6f06` |

Local changes vs upstream:
- `z1_sdk/CMakeLists.txt`: link `Eigen3::Eigen` to the Python module (pybind11 includes `<Eigen/Core>`).

## Architecture

```
your program --(z1_sdk API, UDP 127.0.0.1:8071/8072)--> z1_ctrl --(UDP 192.168.123.110:8881)--> Z1 arm
```

- `z1_ctrl` (z1_controller) always runs. It is a 250 Hz finite state machine that talks to the arm.
- `z1_sdk` is the C++/Python client library for controlling the arm from code via `z1_ctrl`.

## Dependencies (Arch)

```
sudo pacman -S --needed base-devel cmake eigen boost pybind11
```

## Build

CMake 4.x needs `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` because both projects declare an old minimum version.

```
cmake -S z1_controller -B z1_controller/build -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && cmake --build z1_controller/build
cmake -S z1_sdk        -B z1_sdk/build        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && cmake --build z1_sdk/build
```

The SDK build also produces a Python module for your interpreter version in `z1_sdk/lib/`.

## Network

The arm's IP is `192.168.123.110`. Put the PC on the same subnet:

```
sudo ip addr add 192.168.123.162/24 dev <eth-interface>
ping 192.168.123.110
```

## Run

`z1_ctrl` must be started from its `build/` directory because it reads `../config/config.xml`.

**Keyboard mode:** `cd z1_controller/build && ./z1_ctrl k`

| Key | Action |
|---|---|
| `` ` `` | back to start |
| `1` | passive |
| `2` | joint control: q/a w/s e/d r/f t/g y/h move joints 1–6; up/down move the gripper |
| `3` | Cartesian control |
| `4` `5` `6` | MoveJ / MoveL / MoveC |
| `7` `8` | teach / teach-repeat |
| `9` `0` | save state / to state |
| `-` | trajectory |
| `=` | calibration |

**Gamepad:** `python3 z1_controller/sim/z1_gamepad.py --real` starts `z1_ctrl k` itself and adds
the USB pad as a second keyboard. The layout is in `explanation.md` (sim keys section). It hasn't
been tested on hardware yet. Releasing every button stops motion within 80 ms.

**Teach in sim:** `roslaunch z1_ext_gazebo z1_rail.launch` is all you need to run. After Play,
Gazebo starts `sim_ctrl k` in a console at the bottom of its window, and a *Z1 teach* toolbar sits
under the menu bar. Click the console to jog with the usual keys, click **Start recording**, click
**Stop recording** and name the take in the dialog. It's saved as
`z1_controller/config/Traj_<name>.csv`, the real teach-mode file, so `2` → `8` → `<name>` replays
it on the arm. The panel is a gzclient plugin (`z1_ext_gazebo/src/z1_teach_panel.cc`). Only the
`z1_*.launch` files load it, through `launch/include/z1_gui.launch`. Without a GUI, use the
terminal version: `python3 z1_controller/sim/z1_teach_sim.py`. Details are in `explanation.md`
(sim keys section).

**Teach without Gazebo:** `z1_studio/` is a standalone Qt app for Linux and Windows. It shows
only the Z1 and its rail; you drag parts with the mouse to move joints, and it records the same
`Traj_<name>.csv`. Its live mode drives `z1_ctrl` / `sim_ctrl` over the SDK's UDP protocol. Build
and usage are in `z1_studio/README.md`.

**SDK mode:**

```
cd z1_controller/build && ./z1_ctrl                    # terminal 1
cd z1_sdk/build && ./highcmd_basic                     # terminal 2 (C++)
cd z1_sdk/examples_py && python3 example_highcmd.py    # or Python
```

The controller tries to get real-time scheduling (SCHED_FIFO). That only works as root, so run it with `sudo` if motion jitters.

## Safety

- Examples move the arm immediately. Keep the e-stop within reach.
- Collision detection is off by default (`z1_controller/config/config.xml` → `<collision><open>N`).

Docs: https://support.unitree.com/home/en/Z1_developer
