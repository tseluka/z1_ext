# Z1 arm on a 7th-axis rail: how this project works

This repo runs the Unitree Z1 arm in Gazebo, mounted on a linear rail (the "7th axis").
The rail is built from the CAD in `cad/whole12.zip`. The arm is driven by Unitree's own
controller, and the rail has its own controller driven from the same keyboard.

Step-by-step setup and troubleshooting: [`todo_sim.md`](todo_sim.md).

---

## 1. What's in the repo

| Path | Origin | Role |
|---|---|---|
| `z1_controller/` | Unitree (vendored, with build fixes) | Arm controller. `main.cpp` builds `z1_ctrl` (real arm); `sim/` builds `sim_ctrl` (Gazebo). The logic is in the closed-source `lib/libZ1_x86_64.so`; `include/` has only its headers. |
| `z1_controller/sim/RailTeleop.*` | added | Keyboard and calibration control of the rail inside `sim_ctrl`. |
| `z1_sdk/` | Unitree | Client library and examples that command the controller over UDP. |
| `z1_ext_gazebo/` | added | ROS package: the Z1 on the rail in Gazebo (model, controller config, launch file). |
| `cad/` | added | Rail CAD, part placements, generator and check scripts, FreeCAD model. |
| `todo_sim.md` | added | Setup and run steps. |

Unitree's Gazebo packages (`unitree_ros`: `z1_description`, `unitree_legged_control`, …)
aren't in this repo. They're cloned into `~/catkin_ws/src` inside the container, and
`z1_ext_gazebo` is symlinked next to them.

## 2. Where things run

```
Host (Arch/Omarchy)                       Docker container "z1sim" (Ubuntu 20.04, ROS Noetic, Gazebo 11)
───────────────────                       ─────────────────────────────────────────────────────────────
~/Desktop/projects/z1_ext  ── mounted ──▶ /z1_ext          (edit on host, build/run in container)
X11 / XWayland display     ◀── xhost ──── Gazebo window
                                          ~/catkin_ws       (unitree_ros + symlink to /z1_ext/z1_ext_gazebo)
```

Unitree's sim needs ROS 1 Noetic, which only supports Ubuntu 20.04, hence the container.
`--net=host` puts the controller's UDP ports and ROS on the host's network.

## 3. Runtime: who talks to whom

```
 ┌──────────────┐  UDP 127.0.0.1:8071/8072   ┌──────────────────────────── sim_ctrl ───────────────────────────────┐
 │ z1_sdk app   │ ─────────────────────────▶ │ cmdPanel (Keyboard or ARMSDK)                                         │
 └──────────────┘        (SDK mode)          │     │ state keys / values                                           │
 ┌──────────────┐                            │     ▼                                                               │
 │ keyboard     │ ─────────────────────────▶ │ FSM (libZ1, 250 Hz): Passive, JointCtrl, Cartesian, Calibration…    │
 └──────────────┘        (k mode)            │     │ LowlevelCmd (q, dq, tau, kp, kd) ×7                            │
                                             │     ▼                                                               │
                                             │ IOROS ── MotorCmd ──▶ /z1_gazebo/JointXX_controller/command  (×6+gripper)
                                             │       ◀─ MotorState ── /z1_gazebo/JointXX_controller/state          │
                                             │                                                                     │
                                             │ RailTeleop (100 Hz) ── Float64 ──▶ /z1_gazebo/rail_controller/command│
                                             │                    ◀─ JointState ─ /z1_gazebo/joint_states (once)   │
                                             └─────────────────────────────────────────────────────────────────────┘
                                                                     │ ROS topics
                                                                     ▼
 ┌────────────────────────────────────── Gazebo (z1_rail.launch) ────────────────────────────────────────────────┐
 │ gazebo_ros_control, namespace /z1_gazebo:                                                                        │
 │   Joint01..06_controller, gripper_controller : unitree_legged_control/UnitreeJointController (emulates Z1 motors)│
 │   rail_controller        : effort_controllers/JointPositionController on rail_joint (PID → force)               │
 │   joint_state_controller : publishes /z1_gazebo/joint_states (1000 Hz)                                         │
 │ Physics: ODE, 0.2 ms step                                                                                       │
 └─────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

### Arm path (Unitree's design, unchanged)
1. **Input:** keys (or SDK packets) become *state requests* (e.g. `2` = joint control) and
   *values* (e.g. `q`/`a` held = joint 1 ±).
2. **Control:** the FSM in `libZ1` runs the active state at 250 Hz and computes a low-level
   command per joint: target position and velocity, feed-forward torque, and gains.
3. **To Gazebo:** `sim/IOROS.cpp` turns each command into a `MotorCmd` message, converting
   gains into the plugin's units (`Kp×25.6`, `Kd×0.0128`). It publishes them and reads back
   each joint's `MotorState`.
4. **Simulation:** in Gazebo, `UnitreeJointController` turns each `MotorCmd` into joint torque,
   like the real Z1 motors do.

On the real arm the same FSM runs in `z1_ctrl`, and only the I/O layer differs (UDP to the
arm). That's why SDK code runs unchanged on sim and hardware.

### Rail path (added)
1. **Keys:** `sim_ctrl k` registers one more key pair, `x`/`z`, as the 8th `ValueAction`.
   While a key is held, `cmdPanel->getDirections()[7]` reads +1 or −1.
2. **Startup:** `RailTeleop` waits for the first `/z1_gazebo/joint_states` message and takes
   `rail_joint`'s current position as its starting target, so the carriage never jumps.
   It keeps listening afterwards, because homing watches the measured position.
   No `rail_joint` (plain `z1.launch`) means it prints `rail jog off` and does nothing.
3. **Jogging:** every 10 ms a trapezoidal profile (`rail_speed` 0.2 m/s, `rail_accel`
   0.5 m/s²) advances the target. It brakes in time to stop at the soft limits (±0.50 m) and is
   published to `rail_controller`. This is the pulse train a TB6600 stepper driver would get.
4. **Following:** `rail_controller` is a stiff PID (p 60000, d 900) that stands in for an
   open-loop stepper holding its step position. Its force is capped by the `rail_joint` effort
   limit (75 N = motor holding torque / gear radius), and Gazebo stops pushing above 0.5 m/s.
5. **Calibration:** `sim_ctrl` replaces Unitree's calibration state with
   `State_CalibrationRail`. When the FSM really enters calibration, its `enter()` sets a
   thread-safe flag. `RailTeleop` then homes like the real axis would: drive −x at
   `rail_home_speed` (0.05 m/s) until the measured position passes the − limit switch
   (`rail_switch_pos`, −0.503 m), stop, then back off `rail_home_backoff` (5 mm).
   Holding `x`/`z` cancels it.

The arm FSM doesn't know about the 7th axis. Arm kinematics and the SDK treat the arm as
fixed on its base, and the base just happens to move.

## 4. The simulated robot model

`z1_rail.launch` builds the model from `z1_ext_gazebo/urdf/z1_on_rail.xacro` and spawns it
as `z1_gazebo`. The name must match, because every topic lives under `/z1_gazebo/`.

```
world
 └─ rail_static_joint (fixed, z +30 mm: board underside on the ground)
     └─ rail_base      MDF board, rail strips, dovetail rails, hard stops, rack spacer + rack B,
                       cable trough, chain block, limit switches
         └─ rail_joint (prismatic along x, ±0.52 m hard stops, effort-driven, 75 N, 0.5 m/s)
             └─ carriage    runners, carriage plate, steel plate, gear B, motor, switch dogs, chain block
                 └─ base_static_joint (fixed, z +68 mm = top of steel plate)
                     └─ link00 → joint1 … joint6 → gripper     (Unitree's Z1, unchanged)
```

| File | Role |
|---|---|
| `urdf/z1_on_rail.xacro` | Unitree's `robot.xacro` (commit `fa9b011d`) with **only the base joint changed** (now hangs off `carriage`), plus the rail joint and its transmission. |
| `urdf/rail.xacro` | **Generated** by `cad/tools/gen_rail_xacro.py`, never hand-edited: every rail part at its CAD position, mass and inertia from `cad/mass_properties/` (see §5). |
| `meshes/*.stl` | Part meshes (unchanged copies from the zip, mm, scaled 0.001). `07_rack`, `09_pinion_disc` and `10_pinion_pin` are no longer used. |
| `scripts/rail_step_test.py` | Checks a running sim: step response and a profiled move (force/speed caps, tracking lag). |
| `config/rail_control.yaml` | `rail_controller` settings. |
| `launch/z1_rail.launch` | Replaces `unitree_gazebo/z1.launch`: same arm controllers, plus the rail. |
| `worlds/z1_rail.world` | Unitree's physics settings, ground, sun. |

**Collision:** most parts can collide. The runners (about 0.3 mm clearance on the
dovetail), gear B, rack B, the motor, the switches and the carriage-side chain block don't,
so they can't jam the slide. The prismatic joint does the guiding.

**The design being simulated** (from `cad/mass_properties/README.txt`):
- beech dovetail rails and runners, birch-plywood carriage plate, rack B and trough
- PETG gear B (m3, 16 teeth, Ø48 mm pitch circle, 150.8 mm per turn) directly on the motor shaft
- motor on the carriage, a roller-lever limit switch at each end, ±0.5 m usable travel
- the MDF base board is kept underneath (that design has none)

Rack B, gear B, the motor and the switches have no STLs here yet, so they're drawn as boxes
and cylinders. Their mass is still counted.

**Masses:** base ≈ 23.0 kg (18.9 kg of it the MDF board), carriage ≈ 3.61 kg without the arm.
The carriage figure includes:
- the steel plate, standing in for the Unitree plate
- the motor (1.05 kg)
- 0.11 kg for the spinning rotor and gear, as seen at the rack

**Drive:** 57HD6013-03 stepper on a TB6600 driver, open loop. Seller spec:
- 1.8 N·m holding torque, giving the 75 N force limit
- 1.05 kg, 76 mm long, 480 g·cm² rotor inertia
- 1.8° step, 3 A/phase, 0.9 Ω, 3.5 mH

Speed cap 0.5 m/s (~200 rpm): assuming a 24 V supply, the TB6600 can push full current up to
about 440 rpm (1.1 m/s), so this keeps a 2× margin.

Not modelled:
- missed steps: an overloaded sim carriage lags and catches up instead of losing position
- torque falling off with speed: there's only a flat force cap and a 0.5 m/s speed cap
- backlash

**Friction:** 25 N Coulomb + 20 N·s/m viscous, the README's guess for waxed beech. Checked in Gazebo:
an unpowered 20 N push doesn't move the carriage, and 30 N does.

### Launch sequence
1. roscore + Gazebo with `worlds/z1_rail.world` (paused).
2. xacro → parameter `robot_description`.
3. `spawn_model` creates `z1_gazebo` and unpauses.
4. Loads Unitree's `robot_control.yaml` + `config/rail_control.yaml`.
5. Starts `joint_state_controller`, `Joint01…06_controller`, `gripper_controller`,
   `rail_controller`.
6. `robot_state_publisher` turns joint states into coordinate frames (TF).

## 5. From CAD to model (`cad/`)

| Path | Role |
|---|---|
| `whole12.zip`, `whole12/` | The CAD: 15 part STLs, each in its own frame (mm), plus `00_full_assembly.stl`. |
| `whole12_placements.json` | Where each of the 34 part copies sits in the assembly (all pure translations). |
| `tools/place_parts.py` | Finds the placements by matching each part's vertices against the assembly (24 axis rotations, 0.05 mm tolerance). |
| `tools/verify_placements.py` | Confirms the placed parts rebuild the assembly **triangle for triangle** (41004, none missing, none extra). |
| `mass_properties/` | Mass, centre of mass and inertia of every part of the design being built (README, CSV, JSON, the script that computed them). |
| `tools/gen_rail_xacro.py` | Splits parts into fixed and moving, takes inertials from `mass_properties/` (+ board, plate, motor; see `MOTOR` at the top), writes `z1_ext_gazebo/urdf/rail.xacro`. Needs only numpy. |
| `tools/freecad_import_rail.py` | FreeCAD macro that builds the rail as separate placed parts (see §7). |
| `whole12_rail.FCStd` | The FreeCAD model that macro produces. |

**Travel limit:** a mesh clash check over the full stroke found the runners hit the hard
stops at exactly ±520 mm, hence ±0.52 m. The limit switches (x = ±0.615 m, dogs at
carriage ±0.112 m) trip at about ±0.503 m, and the soft limits are ±0.50 m.

**Problems found in the CAD (worth fixing at the source):**
- The carriage-side drag-chain block cuts into one rail by about 1140 mm³, at every position.
- The lower pinion disc and one pin cut into one rail strip by about 734 mm³ (old pin-wheel
  pinion; replaced by gear B).
- `15_brake_block.stl` isn't used in either assembly, so it isn't in the model.

**If the CAD changes:** update `cad/whole12/`, then run `place_parts.py` →
`verify_placements.py` → `gen_rail_xacro.py` (numpy only), then `catkin_make`.
When motor values or real weights change, edit `MOTOR` in `gen_rail_xacro.py` (or the
JSON), regenerate, and set `rail_joint`'s `effort` in `z1_on_rail.xacro` to torque / 0.024 (and `velocity` if the supply voltage changes).

## 6. How to run

Full detail is in `todo_sim.md`. In short: steps 1–2 are on the host, everything else is in the container.

**One time**
```bash
# host: Docker + display access, then reboot
sudo pacman -S --needed docker xorg-xhost
sudo systemctl enable --now docker && sudo usermod -aG docker $USER

# host: create the container
xhost +SI:localuser:root
docker run -it --name z1sim --net=host --ipc=host \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix \
  --device /dev/dri -v ~/Desktop/projects/z1_ext:/z1_ext osrf/ros:noetic-desktop-full bash

# container: ROS packages + workspace
apt update && apt install -y git ros-noetic-ros-control ros-noetic-ros-controllers \
  ros-noetic-gazebo-ros-control ros-noetic-joint-state-controller \
  ros-noetic-effort-controllers libeigen3-dev libboost-dev
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/unitreerobotics/unitree_ros.git
git clone https://github.com/unitreerobotics/unitree_ros_to_real.git
mv unitree_ros_to_real/unitree_legged_msgs . && rm -rf unitree_ros_to_real
ln -s /z1_ext/z1_ext_gazebo ~/catkin_ws/src/
cd ~/catkin_ws && source /opt/ros/noetic/setup.bash && catkin_make
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc && source ~/.bashrc

# container: build sim_ctrl (again whenever z1_controller/sim changes)
cd /z1_ext/z1_controller && mkdir -p build_sim && cd build_sim && cmake .. && make -j$(nproc)
```

**Every session**
```bash
# host
xhost +SI:localuser:root && docker start -ai z1sim
# container: wait for "Started controllers: … rail_controller", press Play
roslaunch z1_ext_gazebo z1_rail.launch
```
Once the sim is playing, the Gazebo window starts `sim_ctrl k` itself in the *sim_ctrl* console at
the bottom (wait for `[rail] keyboard jog on`). Click the console (green border) and use the keys
below. Holding a key repeats it every 25 ms, and taps stay single characters, so you can type a
teach-repeat name after `8`. Moving the mouse over the 3D view doesn't take the keyboard away;
clicking somewhere else does, and the arm stops. **Restart controller** restarts it. It stops
with Gazebo. If another `sim_ctrl` is already running on the same ROS master (an old terminal),
the console says so and doesn't start a second one.

To run `sim_ctrl` yourself in a terminal instead, launch with `sim_ctrl:=false`, then in a second
terminal (`docker exec -it z1sim bash`): `cd /z1_ext/z1_controller/build_sim && ./sim_ctrl k`.

**Keys in `sim_ctrl k`**

| Key | Action |
|---|---|
| `` ` `` | Arm back to start pose |
| `1` | Passive |
| `2` | Joint control: q/a, w/s, e/d, r/f, t/g, y/h move joints 1–6 |
| `3` | Cartesian control |
| `=` | Calibration; also homes the carriage to the − limit switch (ends at −0.498 m) |
| `x` / `z` (hold) | Move the carriage +x / −x (0.2 m/s, 0.5 m/s² ramps), limited to ±0.50 m |

**Gamepad (sim only for now).** Launch with `sim_ctrl:=false`, then run
`python3 z1_controller/sim/z1_gamepad.py` **on the host**. It starts `sim_ctrl k` in `z1sim`
inside its own pseudo-terminal. Your keyboard works there as usual, and the pad's keys
(`/dev/input/js0`) are written straight into it, so window focus doesn't matter. Press `` ` ``,
then Start. Held pad keys repeat every 25 ms, because Unitree's keyboard reader treats a key as
released after 80 ms without a character. That reader also handles one key at a time, so when
two pad inputs are held only the most recent one moves. `--identify` prints button numbers, so
you can fix the mapping at the top of the script. `--dry-run` prints the pad keys without
starting `sim_ctrl`.

| Pad | Normal | Holding L2 |
|---|---|---|
| D-pad up / down | X+ / X− (`r`/`f`) | pitch (`w`/`s`) |
| D-pad left / right | Y+ / Y− (`t`/`g`) | roll (`q`/`a`) |
| Top / bottom face | Z+ / Z− (`y`/`h`) | yaw (`e`/`d`) |
| Left / right face | gripper (`up`/`down`) | same |
| L1 / R1 | carriage −x / +x (`z`/`x`) | same |
| Start | `3` Cartesian control | — |

**Teach in sim.** Gazebo has no hand-guiding, and Unitree's own key `7` records all-zero joints
in sim (it saves `getQFiltered()`, and only the real arm's UDP interface runs that filter). Use the
*Z1 teach* toolbar under the Gazebo menu bar instead. It only listens to the joint
states. Run only one `roslaunch` at a time: Ctrl-C the old one first, or a joint goes silent and the
panel says which one.
1. Click **Start recording** (red, enabled once the sim is playing). The panel shows `● REC`, the
   time, the row count and the joint angles.
2. Move the arm with the *sim_ctrl* console (`2` / `3`) or the gamepad. The console gets the
   keyboard back after Start and Stop, so you can keep jogging without clicking it again.
3. Click **Stop recording**. A dialog asks for the name of the record. Cancel or an empty name
   offers to discard the take.
4. It saves `z1_controller/config/Traj_<name>.csv`, which is the file the real teach mode writes.
   Replay it with `2` → `8` → `<name>`, on the real `z1_ctrl` or in `sim_ctrl`.

The panel is a gzclient GUI plugin (`z1_ext_gazebo/src/z1_teach_panel.cc`, plus the console in
`z1_sim_ctrl_console.cc`, built by `catkin_make` in the container). The console runs `sim_ctrl k`
in a pseudo-terminal, as `z1_gamepad.py` does. Only `z1_*.launch` files load it: they start gzclient through
`launch/include/z1_gui.launch`, which passes `--gui-client-plugin libz1_teach_panel.so`. Plain
Gazebo and `unitree_gazebo`'s launch files stay stock. Gazebo puts GUI plugins inside its OpenGL
view, which glitches on resize, so the plugin moves its widgets into a toolbar on the main window. A new `z1_*.launch` should include that file
and pass `gui:=false` to `empty_world.launch`. The output folder can be changed with
`teach_dir:=...`.

No GUI (SSH, headless)? `python3 z1_controller/sim/z1_teach_sim.py` **on the host** is the same
recorder in a terminal. It re-runs itself in `z1sim`, and `s` starts and stops recording.

The format is libZ1's: `i, q1..q6, gripperQ, qd1..qd6, gripperQd,` per 4 ms tick, with q/qd
low-passed at 3 Hz like on the real arm. Names may use letters, digits, `_` and `-`. It asks
before overwriting a file, drops takes under 0.2 s, and an empty name lets you discard the take.
`q` or Ctrl-C quits; a take still recording is discarded. Ticks follow sim time, so on the real
arm the replay runs at the speed you jogged. `sim_ctrl` paces on wall time, so a replay in sim
runs faster by Gazebo's real-time factor. The rail isn't recorded.

**Rail settings** (set before starting `sim_ctrl`): `rosparam set /z1_controller/rail_speed 0.2`,
also `rail_accel`, `rail_lower`, `rail_upper`, `rail_home_speed`, `rail_switch_pos`,
`rail_home_backoff` (m, m/s, m/s²).
**Direct command:** `rostopic pub -1 /z1_gazebo/rail_controller/command std_msgs/Float64 "data: 0.3"`.
SDK mode (`./sim_ctrl` without `k`) drives the arm only.

## 7. Viewing the rail in FreeCAD

- **Open:** `cad/whole12_rail.FCStd`.
- **Rebuild instead:** Macro → Macros… → set the macro location to `cad/tools/` → run
  `freecad_import_rail.py`. From a terminal, `freecadcmd cad/tools/freecad_import_rail.py`
  regenerates the `.FCStd`.
- **Groups:** `RailBase` (15 fixed parts) and `Carriage` (19 moving parts), in mm, in the
  same frame as `00_full_assembly.stl`.
- **Sliding:** change Carriage → Placement → Position → x (−520 … 520).
- **Solids:** parts are meshes. Set `MAKE_SOLIDS = True` in the macro for Part solids
  (needed for STEP export, cutting, picking faces and edges).

## 8. Limits
- The rail is invisible to the arm controller: no coordinated 7-axis motion, and the SDK
  can't command the rail.
- Simplified drive: the gear doesn't spin, and the stepper is a force-capped stiff spring
  (no missed steps, no torque–speed curve, no backlash).
- Motor values are the seller's spec; the 24 V supply is assumed. Masses use typical
  wood densities, and friction is a guess until measured on the built axis.
- Checked in the `z1sim` container (ROS Noetic, Gazebo 11):
  - The model loads and `sim_ctrl` builds.
  - A 0.3 m step saturates at the force and speed caps.
  - A 0.2 m/s profile tracks within about 5 mm.
  - Jog, soft limits and switch homing behave as described. This was tested with a stand-in
    for the keyboard, not the keyboard itself.
