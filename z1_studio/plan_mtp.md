# z1_studio: Ctrl+click-to-move the gripper to a floor point

## Context
Right now z1_studio can only move the arm one joint at a time: you drag a part, use a slider or hold a key. This feature adds a quicker way to place the tool. **Ctrl+left-click a point on the floor** and the arm moves its **jaw tips to 7 cm above that point, with the gripper pointing straight down**. The motion goes through the existing speed limiter, so the feature works the same on the model alone and when connected (streamed as JOINTCTRL track).

Decisions made in the interview:
- **Trigger:** Ctrl+left-click. Existing left-click behaviour (orbit, joint drag) doesn't change.
- **Target:** the clicked ray crossed with the floor plane only (URDF z = 0), even if the ray passes through the robot.
- **TCP:** the jaw tips, 0.200 m along link06's x axis from the link06 origin (measured from the baked meshes: gripperStator at +0.051, jaw tips at +0.149 past that).
- **Hover:** fixed at 0.07 m above the point (a constant, no UI).
- **Orientation:** the tool axis points straight down. Joint 6 stays at its current value (the jaws keep their twist).
- **Rail:** fixed. The IK uses only J1–J6, and the carriage stays at `target_[Rail]`.
- **Path:** joint space, synced, so all joints arrive at the same moment through the existing limiter.
- **Unreachable:** don't move. Show a red marker and a `notice()` explaining why.

## Approach

### 1. Analytic IK: `src/Kinematics.{h,cpp}`
Add `bool Kinematics::solveTipDown(const QVector<double> &q, const QVector3D &tipWorld, QVector<double> *out, QString *why) const`, plus a `tipPosition(q)` helper. That helper is FK of link06 followed by its frame mapping (0.200, 0, 0), and the self-test and marker reuse it.

The geometry comes from `model.json`: J1 is yaw (z axis); J2, J3 and J4 are pitch (y axis); J5 is yaw; J6 is roll (x axis). With **J5 = 0** the tool axis lies in the arm's vertical plane, and pointing down means **J2 + J3 + J4 = π/2**, since Ry(+90°) turns link x into −z.
1. Express the target in the link00 frame using the current rail value (`forward(q)` for link00, inverted).
2. Wrist point (the J4 origin) = tip + (0.07 + 0.0492 + 0.200) = 0.3192 m straight up.
3. J1 = atan2(y, x). Also try J1 + π, where the arm reaches "over the shoulder" with J2 > 90°. Keep only candidates inside ±150°.
4. Solve the planar 2-link problem from the J2 origin (link00 z = 0.1035) to the wrist point. Link 1 is 0.35 m along −x; link 2 is (0.218, 0.057), so its length is 0.2253 m with a fixed angle offset. Use law of cosines, and try both elbow branches.
5. Set J4 = π/2 − J2 − J3, J5 = 0, J6 = the current value.
6. Filter by the joint limits in `Joint::lower/upper`. If several solutions remain, pick the one closest to the current q (weighted sum of |Δq|).
7. **Verify with FK.** Check that `tipPosition(sol)` is within 1 mm of the target and that link06's x axis is within 0.5° of −z. A sign error then fails loudly instead of moving the arm wrong.
8. If any step fails, set `why` to "out of reach (r = 0.62 m)", "too close to the base" or "joint limit (joint3)".

Expected reach on the floor with the 7 cm hover: roughly 0.13–0.54 m horizontally from the arm base.

### 2. Synced move: `src/Controller.{h,cpp}`
- Add a per-dof factor `double sync_[DofCount]`, default 1. In `step()`, scale the limiter with `vmax *= sync_[d]` and `amax *= sync_[d]²` (that pairing scales a trapezoid profile's duration by exactly 1/k). When a dof arrives (the existing "arrived"/settled branch), reset `sync_[d] = 1`.
- Add `Q_INVOKABLE QString moveTipTo(QVector3D floorPointWorld)`. It returns "" on success, or the reason it refused.
  - Refuse while `playing_` or `controllerBusy()`, with the same guards as `setDofTarget`.
  - Target = floor point + (0, 0, 0.07). Solve with `kin_.solveTipDown(target_, …)`, starting from `target_` with `target_[Rail]` for the rail.
  - For each of J1–J5, estimate the duration Tᵢ with the effective limits from `step()`: `VMAX*s`, `AMAX*max(s, 0.3)`, and `T = D/v + v/a`, or the triangular form when D is short. Take T = max Tᵢ and set `sync_[i] = Tᵢ / T`.
  - Clear `jog_` and `braking_` on those dofs (like `resetDof`), then `setDofTarget` each one.
  - Emit `notice()` on refusal.
- Reset `sync_[d] = 1` on any manual input for that dof (`dragDofTo`, `jog`, `resetDof`, `stopDof`, `home`), so manual control is never slowed.
- Add a constant `TIP_HOVER = 0.07` next to the other constants at the top of `Controller.cpp`.

### 3. Input and marker: `qml/RobotView.qml`
- In `onPressed`, before the pick: if `e.button === Qt.LeftButton && (e.modifiers & Qt.ControlModifier)`, build a ray from `view.mapTo3DScene(Qt.vector3d(x, y, 0))` and `(x, y, 1000)`, cross it with scene y = 0 (URDF z = 0), and convert the hit with `urdf.mapPositionFromScene`. Ignore a ray that points at or above the horizon. Call `Studio.moveTipTo(p)` and don't start an orbit or drag.
- Add a target marker under the `urdf` node: a small disc or cross on the floor plus a thin vertical line up to the hover height. It's green when accepted and red when refused. It fades about 1.5 s after the arm arrives (or after a refusal), using a `Timer`.
- Cursor: a crosshair while Ctrl is held over the view. This is optional, done through `Keys` handling on `root`.

### 4. Docs: `z1_studio/README.md`
Add a row to the "Using it" table: Ctrl+click on the floor sends the jaw tips to 7 cm above the point, pointing down, with the rail and joint 6 kept, joints synced, and a refusal if the point is out of reach.

## Critical files
- `z1_studio/src/Kinematics.h`, `.cpp`: `solveTipDown`, `tipPosition` (reuse `forward()`, `dofJoint()`)
- `z1_studio/src/Controller.h`, `.cpp`: `moveTipTo`, `sync_` in `step()` (reuse `setDofTarget`, `controllerBusy`, `notice`)
- `z1_studio/qml/RobotView.qml`: Ctrl+click ray-plane hit, marker
- `z1_studio/tests/selftest.cpp`: IK tests
- `z1_studio/src/UiSelfTest.cpp`: optional Ctrl+click case
- `z1_studio/README.md`

## Verification
1. **Self-test (headless):** in `tests/selftest.cpp`, sweep floor points on a grid over ±0.7 m around the base with the rail at −0.4, 0 and +0.4. For every point `solveTipDown` accepts, check that FK puts the tip within 1 mm of target + 7 cm, that the tool axis is within 0.5° of −z, that J6 hasn't changed and that every joint is within its limits. Also check that points at 0.8 m and 0.05 m are refused with a reason. Run with `cmake -S z1_studio -B z1_studio/build -DZ1_STUDIO_TESTS=ON && cmake --build z1_studio/build && z1_studio/build/z1_studio_selftest z1_studio/assets`.
2. **Sync check:** add a small headless check (or a selftest case driving `Controller::step()`) that after `moveTipTo` all moving joints reach their targets within a few ticks of each other.
3. **UI test:** add a Ctrl+click case to `UiSelfTest` (a mouse event with `Qt::ControlModifier` at a projected floor point). It waits, then checks the tip position and saves a screenshot. Run with `Z1_STUDIO_UITEST=/tmp/z1uitest z1_studio/build/z1_studio`.
4. **Manual:** run the app, Ctrl+click near and far floor points, behind the base and on the rail, and confirm the gripper points down, hovers about 7 cm over the marker, and is refused in red when out of reach. Then connect to `sim_ctrl` in SDK mode (README steps) and confirm the Gazebo arm follows.
