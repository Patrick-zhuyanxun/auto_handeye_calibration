# auto_handeye_calibration: full details

[Back to README](../README.md) | English | [繁體中文](DETAILS.zh-TW.md)

Automatic hand-eye calibration for any MoveIt 2 arm (ROS 2 Humble, Python, PyQt5 GUI and CLI).

1. Jog the arm so the calibration target sits roughly in the middle of the image, then record that pose as the **centre** with one click.
2. Set ranges for x/y/z and rx/ry/rz. The tool generates sample poses around the centre and checks IK, collisions and joint jumps for each one. **Before anything moves, RViz shows a ghost of the arm at every pose.**
3. The arm visits the poses one by one. For each pose MoveIt plans first, and the tool then executes exactly that planned trajectory. At each pose it records the `robot base → effector` and `camera → marker` transforms.
4. A built-in solver computes eye-on-base or eye-in-hand calibration with OpenCV `calibrateHandEye`. It reports quality metrics (residuals, leave-one-out spread, outlier samples, rotation diversity) and a plain verdict.
5. Also included:
   - a fiducial detector for ArUco, AprilTag, marker grids and ChArUco,
   - a printable board generator,
   - a headless CLI,
   - a node that publishes the result as a static TF.

> **Status:** used on one real setup so far: a FANUC CRX-30iA with a fixed Azure Kinect (eye-on-base, AprilTag grid, built-in detector). Two runs gave a residual RMS of 1.25 mm / 0.10° (14 samples) and 1.76 mm / 0.20° (23 samples, 1 outlier). Everything else, including eye-in-hand, other arms, other target types and `easy_handeye2`, has been tested only in simulation or not at all. Treat the first run on your robot as a supervised test.

## Contents

- [Requirements](#requirements)
- [Installation](#installation)
- [Step-by-step tutorial](#step-by-step-tutorial)
- [Quick start](#quick-start)
- [The GUI](#the-gui)
- [Operator workflow](#operator-workflow)
- [Safety behaviour](#safety-behaviour)
- [Angle wrap (0/360°, ±180°)](#angle-wrap-0360-180)
- [Pose definition](#pose-definition)
- [Joint ranges and IK preference](#joint-ranges-and-ik-preference)
- [Built-in solver and quality](#built-in-solver-and-quality)
- [Fiducial detector](#fiducial-detector)
- [Profiles](#profiles)
- [CLI](#cli)
- [Board generator](#board-generator)
- [Static TF publisher](#static-tf-publisher)
- [Nodes, topics and parameters](#nodes-topics-and-parameters)
- [RViz](#rviz)
- [Limitations](#limitations)
- [Testing](#testing)
- [License](#license)

## Requirements

- ROS 2 Humble.
- A running MoveIt 2 `move_group` for your robot with the standard interfaces:
  - `/compute_ik` (GetPositionIK)
  - `/move_action` (MoveGroup)
  - `/execute_trajectory` (ExecuteTrajectory)
  - `/joint_states` and `/robot_description`
  - Recommended: `/robot_description_semantic` (set `publish_robot_description_semantic: true` on `move_group`). Without it, fill in `joint_names`; otherwise the tool asks MoveIt with a plan-only request.
- A `camera → marker` transform on TF. It can come from any tracker that publishes this TF, from this package's `fiducial_detector` node, or from the detector built into the GUI/CLI (`tf_source: builtin`).
- apt packages:
  - `python3-opencv` (4.5.x and 4.7+ both work; the solver methods offered depend on the version, see Solver)
  - `python3-pil`
  - `python3-pyqt5`
  - `python3-numpy`
  - `python3-yaml`

  `rosdep` installs all of them.
- Optional: `easy_handeye2_msgs`. It is imported only when `sample_mode=easy_handeye2`.

Not supported:
- Several planning groups moving together, or a mobile base.
- `fisheye` / `equidistant` distortion models. Only `plumb_bob` and `rational_polynomial` are supported.
- Checking whether the target is still in the camera's field of view, or the board-to-camera angle. A pose is rejected only when detection fails.
- `moveit_py`. The tool talks to `move_group` only through its services and actions.

## Installation

```bash
cd <ws>/src
git clone https://github.com/Patrick-zhuyanxun/auto_handeye_calibration.git
cd <ws>
rosdep install --from-paths src/auto_handeye_calibration -y --ignore-src
colcon build --packages-select auto_handeye_calibration
source install/setup.bash
```

## Step-by-step tutorial

![Main window](images/overview_en.png)

Follow the numbers in the window: **1 Centre → 2 Range → 3 Check → 4 Run → 5 Result**. The screenshots come from a simulated arm and camera.

### Before you start

1. **Mount the board and the camera.** Camera fixed next to the robot: attach the board rigidly to the flange or tool (`eye_on_base`). Camera on the arm: fix the board in the workspace (`eye_in_hand`). Nothing may slip during the run.
2. **Print the board.**

   ```bash
   ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \
        --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board
   ```

   Print `board.pdf` at 100 % (this size, 310 × 210 mm, needs A3 paper) and glue it to a flat, stiff plate. **Measure a printed marker edge with a caliper**; you enter that value below. A wrong size gives a wrong calibration.

   <img src="images/board_example.png" width="420" alt="Example calibration board">

3. **Start your robot's MoveIt and your camera driver.**

### First start: settings (the arm cannot move)

```bash
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py rviz:=true
```

The badge at the top says **MOTION DISABLED**. Choose the language at the top right, then open the settings:

| Detection settings | Control settings |
|---|---|
| ![Detection settings](images/settings_detection_en.png) | ![Control settings](images/settings_control_en.png) |

- **Detection settings**: set *Marker pose source* to the built-in detector, pick the image and camera info topics and the camera frame, then enter the board type, rows, columns, gap and the **measured** marker size.
- **Control settings**: planning group, base frame and tool frame of your robot. Keep the velocity low for the first run.
- **General**: choose eye-on-base or eye-in-hand, then *Save profile…* (for example `my_robot.yaml`).

Press **Apply** in each dialog. When the *MoveIt*, *Joint states* and *Marker* chips are green, the setup works. Close the tool.

### Second start: calibrate (the arm will move)

Clear the workspace and keep the E-stop within reach. STOP in the window is a software stop only.

```bash
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py \
     profile:=my_robot.yaml rviz:=true execute_motion:=true
```

**Step 1: Centre.** Jog the arm until the board is near the middle of the image, tilted 10–25° to the camera. Press **Use current pose as centre**.

<img src="images/step1_centre_en.png" width="400" alt="Step 1: centre">

**Step 2: Range.** Choose how far the arm may move around the centre. Use **Small** (±20 mm, ±10°) for a first trial, then **Medium** (±50 mm, ±20°, 15 poses) for the real calibration. Rotation matters most: for the real calibration keep rx, ry and rz at about ±15° or more.

<img src="images/step2_range_en.png" width="400" alt="Step 2: range">

**Step 3: Check.** Press **Generate and check**. Nothing moves yet. Look at the ghost arms in RViz. Collision checking only knows objects in the MoveIt planning scene, so check the camera, board and cables yourself.

<img src="images/step3_check_en.png" width="800" alt="Step 3: check">

**Step 4: Run.** For the first run tick **Step confirm** and **Confirm before each move**, then press **Run all**. The arm waits for **Confirm move** before each pose and for **Sample and continue** after it:

![Step 4: step confirm](images/step4_step_en.png)

Once you trust the motion, untick both and the run is automatic:

![Step 4: automatic run](images/step4_run_en.png)

**Step 5: Result.** The result is computed after the run. Press **Save result…** to write `handeye_calibration.yaml`.

<img src="images/step5_result_en.png" width="800" alt="Step 5: result">

| Verdict | What to do |
|---|---|
| GOOD | Save it, then check it with an independent measurement. |
| MARGINAL | Usable if your task tolerates a few mm. Otherwise add poses or rotation, or remove outliers and recompute. |
| POOR | Do not use it. Check the marker size, the camera intrinsics and whether the board or camera moved. |

### Use the result

```bash
ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
```

This publishes the camera pose as a static TF. Calibrate again whenever the camera or the robot base moves.

### Troubleshooting

| Problem | Try |
|---|---|
| No camera image | Check the image topic in *Detection settings* and that the driver is publishing (`ros2 topic hz <topic>`). |
| Image shown, *Marker* chip not green | Check dictionary, rows, columns and first ID. Make the whole board visible. |
| Reprojection RMS too high | Lower the exposure: over-exposed white paper makes the markers look smaller. Check the measured size and the intrinsics. |
| "Pose ambiguous" | Tilt the board 10–25° or bring it closer. |
| Few or no reachable poses | Reduce the range, or choose a centre away from joint limits and singularities. |
| *Run all* is greyed out | Start with `execute_motion:=true`, then do steps 1 to 3. |

The rest of this page is the reference.

## Quick start

```bash
# 1) Start your robot's MoveIt (move_group) and your camera driver separately.

# 2) Calibration target. Print it at 100 % and measure the printed marker edge.
ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \
     --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board

# 3) Optional: a separate detector node. Skip this step if you use tf_source: builtin
#    or your own tracker.
ros2 launch auto_handeye_calibration fiducial_detector.launch.py \
     image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info target_file:=board_target.yaml

# 4) GUI with RViz. execute_motion defaults to false: plan and preview only.
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py profile:=my_robot.yaml rviz:=true
#    Robot motion is allowed only when requested explicitly on the command line:
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py profile:=my_robot.yaml execute_motion:=true

# 5) Publish the result as a static TF.
ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
```

Without a profile, pass the main settings as launch arguments:

```bash
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py base_frame:=base_link tool_frame:=tool0 \
     tracking_base_frame:=camera_color_optical_frame tracking_marker_frame:=calibration_target
```

Parameter precedence: node defaults < `params_file` < `profile` < launch arguments. An example profile is in `config/example_profile_fanuc_crx30ia.yaml`.

## The GUI

`calibration_gui` uses a single-window "workbench" layout. Text is available in English and Traditional Chinese.

**Header**
- Health chips: MoveIt, joint states, marker TF and the loaded profile. Each chip shows text and a colour.
- A **MOTION ENABLED / MOTION DISABLED** badge showing `execute_motion`.
- A language switch. Changing the language re-translates the window and any open settings dialogs straight away.
- Buttons for three separate settings dialogs:
  - **Detection settings**:
    - camera and camera_info topics, camera and marker frames, TF source, with a *Refresh lists* button that fills the drop-down lists from the running system,
    - target geometry, detection and sampling gates, preview topic,
    - a shortcut to generate a printable board.
  - **Control settings**:
    - MoveIt group, frames, topics and actions, with a *Refresh lists* button that fills the drop-down lists from the running system,
    - motion limits, sample mode,
    - advanced sampling: mode, seed, grid levels, translation frame, pivot, ordering,
    - `execute_motion`, shown read-only.
  - **General settings**: setup, solver method, verdict thresholds, language, and *Load profile… / Save profile…*.

  Velocity/acceleration scaling, settle time and sample mode apply immediately. Changing any other node parameter rebuilds the ROS connection, which clears poses and samples; the dialog asks for confirmation first if there is work to lose. Advanced sampling values apply to the next pose generation and keep the current poses.

**Cards** (scrollable)
- **1 Centre**:
  - live camera preview (the detector's debug image when `tf_source: builtin`, or `preview_image_topic`),
  - *Use current pose as centre*,
  - a readout of the centre pose,
  - a shortcut to the detection settings.
- **2 Range**:
  - min/max for x, y, z (mm) and rx, ry, rz (°), and the pose count,
  - *small / medium / large* presets,
  - a summary of the advanced sampling settings.
- **3 Check**:
  - one button that generates the poses and checks them (IK, collision, joint jump). Unreachable poses are dropped and new ones drawn until the requested number is found (up to 8 rounds; `grid` mode checks its grid once),
  - a summary line,
  - a pose table with status, reason and maximum joint change,
  - *Plan selected*, *Execute selected* and *Return to centre* (preview first, then confirm).
- **5 Result**:
  - a verdict pill (good / marginal / poor),
  - four headline numbers: samples, residual RMS, residual max and rotation RMS,
  - a sample table with *Capture* and *Remove* buttons,
  - *Recompute*, *Save result* and *Load samples*; with *Compute after Run all* the result is computed automatically.
  - With the launch argument `result_file:=<path>`, every computed result is also saved there. The file it replaces is kept as `*_previous`; a poor result goes to `*_poor` and replaces nothing.

**Run bar** (step 4, fixed at the bottom, always visible)
- Progress `i / N`.
- *Step-confirm* mode, and inside it *confirm before each move*.
- Operator buttons *Confirm move / Sample and continue / Skip*, shown only while the run is waiting for the operator.
- *Return to centre when done* (on by default): after a run that ends normally the arm moves back to the centre; not after a stop or a failed move.
- *Run all*.
- **STOP**, at the far right. STOP is never disabled and stays visible at every window size.

**Step enabling**
- Steps 2 and 3 unlock once a centre exists.
- *Run all* unlocks once at least one pose has passed the check **and** motion is enabled.
- The Result card unlocks once samples exist (or always with `sample_mode=easy_handeye2`).
- The current step's card is highlighted.

The window is sized from the available screen area, and the minimum size fits 1280×720.

## Operator workflow

Manual steps are marked **(manual)**.

1. **(manual)** Mount the target and the camera.
   - eye-on-base: the board is bolted to the flange and the camera is fixed.
   - eye-in-hand: the camera is on the arm and the board is fixed.
2. **(manual, once)** Generate and print the board with `generate_board`. Measure the printed marker edge and enter the measured value as the target `marker_size`.
3. **(manual)** Start the robot's MoveIt, the camera driver, and either a detector (`fiducial_detector` or your own tracker) or set `tf_source: builtin`.
4. **(manual)** Start the GUI. Check group, frames and topics in *Detection settings* and *Control settings* (*Refresh lists* helps), then save a profile in *General settings*.
5. **(manual)** Jog the arm with the teach pendant until the board is near the image centre, then press **Use current pose as centre** (card 1). This records both the TF pose and the joint configuration.
6. **(manual)** Set the ranges and pose count (card 2), or pick a preset.
7. Press **Generate and check** (card 3). The tool then runs IK, collision and joint-jump checks automatically and shows a ghost of every pose in RViz.
8. **(manual check)** Inspect the ghosts in RViz. If needed, select a row and press *Plan selected* to see the path.
9. **(manual confirmation)** Press **Run all** in the run bar. A confirmation dialog states the number of poses and the velocity scaling. The run then proceeds in one of two modes:
   - **Automatic**: move → settle → sample → next pose.
   - **Step-confirm**: at each pose the operator presses *Sample and continue* or *Skip*. With *confirm before each move*, the planned path is shown first and the arm moves only after *Confirm move*.
10. During sampling the tool automatically checks TF freshness, target stability and detection quality. A sample that fails these checks is marked *sample failed*, and the run continues.
11. **(manual)** In card 5, check the computed result (**Recompute** if needed). Check the verdict, residuals and outliers, remove bad samples and recompute if needed, then **Save result**.
12. **(manual)** Publish the result with `calibration_publisher`, or copy it into your URDF/launch files.

## Safety behaviour

- **`execute_motion` defaults to `false`.** It is read-only at run time. With the provided launch file and CLI it can be enabled only on the command line: `execute_motion:=true` for the launch file, `--execute` for the CLI; the launch file ignores `execute_motion` in its `params_file` and profiles reject it, and the GUI only displays it. Note: if you start the node yourself with `ros2 run ... --ros-args --params-file x.yaml`, any ROS parameter source, including that file, can set it — treat such a file as motion-enabling. While it is false, every execution path in the ROS layer raises `ExecutionRefused` before a goal is sent.
- All node parameters are read-only, so `ros2 param set` is refused at runtime. Settings change through the GUI dialogs, which rebuild the connection.
- A pose is executed only when all of the following hold. Each plan is executed at most once.
  - It passed the IK, collision and joint-jump checks.
  - It has a successful plan that is younger than `plan_max_age` and whose start matches the current `/joint_states` (`start_tolerance`).
  - `/joint_states` is fresh (`joint_state_max_age`).
  - The arm is near the recorded centre joint configuration (`joint_jump_threshold_*`).
  - The planned trajectory passed the path checks: inside the joint limits at every point, continuous (no jumps between points, continuous joints unwrapped), ending at the goal, no joint swinging more than `path_excursion_deg` / `_m` beyond its start/goal span, every point within `joint_jump_threshold_*` of the centre configuration, and no joint travelling more than `max_move_deg` / `_m` in one move. A plan that fails is not stored, so it cannot be executed; the reason is shown on the row. The return-to-centre preview uses the same checks except the centre-distance and move-length checks.
- The recorded centre configuration must name exactly the planning group's joints (checked on load and before every use), and a `joint_names` override must match the SRDF group. Mimic and fixed joints are never part of the group. If the group's joints are unknown, nothing may move.
- Capturing a new centre resets all pose rows; results computed for the old centre are never executable.
- The *Return to centre…* button always previews first and executes only after confirmation. *Return to centre when done* is covered by the *Run all* confirmation; with *Confirm before each move* it asks again.
- The centre joint configuration is recorded together with the centre and saved in pose-set files.
  - IK is seeded from it, and joint jumps are measured against it. Re-checking with the arm elsewhere therefore does not flip to another configuration.
  - Old pose-set files without it can be checked only while the arm is at the centre pose.
- **STOP** aborts the sequence and any wait.
  - **While a goal from this tool is executing**, the tool sends `"stop"` on `execution_event_topic` repeatedly, because Humble's move_group ignores ExecuteTrajectory cancel. It also re-sends cancel, until MoveIt reports a result.
  - If MoveIt does not acknowledge within `stop_ack_timeout`, or the action server disappears, the tool immediately reports that **it can no longer command a stop**.
  - **When no goal from this tool is running**, no stop is published, so other programs are not affected.
- **Ctrl-C (SIGINT) / SIGTERM** in `calibration_cli` and `calibration_gui` is the same software stop.
  - From the moment the program handles the signal, no further motion goal is sent by that process, whatever it was doing (start-up, IK check, dry run, planning, run).
  - If a motion is running, "stop" is repeated while ROS is still running, until MoveIt reports the halt or the timeouts expire. Then the program exits: the CLI with code 130, the GUI with code 0.
  - A second signal ends the CLI at once only when no motion goal is in flight; otherwise it keeps stopping.
  - With `ros2 run`, Ctrl-C in the terminal reaches the program. A SIGTERM sent to the `ros2 run` process does **not**: send it to the program itself. SIGKILL and closing the terminal (SIGHUP) are not handled, so a running motion continues.
- A STOP pressed after *Run all*, *Execute* or a confirmation always counts, even if the motion has not started yet. Only a new operator request clears it. In scripts, `run_all()` does not clear an earlier stop; call `reset_stop()` first.
- **This is a software stop, not a safety function.** On a real robot rely on the controller's E-stop and safety configuration.

## Angle wrap (0/360°, ±180°)

**Joint space.** Joint types and limits come from `robot_description` (URDF).
- A revolute joint with more than 360° of travel (e.g. ±225°) has IK solutions that differ by 2π. The tool picks the one that is within limits and closest to the centre configuration. It therefore never adds a full turn, and never asks a joint for a jump that one continuous motion cannot make.
- Continuous joints use the shortest wrapped difference. Revolute joints report absolute angles, so their difference is the real travel.
- The joint-jump check and the start-matches-state check both use the real travel.
- Without `robot_description`, joint types, limits and 2π normalisation are unknown. If no user joint range is configured, checking and planning still work as a preview (a warning is logged), but **execution is refused**. If a user range is configured, checking and planning are refused too.

**Cartesian space.**
- All pose maths uses rotation matrices and quaternions. The centre and the offsets are combined only by matrix products, so there are no Euler singularities or wrap problems, even with a centre near ±180°.
- Quaternions are normalised to w ≥ 0, so q and −q are the same pose.
- Euler angles shown in tables and logs are in (−180°, 180°]. The rx/ry/rz ranges are limited to [−180°, 180°].

## Pose definition

- **Translation offsets** are applied in the base frame, or in the tool frame of the centre pose (`translation_frame: base | tool`).
- **Rotation offsets** are intrinsic rotations in the tool frame, applied in the order rx → ry → rz: `R = R_centre · Rx · Ry · Rz`. This convention is pinned in the tests against scipy.
- **Pivot.** Rotations turn about a pivot point given in tool coordinates (default: the tool origin).
  - With the board bolted to the flange, use `tool_frame: flange` and set the pivot to the board centre in flange coordinates. The board then stays roughly where it was in the image while the wrist turns.
- **Sampling modes**:
  - `random` (seeded),
  - `halton` (low-discrepancy),
  - `grid` (N levels on each axis that has a range, all combinations, at most 2000 poses).
- **Ordering.** The centre always comes first. The other poses are ordered greedy-nearest-neighbour by travel (`rotation_weight` converts rotation to metres). The ordering is vectorised; 2000 poses take about 0.5-1.5 s on a 6-core desktop CPU. `sweep_axis` (*Sort order*: `travel`, `x`, `-x`, `y`, `-y`, `z`, `-z`) sorts along one position axis instead.

## Joint ranges and IK preference

Both live in **Control settings** and in the profile's `control:` section.

- **User joint ranges** (`joint_limits_override`, e.g. `["J6:-90:90"]`; in a profile also `{J6: [-90, 90]}`): ranges tighter than the URDF, in degrees for rotary joints and metres for prismatic joints, for example to protect the hose routing on the wrist (the FANUC example profile sets `J6: [-90, 90]`). They are intersected with the URDF limits and applied everywhere: choosing the 2π-equivalent of an IK solution, rejecting IK solutions outside the range (the row names the joint and the range), and every point of a planned trajectory. Capturing the centre warns if the parked configuration is already outside a range. Ranges and weights are always shown in card 2's summary line. **A configured range that cannot be applied** (no `robot_description`, or no such joint in the URDF) refuses checking, planning and execution, and the summary line says NOT APPLIED.
- **Weighted IK preference** (`joint_weights`, e.g. `["J6:3", "J1:0.5"]`, default 1.0 for every joint; `ik_extra_seeds`, default 2): IK is requested from several fixed seeds (the previous pose's solution, the centre configuration, and perturbations of the centre in which the most expensive joints are shifted by ±180°). Each result is normalised (2π equivalents, URDF and user ranges) and checked; the valid solution with the lowest weighted joint distance from the centre (`sqrt(Σ wⱼ Δⱼ²)`, rad for rotary and m for prismatic joints) is kept, and the row shows which candidate was chosen and its cost. The seeds are fixed and the search is bounded (at most 2 + `ik_extra_seeds` IK calls per pose). KDL itself falls back to random restarts when a seed does not converge, which happens near singularities (e.g. J5 ≈ 0 on a 6-axis wrist), so results there can differ between runs; park the arm away from singular configurations.
- **What weights can and cannot do.** For a 6-axis arm the set of IK solutions for a pose is discrete (a few branches plus 2π equivalents). Weights only choose among the solutions found; they cannot trade wrist rotation against base rotation continuously. If no candidate satisfies the ranges, the pose is rejected.
- MoveIt's KDL plugin (Humble) also has a `joint_weights` parameter, but it is a move_group kinematics setting that only biases the solver's iteration from a seed and cannot be set per request through `/compute_ik`. This tool does not use it.

## Built-in solver and quality

**Samples.** Each sample pairs `robot_base_frame → robot_effector_frame` and `tracking_base_frame (camera) → tracking_marker_frame`, both taken at the same image timestamp. A sample is rejected when:
- either transform is missing,
- the newest marker TF is older than `tf_max_age`,
- the target is not stable over `stable_window` (`stable_translation_mm` / `stable_rotation_deg`),
- `detector_status_topic` is set and the detector status for that image is missing, or its marker count or reprojection RMS fails `detector_min_markers` / `detector_max_rms_px`. These numbers are stored with the sample.

**Solver.** `cv2.calibrateHandEye` with `solver_method`: `park` (default), `horaud`, `andreff`, and on OpenCV ≥ 4.7 also `daniilidis`. `tsai` (all versions) and `daniilidis` (OpenCV < 4.7) are refused as unreliable (`calibration_cli --recompute ... --allow-unreliable` overrides this for experiments).
- Park is a closed-form least-squares solution that uses all motions at once.
- Measured on synthetic data (20 samples, 0.5 mm / 0.1° noise): with the default sampler ranges (±15/±15/±20°) every method succeeded on OpenCV 4.5.4 and 4.11. On 4.5.4, Tsai and Daniilidis fail once pair rotations get large (about 30 % / 15 % at ~130°, 70 % / 55 % at ~156°); on 4.11, Tsai returns a wrong result for small rotations (89 % with rotations up to 10°) that still pass the diversity check. Andreff never failed but was about 40 % less accurate on eye-on-base. Failed solves show up as a "poor" verdict or an error. Versions between 4.5.4 and 4.11 were not measured.

**Quality metrics:**
- **Residuals.** For each sample, the residual of the transform that should be constant (board in effector for eye-on-base, board in base for eye-in-hand), in mm and °, with RMS and maximum.
- **Leave-one-out spread** of the result.
- **Outliers.** A sample is an outlier when its residual is more than 3× the median residual and also above 2 mm / 0.3°.
- **Rotation diversity.** For the relative rotation vectors w of all sample pairs, the tool forms S = mean(w wᵀ). The square root of the second singular value is the "2nd-axis RMS rotation".
  - Below 3° the motion is degenerate (e.g. rotation about a single axis), and the solver refuses to compute.
  - Below 6° the tool warns.
  - With fewer than 8 samples there is also a warning that the leave-one-out spread is not very informative.

**Verdict** (thresholds `quality_good_mm/deg`, `quality_marginal_mm/deg`; defaults 1.0 mm / 0.2° and 3.0 mm / 0.5°):
- The verdict uses the worse of residual RMS and leave-one-out maximum, with translation and rotation judged separately.
- **Good**: within the good thresholds, no outliers, rotation diversity that is not marginal, at least 8 samples, and a leave-one-out spread computed for every subset. Otherwise the verdict is at most **marginal**, and the reason is shown.
- **Marginal**: within the marginal thresholds.
- **Poor**: anything else.

> Residuals and leave-one-out measure **consistency, not absolute error**, and they underestimate it. In simulation (eye-on-base, 12 samples) the leave-one-out maximum was 0.79 mm while the true error was 2.3 mm. For better accuracy, add samples and rotation diversity rather than trusting a small residual.

**Result file.** The result YAML contains:
- frames, setup and method,
- the creation time,
- every sample,
- residuals, leave-one-out, diversity and warnings.

`calibration_cli --recompute` recomputes it without ROS.

## Fiducial detector

The detector is available as the `fiducial_detector` node, or in-process in the GUI/CLI with `tf_source: builtin`. A profile's `detection.target` must state every key its target type needs (same check as `generate_board`), and a profile used with `tf_source: builtin` must have one; otherwise loading fails.

- **Implementation.** It uses only the OpenCV `aruco` module. It detects the OpenCV version at start-up and uses either the legacy API (≤ 4.6) or the 4.7+ API. Target geometry is defined by this package rather than by OpenCV's version-dependent board layouts, so printing, detection and pose estimation always agree.
- **Targets:**
  - a single ArUco marker,
  - a single AprilTag (`DICT_APRILTAG_*`),
  - ArUco/AprilTag marker grids (`grid`, AprilGrid-like),
  - ChArUco.
- **Accuracy measures:**
  - sub-pixel corner refinement;
  - one PnP over all board corners, then Levenberg-Marquardt refinement;
  - ChArUco poses use only the refined chessboard corners; the markers serve only for identification;
  - single markers use IPPE_SQUARE, which gives two solutions. If the alternative solution reprojects within `ambiguity_min_px` (default 1 px), or the ratio of the two errors is below `min_ambiguity_ratio` (default 2), the pose is ambiguous and is rejected;
  - too few markers, a reprojection RMS above the limit, or a pose behind the camera are rejected, and no TF is published.
- **Target frame.** The origin is at the target centre, x points right, y points up (as printed), and z points towards the camera.
- **Image encodings:** `bgr8`, `rgb8`, `bgra8`, `rgba8`, `mono8`/`8UC1` and `mono16`/`16UC1`. cv_bridge is not needed.
- **Outputs:**
  - TF `camera_frame → marker_frame`, stamped with the image time,
  - `~/debug_image`,
  - `~/status` (DiagnosticArray with detected, markers, points, reprojection_rms_px, ambiguity_ratio, reason, camera_frame, marker_frame).
- **Launch arguments:**
  - `image_topic` and `camera_info_topic`,
  - `camera_frame` (empty: the image header frame),
  - `marker_frame` (default `calibration_target`),
  - `target_file` (YAML with a `target:` section, e.g. the one written by `generate_board`),
  - `max_rate` (Hz, 0 = every image).

**Detector gates (all targets).**
- The two-pose (mirror) ambiguity check (`min_ambiguity_ratio`, `ambiguity_min_px`) applies to boards too: near-frontal, small or far boards are rejected as "pose ambiguous"; tilt the board 10–25°. Measured on the reference geometry (2×3 grid of 80 mm AprilTag 36h11, 24 mm gaps, 2048×1536 camera, fx ≈ 974 px, 0.7–1.5 m, tilts up to 25°): 0 wrong poses accepted, 92 % of frames accepted; on small boards (1×2 30 mm) the check removed all 41 flipped poses that the RMS gate had let through.
- Boards need at least 2 detected markers.
- Status keys `min_marker_px` and `warning`: the warning appears when the smallest marker edge is under 25 px (depth errors of 10 mm and more were seen below that).
- Frames are refused (`detected=false`, reason in the status) when K is invalid (non-finite, fx/fy ≤ 0), the distortion length does not fit the model, the image size differs from the camera_info width/height, camera_info width/height is 0, or binning/ROI is set. No non-finite TF is ever published.
- Target files (`target_file`, `generate_board --target`) may be a profile (v2 `detection.target`, v1 `target`), a `*_target.yaml` written by `generate_board`, or a bare target mapping. Unknown keys and missing required keys are errors. Required: `type`, `dictionary`, `marker_size`, plus `marker_id` (aruco/apriltag), `rows`/`cols`/`separation` (grid) or `rows`/`cols`/`square_size` (charuco).
- `fiducial_detector` parameters are read-only; restart the node to change them.

## Profiles

A profile is a YAML file with the robot, camera and target settings. Version 2 has three sections that match the three settings dialogs. Version 1 files, with a flat `parameters:` section, are still accepted.

- `detection:` holds the camera, target, TF source, and detection and sample gates. The target definition goes under `target:`.
- `control:` holds the MoveIt connection and motion limits. Advanced sampling settings go under `sampling:`.
- `general:` holds the setup, solver method, verdict thresholds and language.

A key placed in the wrong section is an error. **`execute_motion` is never allowed in a profile.**

```yaml
format: auto_handeye_calibration/profile
version: 2
detection:
  tf_source: builtin                   # run the detector inside the GUI / CLI process
  image_topic: /camera/image_raw
  camera_info_topic: /camera/camera_info
  tracking_base_frame: camera_color_optical_frame   # = image header frame_id
  tracking_marker_frame: calibration_target
  detector_min_markers: 4
  target:
    type: grid
    dictionary: DICT_APRILTAG_36h11
    rows: 4
    cols: 6
    marker_size: 0.04                  # MEASURED printed marker edge [m]
    separation: 0.01
control:
  move_group_name: manipulator
  base_frame: base_link
  tool_frame: flange
  velocity_scaling: 0.1
  sample_mode: builtin
  sampling: {mode: random, seed: 0, grid_levels: 2, translation_frame: base, pivot: [0.0, 0.0, 0.0], order: true}
general:
  setup: eye_on_base
  solver_method: park
  language: en
```

Load and save profiles in the GUI under *General settings*, or pass them with `profile:=` (launch) or `--profile` (CLI). `config/example_profile_fanuc_crx30ia.yaml` is a complete example for a FANUC CRX-30iA with `fanuc_moveit_config`.

## CLI

`calibration_cli` runs a saved pose set without the GUI, or recomputes a saved calibration. The pose-set YAML records the centre, the centre joint configuration, the poses and the sampling settings.

```bash
# reachability check only (no motion)
ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml
# plan every reachable pose from the current state (no motion)
ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml --dry-run
# MOVES THE ROBOT: execute, sample, compute and save
ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml --execute -o cal.yaml
# recompute a saved calibration (no ROS needed)
ros2 run auto_handeye_calibration calibration_cli --recompute cal.yaml --method horaud
```

The options are grouped (see `--help`). Options in the detection, control and general groups override the profile.
- **run**: `--profile`, `--poses`, `--dry-run`, `--execute`, `--recompute`, `-o/--output`.
- **detection**: `--tf-source`, `--image-topic`, `--camera-info-topic`, `--camera-frame`, `--marker-frame`.
- **control**: `--group`, `--base-frame`, `--tool-frame`, `--sample-mode`, `--velocity-scaling`.
- **general**: `--setup`, `--method`, `--lang en|zh_TW` (output language, default `en`).

Before `--execute`, the arm must already be at the pose set's centre configuration.

## Board generator

```bash
ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \
     --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board
ros2 run auto_handeye_calibration generate_board --target my_robot.yaml -o board   # target from a profile
```

- **Output files:**
  - `board.png`, with DPI metadata (`--dpi`, default 600),
  - `board.pdf`, the target plus a margin at 1:1 scale,
  - `board_target.yaml`.
- **Target types:** `aruco`, `apriltag`, `grid` and `charuco`. ChArUco boards also take `--square-size`; single markers take `--marker-id`.
- **Print at 100 % ("actual size") and measure the printed marker edge.** The configured `marker_size` must be the measured value.

## Static TF publisher

```bash
ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
```

This publishes the saved result as a static TF: `base → camera` for eye-on-base, or `effector → camera` for eye-in-hand.

The calibration is parent → camera optical frame. If the camera driver already publishes a TF tree for the camera (e.g. Azure Kinect `kinect_N_camera_base -> … -> kinect_N_rgb_camera_link`), set `camera_root_frame:=kinect_N_camera_base`: the publisher waits up to `tf_timeout` (10 s) for root → optical and publishes parent → `camera_root_frame` instead (eye-on-base: base → root; eye-in-hand: effector → root), so the optical frame keeps a single parent. It exits with an error if that TF is missing. The driver tree is read once at start-up. The node's parameters are read-only; restart it to change them.

## Nodes, topics and parameters

| Node / executable | Inputs | Outputs |
|---|---|---|
| `calibration_gui` (node `auto_handeye_calibration`) | `/joint_states`, TF, `/robot_description(_semantic)`, detector status | `~/markers` (MarkerArray), `~/ghost_state` (DisplayRobotState), `~/ghost_trajectory`, `~/planned_path` (DisplayTrajectory), all transient local; calls `/compute_ik`, `/move_action`, `/execute_trajectory`; `/trajectory_execution_event` on stop |
| `calibration_cli` | same as the GUI | stdout, calibration YAML |
| `fiducial_detector` | `image_topic`, `camera_info_topic` | TF `camera → marker_frame`, `~/debug_image`, `~/status` |
| `calibration_publisher` | `calibration_file` | static TF |
| `generate_board` | target definition | PNG, PDF, `*_target.yaml` |

Main GUI/CLI parameters (all read-only; the full list is `ros_interface.DEFAULT_PARAMS`):

| Parameter | Default | Notes |
|---|---|---|
| `move_group_name`, `base_frame`, `tool_frame` | `manipulator`, `base_link`, `flange` | planning group, pose reference frame, IK link |
| `joint_names` | empty | derived from the SRDF group (chain, joints, links, subgroups) plus the URDF; fallback: one plan-only request to MoveIt |
| `ik_service`, `move_group_action`, `execute_action`, `execution_event_topic`, `joint_states_topic` | standard names | |
| `velocity_scaling` / `acceleration_scaling` (capped by `max_*`) | 0.1 (cap 0.5) | |
| `settle_time` | 1.0 s | wait after reaching a pose |
| `joint_jump_threshold_deg` / `_m` | 90° / 0.2 m | relative to the centre configuration; revolute / prismatic |
| `joint_state_max_age`, `plan_max_age`, `start_tolerance`, `goal_check_tolerance`, `stop_ack_timeout` | 0.5 s, 60 s, 0.01 rad, 0.01 rad, 3 s | safety checks |
| `start_tolerance_m`, `goal_check_tolerance_m` | 0.001 m | the same for prismatic joints |
| `path_excursion_deg` / `_m`, `path_step_max_deg` / `_m`, `max_move_deg` / `_m` | 10° / 0.02 m, 30° / 0.05 m, 90° / 0.2 m | planned-path checks |
| `sample_mode` | `builtin` | `builtin` / `none` / `easy_handeye2` (`handeye_namespace`) / `trigger` (`trigger_service`, std_srvs/Trigger) |
| `setup` | `eye_on_base` | `eye_on_base` / `eye_in_hand` |
| `robot_base_frame`, `robot_effector_frame` | empty (= `base_frame`, `tool_frame`) | built-in solver |
| `tracking_base_frame`, `tracking_marker_frame` | empty | camera frame, target frame |
| `tf_max_age`, `stable_window`, `stable_translation_mm`, `stable_rotation_deg` | 0.5 s, 1.0 s, 0.5 mm, 0.1° | sample gates |
| `joint_limits_override`, `joint_weights`, `ik_extra_seeds` | empty, empty, 2 | user joint ranges, weighted IK preference (see above) |
| `sample_retries` | 2 | a sample rejected for a transient reason (too few / stale / unstable marker TF, missing detector status) is measured again over a fresh window; the gates are unchanged |
| `detector_status_topic`, `detector_min_markers`, `detector_max_rms_px` | empty, 1, 1.0 px | detection gates |
| `solver_method` | `park` | |
| `tf_source` | `external` | `builtin` runs the detector in-process |
| `image_topic`, `camera_info_topic`, `detector_max_rate`, `preview_image_topic` | `/camera/image_raw`, `/camera/camera_info`, 5 Hz, empty | camera input; empty preview topic = built-in detector debug image |
| `target_*` | grid, `DICT_APRILTAG_36h11`, 4×6, 0.04 m, 0.01 m | target definition (profile `detection.target`) |
| `quality_good_mm/deg`, `quality_marginal_mm/deg` | 1.0 / 0.2, 3.0 / 0.5 | verdict thresholds |
| `language` | empty (system locale) | `en` / `zh_TW`; also switchable in the GUI header |
| `execute_motion` | **false** | command line only |

## RViz

Launching with `rviz:=true` starts RViz with `rviz/auto_handeye_calibration.rviz`; its Fixed Frame follows `base_frame`. To use your own RViz configuration instead, add these displays:

- `MarkerArray`: `/auto_handeye_calibration/markers`
- `moveit_rviz_plugin/RobotState`: `/auto_handeye_calibration/ghost_state`
- `moveit_rviz_plugin/Trajectory`: `/auto_handeye_calibration/ghost_trajectory` (enable *Show Trail*)
- `moveit_rviz_plugin/Trajectory`: `/auto_handeye_calibration/planned_path`

## Limitations

- Real-hardware use is limited to one setup (see Status at the top).
- Collision checking covers only objects already in the MoveIt planning scene. Add the camera, the board and any fixtures to the scene yourself.
- After unreachable poses are skipped, the moves between neighbouring poses can be longer than the ordering estimated.
- Built-in solver accuracy depends on TF time synchronisation. The camera and the robot TF must use the same clock.
- The detector always works on the newest image (older frames are dropped) and favours accuracy over frame rate. Its debug image is throttled (`debug_max_rate`, 2 Hz) and downscaled (`debug_max_width`, 800 px) so the preview never slows detection.
- Known MoveIt 2 Humble behaviour (seen once in the mock tests): if Stop arrives exactly while move_group is still validating a just-received ExecuteTrajectory goal, move_group logs "Stopped trajectory execution" but the goal never finishes and its execute capability stays blocked. The arm does not move. The tool reports that it can no longer command a stop (check the arm with the E-stop / teach pendant), and every later execution request times out until move_group is restarted.

## Testing

Unit tests are pure Python and need neither ROS processes nor a display. They cover sampling, angle wrap, the solver, the detector, profiles, the board generator and the GUI string catalogue.

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q test/
```

Integration scripts run against a **mock** robot only. Use a dedicated `ROS_DOMAIN_ID` with `ROS_LOCALHOST_ONLY=1`, and never point them at a real robot.

```bash
export ROS_DOMAIN_ID=<unused id> ROS_LOCALHOST_ONLY=1
ros2 launch test/integration/crx30ia_mock_moveit.launch.py         # mock MoveIt for the tests
python3 test/integration/headless_e2e.py [--execute] [--slow]      # backend; --execute moves the MOCK
python3 test/integration/builtin_e2e.py [--inprocess-detector]     # simulated camera -> detector -> solver vs ground truth
QT_QPA_PLATFORM=offscreen python3 test/integration/gui_smoke.py OUT_DIR   # offscreen GUI smoke test
QT_QPA_PLATFORM=offscreen python3 test/integration/gui_run_e2e.py OUT_DIR # Run all through the real widgets
```

What the integration scripts cover:
- `headless_e2e.py` without `--execute`: every motion path must be refused. With `--execute`, it plans and executes on the mock. `--slow` adds the slow cases: stale-state waits, stop mid-motion, the Stop race, stop during settle/sample, and server-death and stop-ack timeouts.
- `builtin_e2e.py` runs eye-on-base and eye-in-hand. It covers the detector, the solver, `calibration_publisher` and the CLI.

`test/integration/crx30ia_mock_moveit.launch.py` is a mock FANUC CRX-30iA MoveIt setup for testing. It needs FANUC's `fanuc_crx_description` and `fanuc_moveit_config`.

## License

Apache-2.0. See `LICENSE` and `NOTICE`.
