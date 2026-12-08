# auto_handeye_calibration

English | [繁體中文](README.zh-TW.md) | [Full details](docs/DETAILS.md)

Automatic hand-eye calibration for MoveIt 2 arms. Pick a centre pose, and the arm visits poses around it, samples the board and computes the camera pose. Supports eye-on-base (fixed camera) and eye-in-hand (camera on the arm).

![Main window](docs/images/overview_en.png)

## Install

Needs ROS 2 Humble, a camera driver, and an arm that already moves with MoveIt 2.

```bash
cd <ws>/src
git clone https://github.com/Patrick-zhuyanxun/auto_handeye_calibration.git
cd <ws>
rosdep install --from-paths src/auto_handeye_calibration -y --ignore-src
colcon build --packages-select auto_handeye_calibration
source install/setup.bash
```

## Set up your arm

Save this as `my_robot.yaml` and change the values to match your system:

```yaml
format: auto_handeye_calibration/profile
version: 2
control:
  move_group_name: manipulator        # MoveIt planning group
  base_frame: base_link               # robot base
  tool_frame: tool0                   # robot flange
  velocity_scaling: 0.1               # keep it low for the first run
detection:
  tf_source: builtin
  image_topic: /camera/image_raw
  camera_info_topic: /camera/camera_info
  tracking_base_frame: camera_color_optical_frame   # frame_id of the image
  tracking_marker_frame: calibration_target
  target:
    type: grid
    dictionary: DICT_APRILTAG_36h11
    rows: 4
    cols: 6
    marker_size: 0.04                 # MEASURED on the printed board [m]
    separation: 0.01                  # gap between markers [m]
general:
  setup: eye_on_base                  # or eye_in_hand
  language: en
```

You can also change all of this in the GUI settings. `/robot_description` must be published, otherwise the arm is not allowed to move.

## Calibrate

1. Print the board at 100 % (A3) and measure a marker edge. Fix it to the flange (eye-on-base) or in the workspace (eye-in-hand).

   ```bash
   ros2 run auto_handeye_calibration generate_board --target my_robot.yaml -o board
   ```

2. Start your MoveIt and camera, then the tool. Without `execute_motion:=true` the arm cannot move, so try that first.

   ```bash
   ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py \
        profile:=my_robot.yaml rviz:=true execute_motion:=true
   ```

3. Follow the numbers in the window:
   - **1 Centre**: jog the arm until the board is in the middle of the image, slightly tilted, and press *Use current pose as centre*.
   - **2 Range**: choose *Small* for a trial, *Medium* for the real calibration.
   - **3 Check**: press *Generate and check* and look at the poses in RViz.
   - **4 Run**: press *Run all*. For the first run tick *Step confirm* and *Confirm before each move*.
   - **5 Result**: press *Save result…*.

4. Publish the result as a static TF:

   ```bash
   ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
   ```

## Safety

Keep the E-stop within reach: STOP in the window is only a software stop. Only objects in the MoveIt planning scene are avoided, so add your camera, board and fixtures.

Used on real hardware only with a FANUC CRX-30iA and a fixed camera. Eye-in-hand has been tested only in simulation, and other arms have not been tested.

## More

[Full details](docs/DETAILS.md): illustrated tutorial, troubleshooting, all settings, CLI, accuracy and tests.

Apache-2.0
