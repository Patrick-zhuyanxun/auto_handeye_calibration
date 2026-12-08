# auto_handeye_calibration

[English](README.md) | 繁體中文 | [詳細說明](docs/DETAILS.zh-TW.md)

MoveIt 2 手臂的自動手眼校正。選好中心姿態後，手臂會自動走訪周圍的姿態、拍攝校正板，並算出相機位置。支援眼在手外（相機固定）與眼在手上（相機在手臂上）。

![主視窗](docs/images/overview_zh.png)

## 安裝

需要 ROS 2 Humble、相機驅動，以及已經能用 MoveIt 2 移動的手臂。

```bash
cd <ws>/src
git clone https://github.com/Patrick-zhuyanxun/auto_handeye_calibration.git
cd <ws>
rosdep install --from-paths src/auto_handeye_calibration -y --ignore-src
colcon build --packages-select auto_handeye_calibration
source install/setup.bash
```

## 設定你的手臂

存成 `my_robot.yaml`，把內容改成你的系統：

```yaml
format: auto_handeye_calibration/profile
version: 2
control:
  move_group_name: manipulator        # MoveIt 規劃群組
  base_frame: base_link               # 手臂基座
  tool_frame: tool0                   # 手臂法蘭
  velocity_scaling: 0.1               # 第一次請保持低速
detection:
  tf_source: builtin
  image_topic: /camera/image_raw
  camera_info_topic: /camera/camera_info
  tracking_base_frame: camera_color_optical_frame   # 影像的 frame_id
  tracking_marker_frame: calibration_target
  target:
    type: grid
    dictionary: DICT_APRILTAG_36h11
    rows: 4
    cols: 6
    marker_size: 0.04                 # 印出後「實際量到」的邊長 [m]
    separation: 0.01                  # marker 間距 [m]
general:
  setup: eye_on_base                  # 眼在手外；眼在手上用 eye_in_hand
  language: zh_TW
```

這些也都可以在介面的設定裡改。系統必須有發布 `/robot_description`，否則程式不允許手臂移動。

## 開始校正

1. 以 100% 列印校正板（A3），量 marker 邊長。眼在手外：固定在法蘭上；眼在手上：固定在工作區。

   ```bash
   ros2 run auto_handeye_calibration generate_board --target my_robot.yaml -o board
   ```

2. 先啟動 MoveIt 與相機，再啟動本工具。不加 `execute_motion:=true` 手臂就不會動，建議先這樣試一次。

   ```bash
   ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py \
        profile:=my_robot.yaml rviz:=true execute_motion:=true
   ```

3. 照視窗上的編號操作：
   - **1 中心姿態**：移動手臂，讓校正板在影像中央並稍微傾斜，按「以目前姿態為中心」。
   - **2 取樣範圍**：試跑選「小」，正式校正選「中」。
   - **3 可達性檢查**：按「產生並檢查」，在 RViz 查看姿態。
   - **4 執行**：按「全部執行」。第一次請勾選「逐點確認」與「移動前也確認」。
   - **5 校正結果**：按「儲存結果…」。

4. 把結果發布成靜態 TF：

   ```bash
   ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
   ```

## 安全

急停請放在手邊，視窗上的「停止」只是軟體停止。程式只會避開 MoveIt planning scene 裡的物體，請把相機、校正板與治具加進去。

實機只用過 FANUC CRX-30iA 搭配固定相機。眼在手上只做過模擬測試，其他手臂尚未測試。

## 更多

[詳細說明](docs/DETAILS.zh-TW.md)：圖解教學、疑難排解、所有設定、CLI、精度與測試。

Apache-2.0
