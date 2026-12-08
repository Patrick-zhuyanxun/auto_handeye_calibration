# auto_handeye_calibration：詳細說明

[回到 README](../README.zh-TW.md) | [English](DETAILS.md) | 繁體中文

適用於任何 MoveIt 2 機械手臂的自動手眼校正（ROS 2 Humble、Python，提供 PyQt5 GUI 與 CLI）。

1. 把手臂移到校正板大致位於影像中央的位置，按一下就記錄成「中心」。
2. 設定 x/y/z 與 rx/ry/rz 的範圍。工具會在中心周圍產生取樣姿態，並逐一檢查 IK、碰撞與關節跳動。**手臂移動前，RViz 會先顯示每個姿態下的手臂 ghost。**
3. 手臂依序移動到每個姿態。每個姿態都由 MoveIt 先規劃，工具再執行同一條軌跡。每到一個姿態，就記錄 `robot base → effector` 與 `camera → marker` 的轉換。
4. 內建求解器以 OpenCV `calibrateHandEye` 計算 eye-on-base 或 eye-in-hand 校正。結果附有品質指標（殘差、leave-one-out 分散、離群樣本、旋轉多樣性）與簡明的判定。
5. 另外附有：
   - ArUco / AprilTag / 格狀板 / ChArUco 偵測器，
   - 可列印的校正板產生器，
   - 不需 GUI 的 CLI，
   - 把結果發布成靜態 TF 的節點。

> **狀態：** 目前只在一套實機上使用過：FANUC CRX-30iA 搭配固定的 Azure Kinect（eye-on-base、AprilTag 格狀板、內建偵測器）。兩次校正的殘差 RMS 為 1.25 mm / 0.10°（14 筆樣本）與 1.76 mm / 0.20°（23 筆樣本，1 筆離群）。其他情況（eye-in-hand、其他手臂、其他標靶種類、`easy_handeye2`）只做過模擬測試，或尚未測試。第一次在你的機器人上使用時，請當作有人監看的測試。

## 目錄

- [需求](#需求)
- [安裝](#安裝)
- [圖解教學](#圖解教學)
- [快速開始](#快速開始)
- [GUI](#gui)
- [操作流程](#操作流程)
- [安全行為](#安全行為)
- [角度 wrap（0/360°、±180°）](#角度-wrap0360180)
- [姿態定義](#姿態定義)
- [關節範圍與 IK 偏好](#關節範圍與-ik-偏好)
- [內建求解與品質](#內建求解與品質)
- [偵測器](#偵測器)
- [Profile](#profile)
- [CLI](#cli)
- [校正板產生器](#校正板產生器)
- [靜態 TF 發布](#靜態-tf-發布)
- [節點、topic 與參數](#節點topic-與參數)
- [RViz](#rviz)
- [限制](#限制)
- [測試](#測試)
- [授權](#授權)

## 需求

- ROS 2 Humble。
- 機器人的 MoveIt 2 `move_group` 必須已在執行，並提供標準介面：
  - `/compute_ik`（GetPositionIK）
  - `/move_action`（MoveGroup）
  - `/execute_trajectory`（ExecuteTrajectory）
  - `/joint_states` 與 `/robot_description`
  - 建議：`/robot_description_semantic`（在 `move_group` 設定 `publish_robot_description_semantic: true`）。沒有時請填 `joint_names`；沒填的話，工具會以只規劃、不移動的請求向 MoveIt 查詢。
- TF 上要有 `camera → marker`。來源可以是任何會發布這個 TF 的追蹤器、本套件的 `fiducial_detector` 節點，或 GUI / CLI 內建的偵測器（`tf_source: builtin`）。
- apt 套件：
  - `python3-opencv`（4.5.x 與 4.7+ 都可以；可用的求解方法依版本而定，見「求解」）
  - `python3-pil`
  - `python3-pyqt5`
  - `python3-numpy`
  - `python3-yaml`

  以上都可以用 `rosdep` 安裝。
- 選用：`easy_handeye2_msgs`。只有在 `sample_mode=easy_handeye2` 時才會 import。

不支援：
- 多個規劃 group 同時運動，或移動底座。
- `fisheye` / `equidistant` 畸變模型，只支援 `plumb_bob` 與 `rational_polynomial`。
- 檢查標靶是否還在相機視野內，或板面與相機的夾角。只有偵測失敗時才會拒絕該姿態。
- `moveit_py`。工具只透過 `move_group` 的服務與 action 溝通。

## 安裝

```bash
cd <ws>/src
git clone https://github.com/Patrick-zhuyanxun/auto_handeye_calibration.git
cd <ws>
rosdep install --from-paths src/auto_handeye_calibration -y --ignore-src
colcon build --packages-select auto_handeye_calibration
source install/setup.bash
```

## 圖解教學

![主視窗](images/overview_zh.png)

照視窗上的編號操作：**1 中心姿態 → 2 取樣範圍 → 3 可達性檢查 → 4 執行 → 5 校正結果**。以下截圖來自模擬手臂與模擬相機。

### 開始之前

1. **固定校正板與相機。** 相機固定在手臂旁：把校正板牢牢固定在法蘭或工具上（`eye_on_base`）。相機裝在手臂上：把校正板固定在工作區（`eye_in_hand`）。過程中兩者都不能鬆動。
2. **列印校正板。**

   ```bash
   ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \
        --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board
   ```

   以 100% 列印 `board.pdf`（這個尺寸是 310 × 210 mm，需要 A3 紙），貼在平整、不易變形的板子上。**用卡尺量印出來的 marker 邊長**，稍後要填入。尺寸填錯，校正結果就會錯。

   <img src="images/board_example.png" width="420" alt="校正板範例">

3. **啟動機器人的 MoveIt 與相機驅動。**

### 第一次啟動：設定（手臂不會動）

```bash
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py rviz:=true
```

上方會顯示 **手臂動作：已停用**。在右上角選擇語言，再打開設定：

| 辨識設定 | 控制設定 |
|---|---|
| ![辨識設定](images/settings_detection_zh.png) | ![控制設定](images/settings_control_zh.png) |

- **辨識設定**：標靶姿態來源選內建偵測器，選擇影像與 camera info topic、相機座標系，再填入校正板種類、列數、行數、間距，以及**實際量到的** marker 邊長。
- **控制設定**：填入機器人的規劃群組、基座座標系與工具座標系。第一次執行請用低速。
- **一般**：選擇 eye-on-base 或 eye-in-hand，再按「儲存設定檔…」（例如 `my_robot.yaml`）。

每個設定視窗都要按 **套用**。MoveIt、關節狀態、標靶三個燈號都變綠，就代表設定正確。接著關閉程式。

### 第二次啟動：開始校正（手臂會動）

請先清空工作區，並把急停放在手邊。視窗上的「停止」只是軟體停止。

```bash
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py \
     profile:=my_robot.yaml rviz:=true execute_motion:=true
```

**步驟 1：中心姿態。** 移動手臂，讓校正板接近影像中央，並與相機夾 10–25° 的傾角，再按 **以目前姿態為中心**。

<img src="images/step1_centre_zh.png" width="400" alt="步驟 1：中心姿態">

**步驟 2：取樣範圍。** 設定手臂可以在中心附近移動多遠。第一次試跑用 **小**（±20 mm、±10°），正式校正用 **中**（±50 mm、±20°、15 個姿態）。旋轉最重要：正式校正時 rx、ry、rz 請保持在約 ±15° 以上。

<img src="images/step2_range_zh.png" width="400" alt="步驟 2：取樣範圍">

**步驟 3：可達性檢查。** 按 **產生並檢查**，這時手臂還不會動。請在 RViz 查看每個姿態的手臂 ghost。碰撞檢查只認得 MoveIt planning scene 裡的物體，相機、校正板與線材要自己確認。

<img src="images/step3_check_zh.png" width="800" alt="步驟 3：可達性檢查">

**步驟 4：執行。** 第一次請勾選 **逐點確認** 與 **移動前也確認**，再按 **全部執行**。每個姿態移動前要按 **確認移動**，到達後按 **取樣並繼續**：

![步驟 4：逐點確認](images/step4_step_zh.png)

確認動作安全後，取消這兩個勾選就會全自動執行：

![步驟 4：自動執行](images/step4_run_zh.png)

**步驟 5：校正結果。** 執行完會自動計算。按 **儲存結果…** 存成 `handeye_calibration.yaml`。

<img src="images/step5_result_zh.png" width="800" alt="步驟 5：校正結果">

| 判定 | 怎麼做 |
|---|---|
| 良好 | 儲存，再用獨立的量測驗證一次。 |
| 勉強 | 工作能容許幾 mm 誤差就可以用。否則請增加姿態數或旋轉範圍，或刪除離群樣本後重算。 |
| 不佳 | 不要使用。檢查 marker 邊長、相機內參，以及校正板或相機是否移動過。 |

### 使用結果

```bash
ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
```

這會把相機位置發布成靜態 TF。相機或機器人基座移動過，就要重新校正。

### 疑難排解

| 問題 | 處理方式 |
|---|---|
| 沒有相機影像 | 檢查「辨識設定」的影像 topic，並確認驅動有在發布（`ros2 topic hz <topic>`）。 |
| 有影像，但標靶燈號不是綠色 | 檢查字典、列數、行數與起始 ID，並讓整塊板子都在畫面內。 |
| 重投影 RMS 太高 | 降低曝光：白紙過曝會讓 marker 看起來變小。再檢查量測尺寸與相機內參。 |
| 顯示姿態有歧義 | 把板子傾斜 10–25°，或移近一點。 |
| 可達姿態很少或沒有 | 縮小範圍，或把中心移離關節極限與奇異點。 |
| 「全部執行」是灰色 | 啟動時加上 `execute_motion:=true`，再完成步驟 1 到 3。 |

以下是完整的參考說明。

## 快速開始

```bash
# 1) 另外啟動機器人的 MoveIt（move_group）與相機驅動。

# 2) 校正板：以 100% 列印，並量測印出的 marker 邊長。
ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \
     --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board

# 3) 選用：獨立的偵測節點。若使用 tf_source: builtin 或自己的追蹤器，可跳過這一步。
ros2 launch auto_handeye_calibration fiducial_detector.launch.py \
     image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info target_file:=board_target.yaml

# 4) GUI 加 RViz。execute_motion 預設為 false，只能規劃與預覽。
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py profile:=my_robot.yaml rviz:=true
#    要允許手臂移動，必須在命令列明確指定：
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py profile:=my_robot.yaml execute_motion:=true

# 5) 把校正結果發布成靜態 TF。
ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
```

不使用 profile 時，可以用 launch 引數指定主要設定：

```bash
ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py base_frame:=base_link tool_frame:=tool0 \
     tracking_base_frame:=camera_color_optical_frame tracking_marker_frame:=calibration_target
```

參數的優先順序：節點預設 < `params_file` < `profile` < launch 引數。Profile 範例在 `config/example_profile_fanuc_crx30ia.yaml`。

## GUI

`calibration_gui` 採單一視窗的「工作台」版面，介面文字提供英文與繁體中文。

**頂端列**
- 狀態燈號：MoveIt、關節狀態、marker TF、已載入的 profile。每個燈號都同時顯示文字與顏色。
- 顯示 `execute_motion` 的 **手臂動作：已啟用 / 已停用** 標示。
- 語言切換。切換後，主視窗與所有開啟中的設定視窗會立即改成新的語言。
- 三個獨立設定視窗的按鈕：
  - **辨識設定**：
    - 影像與 camera_info topic、相機與 marker 座標系、TF 來源，「重新整理清單」按鈕可從執行中的系統填入下拉選單，
    - 標靶幾何、偵測與取樣條件、預覽 topic，
    - 產生可列印校正板的捷徑。
  - **控制設定**：
    - MoveIt group、座標系、topic 與 action，「重新整理清單」按鈕可從執行中的系統填入下拉選單，
    - 運動限制、取樣模式，
    - 進階取樣：模式、亂數種子、格點層數、平移座標系、旋轉支點、排序，
    - `execute_motion`，唯讀顯示。
  - **一般設定**：setup、求解方法、判定門檻、語言，以及「載入設定檔… / 儲存設定檔…」（profile）。

  速度 / 加速度比例、穩定時間與取樣模式立即生效。變更其他任何節點參數都會重建 ROS 連線，並清除姿態與樣本；若有尚未保存的工作，會先要求確認。進階取樣設定用於下一次產生姿態，不影響目前的姿態。

**卡片**（可捲動）
- **1 中心**：
  - 即時相機預覽（`tf_source: builtin` 時為偵測器的除錯影像，或 `preview_image_topic`），
  - 「以目前姿態為中心」，
  - 中心姿態讀值，
  - 辨識設定的捷徑。
- **2 範圍**：
  - x、y、z（mm）與 rx、ry、rz（°）的最小 / 最大值，以及姿態數量，
  - 「小 / 中 / 大」預設組合，
  - 進階取樣設定的摘要。
- **3 檢查**：
  - 單一按鈕，同時產生姿態並檢查（IK、碰撞、關節跳動）。不可達的姿態會捨棄並補抽，直到湊滿指定數量（最多 8 輪；`grid` 模式只檢查一次格點），
  - 一行摘要，
  - 姿態表格，列出狀態、原因與最大關節變化，
  - 「規劃選取」、「執行選取」、「回到中心」（一律先預覽，再確認）。
- **5 結果**：
  - 判定標籤（良好 / 勉強 / 不佳），
  - 四個主要數字：樣本數、殘差 RMS、殘差最大值、旋轉 RMS，
  - 樣本表格，附「取樣」與「刪除」按鈕，
  - 「重新計算」、「儲存結果」、「載入樣本」；勾選「全部執行後自動計算」時會自動算出結果。
  - 加上 launch 引數 `result_file:=<路徑>` 時，每次算出的結果也會自動存到該檔。被取代的檔案保留為 `*_previous`；不佳的結果存成 `*_poor`，不取代任何檔案。

**執行列**（步驟 4，固定在底部，永遠可見）
- 進度 `i / N`。
- 「逐點確認」模式，其下還有「移動前也確認」。
- 操作者按鈕「確認移動 / 取樣並繼續 / 略過」，只在等待操作者時出現。
- 「結束後回到中心」（預設開啟）：正常結束後手臂會回到中心；按過停止或移動失敗時不會。
- 「全部執行」。
- 最右側的 **停止**。停止按鈕永遠不會被停用，在任何視窗大小下都看得到。

**步驟啟用**
- 有中心之後，才能使用步驟 2、3。
- 至少一個姿態通過檢查，**而且**允許移動時，「全部執行」才會啟用。
- 有樣本之後（`sample_mode=easy_handeye2` 時則一直），結果卡片才會啟用。
- 目前步驟的卡片會醒目標示。

視窗大小依螢幕可用範圍決定，最小尺寸可放進 1280×720。

## 操作流程

標示 **（手動）** 的步驟需要操作者動手。

1. **（手動）** 安裝標靶與相機。
   - eye-on-base：校正板鎖在法蘭上，相機固定。
   - eye-in-hand：相機裝在手臂上，校正板固定。
2. **（手動，一次）** 用 `generate_board` 產生並列印校正板。量測印出的 marker 邊長，把量測值填入標靶的 `marker_size`。
3. **（手動）** 啟動機器人的 MoveIt、相機驅動，以及偵測器（`fiducial_detector` 或自己的追蹤器）。也可以改設 `tf_source: builtin`。
4. **（手動）** 啟動 GUI。在「辨識設定」與「控制設定」確認 group、座標系與 topic（可用「重新整理清單」），再到「一般設定」存成 profile。
5. **（手動）** 用教導器把手臂移到校正板接近影像中央的位置，按卡片 1 的 **以目前姿態為中心**。這一步會同時記錄 TF 姿態與關節組態。
6. **（手動）** 在卡片 2 設定範圍與姿態數量，或選一個預設組合。
7. 按卡片 3 的 **產生並檢查**。之後工具會自動完成 IK、碰撞與關節跳動檢查，並在 RViz 顯示每個姿態的 ghost。
8. **（手動檢查）** 在 RViz 查看 ghost。必要時選一列，按「規劃選取」查看路徑。
9. **（手動確認）** 按執行列的 **全部執行**。確認視窗會顯示姿態數與速度比例。之後依所選模式進行：
   - **全自動**：移動 → 穩定 → 取樣 → 下一點。
   - **逐點確認**：每到一點，由操作者按「取樣並繼續」或「略過」。若勾選「移動前也確認」，會先顯示規劃路徑，按「確認移動」後手臂才會動。
10. 取樣時，工具會自動檢查 TF 是否新鮮、標靶是否穩定，以及偵測品質。不合格的樣本會標成「取樣失敗」，然後繼續下一點。
11. **（手動）** 在卡片 5 查看算出的結果（必要時按 **重新計算**）。檢查判定、殘差與離群樣本，必要時刪除不良樣本並重算，然後 **儲存結果**。
12. **（手動）** 用 `calibration_publisher` 發布結果，或把結果寫進你的 URDF / launch。

## 安全行為

- **`execute_motion` 預設為 `false`。** 執行中為唯讀參數。使用本套件的 launch 檔與 CLI 時，只能在命令列打開：launch 用 `execute_motion:=true`，CLI 用 `--execute`；launch 會忽略 `params_file` 中的 `execute_motion`，profile 會拒絕它，GUI 只顯示它的值。注意：若自行以 `ros2 run ... --ros-args --params-file x.yaml` 啟動節點，任何 ROS 參數來源（包括該檔案）都能設定它，這種檔案應視為允許移動。為 false 時，ROS 層的每一條執行路徑都會在送出 goal 之前丟出 `ExecutionRefused`。
- 所有節點參數都是唯讀的，執行中用 `ros2 param set` 會被拒絕。要變更設定，請透過 GUI 的設定視窗，它會重建連線。
- 只有同時符合以下所有條件的姿態才會被執行，而且每條規劃最多只執行一次：
  - 通過 IK、碰撞與關節跳動檢查。
  - 有一條成功的規劃，未超過 `plan_max_age`，且起點與目前的 `/joint_states` 相符（`start_tolerance`）。
  - `/joint_states` 沒有過舊（`joint_state_max_age`）。
  - 手臂目前在記錄的中心關節組態附近（`joint_jump_threshold_*`）。
  - 規劃的軌跡通過路徑檢查：每一點都在關節極限內、連續（點與點之間沒有跳動，連續關節先展開）、終點等於目標、沒有任何關節超出起點/目標範圍超過 `path_excursion_deg` / `_m`、每一點都在中心組態的 `joint_jump_threshold_*` 範圍內，且單次移動中沒有關節移動超過 `max_move_deg` / `_m`。未通過的規劃不會被儲存，因此不能執行，原因會顯示在該列。回中心預覽使用同樣的檢查，但不檢查與中心的距離和移動長度。
- 記錄的中心組態必須剛好包含規劃 group 的關節（載入時與每次使用前都會檢查），`joint_names` 覆寫值必須與 SRDF group 相符。mimic 關節與固定關節不屬於 group。group 的關節未知時，不允許任何移動。
- 擷取新的中心會重設所有姿態列；為舊中心算出的結果一律不能執行。
- 「回到中心…」按鈕一律先預覽，確認後才執行。「結束後回到中心」則包含在「全部執行」的確認中；勾選「移動前也確認」時會再問一次。
- 擷取中心時會同時記錄中心關節組態，並存進姿態組檔案。
  - IK 從這個組態 seed，關節跳動也以它為基準，所以手臂在別處時重新檢查，不會翻轉到其他組態。
  - 沒有這項資料的舊姿態組，只能在手臂位於中心姿態時檢查。
- **停止** 會中止序列與所有等待。
  - **本工具的 goal 正在執行時**，因為 Humble 的 move_group 會忽略 ExecuteTrajectory 的 cancel，工具會持續在 `execution_event_topic` 送出 `"stop"`，並重送 cancel，直到 MoveIt 回報結果為止。
  - 若 MoveIt 在 `stop_ack_timeout` 內沒有回應，或 action server 消失，會立即回報 **本工具已無法下達停止指令**。
  - **沒有本工具的 goal 在執行時**，不會送出 stop，以免影響其他程式。
- **Ctrl-C（SIGINT）/ SIGTERM**：`calibration_cli` 與 `calibration_gui` 都會做同樣的軟體停止。
  - 程式處理到訊號之後，不論當時在做什麼（啟動、IK 檢查、dry run、規劃、執行），該程序都不會再送出任何移動 goal。
  - 若正在移動，會在 ROS 仍運作時重複送出 "stop"，直到 MoveIt 回報停止或逾時，然後結束：CLI 的代碼為 130，GUI 為 0。
  - 第二次訊號只有在沒有移動 goal 進行中時才會立即結束 CLI；否則會繼續停止。
  - 使用 `ros2 run` 時，在終端機按 Ctrl-C 會傳到程式；送給 `ros2 run` 程序的 SIGTERM **不會**，請直接送給程式本身。SIGKILL 與關閉終端機（SIGHUP）不處理，進行中的移動會繼續。
- 在「全部執行」、「執行」或確認之後按下的「停止」一定有效，即使移動尚未開始；只有操作者新的要求才會清除它。在腳本中，`run_all()` 不會清除先前的停止，請先呼叫 `reset_stop()`。
- **這是軟體停止，不是安全功能。** 實機上請以控制器的急停與安全設定為準。

## 角度 wrap（0/360°、±180°）

**關節空間。** 關節型式與極限從 `robot_description`（URDF）讀取。
- 可動範圍超過 360° 的 revolute 關節（例如 ±225°），會有相差 2π 的等價 IK 解。工具會選「在極限內、且最接近中心組態」的那一個。因此不會多轉一圈，也不會要求關節做一次連續移動無法完成的跨越。
- continuous 關節的差值取最短的 wrap 角度。revolute 關節回報的是絕對角度，差值就是實際行程。
- 關節跳動檢查與「起點是否相符」檢查都使用實際行程。
- 沒有 `robot_description` 時，關節型式、極限與 2π 正規化都未知。若沒有設定使用者關節範圍，仍可檢查與規劃作為預覽（log 中警告），但**拒絕執行**；若有設定使用者範圍，檢查與規劃也會被拒絕。

**笛卡兒空間。**
- 姿態運算全部使用旋轉矩陣與四元數。中心與偏移量只以矩陣相乘組合，因此沒有 Euler 角的奇異點或 wrap 問題，中心在 ±180° 附近也一樣。
- 四元數一律正規化成 w ≥ 0，q 與 −q 視為同一個姿態。
- 表格與 log 中的 Euler 角落在 (−180°, 180°]。rx/ry/rz 範圍限制在 [−180°, 180°]。

## 姿態定義

- **平移偏移**：在基座座標系，或中心姿態的工具座標系中套用（`translation_frame: base | tool`）。
- **旋轉偏移**：在工具座標系中依 rx → ry → rz 內旋組合，即 `R = R_center · Rx · Ry · Rz`。這個慣例已在測試中以 scipy 固定。
- **旋轉支點**：旋轉繞一個以工具座標表示的支點進行（預設為工具原點）。
  - 校正板鎖在法蘭上時，`tool_frame` 用 `flange`，支點設成板中心在法蘭座標系中的位置。這樣手腕轉動時，板子會大致留在影像中原來的位置。
- **取樣模式**：
  - `random`（可設亂數種子），
  - `halton`（低差異序列），
  - `grid`（每個有範圍的軸取 N 個值，做全組合，上限 2000 點）。
- **排序**：中心一定排第一個。其餘姿態依移動量做貪婪最近鄰排序（`rotation_weight` 把旋轉換算成公尺）。排序以向量化計算，2000 點在 6 核心桌機 CPU 上約需 0.5–1.5 秒。`sweep_axis`（`travel`、`x`、`-x`、`y`、`-y`、`z`、`-z`）可改成沿單一位置軸排序。

## 關節範圍與 IK 偏好

兩者都在 **控制設定**，以及 profile 的 `control:` 段。

- **使用者關節範圍**（`joint_limits_override`，例如 `["J6:-90:90"]`；profile 中也可寫成 `{J6: [-90, 90]}`）：比 URDF 更嚴格的範圍，旋轉關節用度、線性關節用公尺，例如保護手腕的管線走向（FANUC 範例 profile 設定 `J6: [-90, 90]`）。它會與 URDF 極限取交集並套用於所有地方：選擇 IK 解的 2π 等價值、拒絕超出範圍的 IK 解（該列會寫出關節與範圍），以及規劃軌跡的每一點。擷取中心時，若停放的組態已經超出範圍會發出警告。範圍與權重一律顯示在卡片 2 的摘要列。**設定的範圍無法套用時**（沒有 `robot_description`，或 URDF 中沒有該關節），會拒絕檢查、規劃與執行，摘要列會標示【未套用】。
- **加權 IK 偏好**（`joint_weights`，例如 `["J6:3", "J1:0.5"]`，每個關節預設 1.0；`ik_extra_seeds`，預設 2）：從數個固定種子求 IK（前一個姿態的解、中心組態，以及把成本最高的關節轉 ±180° 的中心擾動）。每個結果都經過正規化（2π 等價值、URDF 與使用者範圍）與檢查，保留與中心加權關節距離（`sqrt(Σ wⱼ Δⱼ²)`，旋轉關節用 rad、線性關節用 m）最小的有效解，並在該列顯示選用的候選解與成本。種子固定且搜尋有上限（每個姿態最多 2 + `ik_extra_seeds` 次 IK）。KDL 本身在種子無法收斂時會改用隨機重啟，這會發生在奇異點附近（例如六軸手腕的 J5 ≈ 0），因此該處的結果在不同次執行之間可能不同；請把手臂停在遠離奇異組態的位置。
- **權重能做與不能做的事**：六軸手臂對一個姿態的 IK 解是離散的（幾個分支加上 2π 等價值）。權重只能在找到的解之中選擇，無法讓手腕旋轉與底座旋轉連續地互相替代。若沒有任何候選解符合範圍，該姿態會被拒絕。
- MoveIt 的 KDL plugin（Humble）也有 `joint_weights` 參數，但它是 move_group 的運動學設定，只影響求解器從種子開始的迭代方向，無法透過 `/compute_ik` 逐次設定。本工具沒有使用它。

## 內建求解與品質

**樣本。** 每筆樣本取同一張影像時間戳的 `robot_base_frame → robot_effector_frame` 與 `tracking_base_frame（相機）→ tracking_marker_frame`。以下情況會拒絕取樣：
- 任一轉換缺少。
- 最新的 marker TF 比 `tf_max_age` 舊。
- 標靶在 `stable_window` 內不穩定（`stable_translation_mm` / `stable_rotation_deg`）。
- 有設定 `detector_status_topic` 時，同一張影像的偵測狀態缺少，或 marker 數 / 重投影 RMS 不符 `detector_min_markers` / `detector_max_rms_px`。這些數字會隨樣本一起記錄。

**求解。** 使用 `cv2.calibrateHandEye`，`solver_method` 可選 `park`（預設）、`horaud`、`andreff`，OpenCV ≥ 4.7 另可選 `daniilidis`。`tsai`（所有版本）與 `daniilidis`（OpenCV < 4.7）因不可靠而被拒絕（實驗時可用 `calibration_cli --recompute ... --allow-unreliable` 解除）。
- Park 是閉式最小平方解，一次使用所有動作。
- 以合成資料量測（20 筆樣本，0.5 mm / 0.1° 雜訊）：在預設取樣範圍（±15/±15/±20°）下，OpenCV 4.5.4 與 4.11 的每種方法都成功。在 4.5.4 上，樣本對旋轉變大時 Tsai 與 Daniilidis 會失敗（約 130° 時約 30 % / 15 %，約 156° 時 70 % / 55 %）；在 4.11 上，旋轉很小時（最多 10°）Tsai 有 89 % 會得到錯誤結果，而這些資料仍通過多樣性檢查。Andreff 從未失敗，但 eye-on-base 的精度約差 40 %。失敗的求解會以「不佳」判定或錯誤呈現。4.5.4 與 4.11 之間的版本未量測。

**品質指標：**
- **殘差**：應為常數的轉換在每個樣本的殘差（mm / °），含 RMS 與最大值。eye-on-base 為板在 effector 中，eye-in-hand 為板在 base 中。
- **leave-one-out 分散**：結果的 leave-one-out 分散程度。
- **離群**：殘差大於中位數的 3 倍，且大於 2 mm / 0.3°。
- **旋轉多樣性**：對所有樣本對之間的相對旋轉向量 w 求 S = mean(w wᵀ)，第二奇異值的平方根就是「第二軸 RMS 旋轉」。
  - 小於 3° 視為退化（例如只繞單一軸旋轉），直接拒絕求解。
  - 小於 6° 會發出警告。
  - 樣本少於 8 筆時，會另外警告 leave-one-out 分散的參考價值有限。

**判定**（門檻為 `quality_good_mm/deg`、`quality_marginal_mm/deg`，預設 1.0 mm / 0.2° 與 3.0 mm / 0.5°）：
- 取殘差 RMS 與 leave-one-out 最大值中較差者，平移與旋轉分開判斷。
- **良好**：在「良好」門檻內，沒有離群樣本，旋轉多樣性不是勉強，至少 8 筆樣本，且每個 leave-one-out 子集都算得出來。否則判定最多為 **勉強**，並顯示原因。
- **勉強**：在「勉強」門檻內。
- **不佳**：其他情況。

> 殘差與 leave-one-out 反映的是**一致性，不是絕對誤差**，而且會低估誤差。在模擬中（eye-on-base，12 筆樣本），leave-one-out 最大值為 0.79 mm，實際誤差卻是 2.3 mm。要提高精度，請增加樣本數與旋轉多樣性，不要只看殘差小不小。

**結果檔。** 結果 YAML 包含：
- frames、setup、method，
- 建立時間，
- 每一筆樣本，
- 殘差、leave-one-out、多樣性與警告。

可以用 `calibration_cli --recompute` 在不連 ROS 的情況下重新計算。

## 偵測器

偵測器可以作為 `fiducial_detector` 節點執行，也可以用 `tf_source: builtin` 在 GUI / CLI 程序內執行。profile 的 `detection.target` 必須寫出該標靶型式需要的所有鍵（與 `generate_board` 相同的檢查），搭配 `tf_source: builtin` 的 profile 也必須有這一段，否則載入失敗。

- **實作**：只使用 OpenCV 的 `aruco` 模組。啟動時判斷 OpenCV 版本，自動選用舊版 API（≤ 4.6）或 4.7+ API。標靶幾何由本套件自行定義，不依賴 OpenCV 各版本不同的 board layout，所以列印、偵測與 pose 計算一定一致。
- **支援的標靶**：
  - 單一 ArUco，
  - 單一 AprilTag（`DICT_APRILTAG_*`），
  - ArUco / AprilTag 格狀板（`grid`，類似 AprilGrid），
  - ChArUco。
- **精度處理**：
  - 次像素角點細化；
  - 板上所有角點一次 PnP，再做 Levenberg-Marquardt 精修；
  - ChArUco 只用細化後的棋盤角點計算 pose，marker 只用來辨識；
  - 單一 marker 以 IPPE_SQUARE 求出兩個解。若另一個解的重投影誤差在 `ambiguity_min_px`（預設 1 px）以內，或兩者比值小於 `min_ambiguity_ratio`（預設 2），視為無法分辨並拒絕；
  - marker 數不足、重投影 RMS 超過上限，或 pose 在相機後方，都會拒絕，不發布 TF。
- **標靶座標系**：原點在標靶中心，x 向右，y 向上（以列印方向為準），z 朝向相機。
- **影像編碼**：`bgr8`、`rgb8`、`bgra8`、`rgba8`、`mono8` / `8UC1`、`mono16` / `16UC1`，不需要 cv_bridge。
- **輸出**：
  - TF `camera_frame → marker_frame`，時間戳為影像時間，
  - `~/debug_image`，
  - `~/status`（DiagnosticArray：detected、markers、points、reprojection_rms_px、ambiguity_ratio、reason、camera_frame、marker_frame）。
- **launch 引數**：
  - `image_topic`、`camera_info_topic`，
  - `camera_frame`（空白：使用影像 header 的 frame），
  - `marker_frame`（預設 `calibration_target`），
  - `target_file`（含 `target:` 段落的 YAML，例如 `generate_board` 產生的檔案），
  - `max_rate`（Hz，0 表示每張影像都處理）。

**偵測條件（所有標靶）**
- 兩姿態（鏡像）歧義檢查（`min_ambiguity_ratio`、`ambiguity_min_px`）也套用於板子：近乎正對、太小或太遠的板子會以「姿態有歧義」拒絕；請把板子傾斜 10–25°。以參考幾何量測（2×3、80 mm AprilTag 36h11、間隔 24 mm，2048×1536 相機，fx ≈ 974 px，0.7–1.5 m，傾斜至 25°）：接受的錯誤姿態為 0，接受 92 % 的影格；在小板子（1×2、30 mm）上，此檢查移除了 RMS 條件放行的全部 41 個翻轉姿態。
- 板子至少需偵測到 2 個 marker。
- 狀態鍵 `min_marker_px` 與 `warning`：最小 marker 邊長低於 25 px 時出現警告（低於此值時曾觀察到 10 mm 以上的深度誤差）。
- 以下情況會拒絕影格（`detected=false`，原因寫在狀態中）：K 無效（非有限值、fx/fy ≤ 0）、畸變係數長度不符模型、影像尺寸與 camera_info 的寬高不同、camera_info 寬高為 0、或設定了 binning/ROI。絕不發布非有限值的 TF。
- 標靶檔（`target_file`、`generate_board --target`）可以是 profile（v2 `detection.target`、v1 `target`）、`generate_board` 寫出的 `*_target.yaml`，或單純的標靶對應表。未知鍵與缺少必要鍵都會報錯。必要鍵：`type`、`dictionary`、`marker_size`，另加 `marker_id`（aruco/apriltag）、`rows`/`cols`/`separation`（grid）或 `rows`/`cols`/`square_size`（charuco）。
- `fiducial_detector` 的參數為唯讀，修改後需重新啟動節點。

## Profile

Profile（設定檔）是記錄機器人、相機與標靶設定的 YAML 檔。第 2 版分成三段，對應三個設定視窗。第 1 版（單一 `parameters:` 段落）仍可讀取。

- `detection:`：相機、標靶、TF 來源、偵測與取樣條件。標靶定義放在 `target:`。
- `control:`：MoveIt 連線與運動限制。進階取樣設定放在 `sampling:`。
- `general:`：setup、求解方法、判定門檻與語言。

參數放錯段落會報錯。**`execute_motion` 絕不能寫在 profile 裡。**

```yaml
format: auto_handeye_calibration/profile
version: 2
detection:
  tf_source: builtin                   # 在 GUI / CLI 程序內執行偵測器
  image_topic: /camera/image_raw
  camera_info_topic: /camera/camera_info
  tracking_base_frame: camera_color_optical_frame   # = 影像 header 的 frame_id
  tracking_marker_frame: calibration_target
  detector_min_markers: 4
  target:
    type: grid
    dictionary: DICT_APRILTAG_36h11
    rows: 4
    cols: 6
    marker_size: 0.04                  # 實際量測的 marker 邊長 [m]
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
  language: zh_TW
```

Profile 可以在 GUI 的「一般設定」載入與儲存，也可以用 `profile:=`（launch）或 `--profile`（CLI）指定。`config/example_profile_fanuc_crx30ia.yaml` 是 FANUC CRX-30iA 搭配 `fanuc_moveit_config` 的完整範例。

## CLI

`calibration_cli` 可以不用 GUI 執行已存的姿態組，或重新計算已存的校正。姿態組 YAML 記錄中心、中心關節組態、所有姿態與取樣設定。

```bash
# 只檢查可達性（不移動）
ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml
# 從目前狀態規劃每個可達姿態（不移動）
ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml --dry-run
# 會移動手臂：執行、取樣、計算並儲存
ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml --execute -o cal.yaml
# 重新計算已存的校正（不需要 ROS）
ros2 run auto_handeye_calibration calibration_cli --recompute cal.yaml --method horaud
```

選項分組如下（見 `--help`）。detection、control、general 組的選項會覆蓋 profile 的設定。
- **run**：`--profile`、`--poses`、`--dry-run`、`--execute`、`--recompute`、`-o/--output`。
- **detection**：`--tf-source`、`--image-topic`、`--camera-info-topic`、`--camera-frame`、`--marker-frame`。
- **control**：`--group`、`--base-frame`、`--tool-frame`、`--sample-mode`、`--velocity-scaling`。
- **general**：`--setup`、`--method`、`--lang en|zh_TW`（輸出語言，預設 `en`）。

使用 `--execute` 之前，手臂必須已經位於姿態組的中心關節組態。

## 校正板產生器

```bash
ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \
     --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board
ros2 run auto_handeye_calibration generate_board --target my_robot.yaml -o board   # 使用 profile 中的標靶
```

- **輸出檔案**：
  - `board.png`，含 DPI 資訊（`--dpi`，預設 600），
  - `board.pdf`，標靶加邊界，1:1 實際尺寸，
  - `board_target.yaml`。
- **標靶類型**：`aruco`、`apriltag`、`grid`、`charuco`。ChArUco 另需 `--square-size`，單一 marker 用 `--marker-id`。
- **請以 100%（「實際大小」）列印，並量測印出的 marker 邊長。** 設定中的 `marker_size` 必須是量測值。

## 靜態 TF 發布

```bash
ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=handeye_calibration.yaml
```

把已存的結果發布成靜態 TF：eye-on-base 為 `base → camera`，eye-in-hand 為 `effector → camera`。

校正結果是 parent → 相機光學座標系。若相機驅動已經為相機發布一棵 TF 樹（例如 Azure Kinect 的 `kinect_N_camera_base -> … -> kinect_N_rgb_camera_link`），請設定 `camera_root_frame:=kinect_N_camera_base`：發布器會等待 root → optical 最多 `tf_timeout`（10 秒），改為發布 parent → `camera_root_frame`（eye-on-base：base → root；eye-in-hand：effector → root），讓光學座標系只有一個 parent。若該 TF 不存在會報錯結束。驅動的 TF 樹只在啟動時讀取一次。此節點的參數為唯讀，修改後需重新啟動。

## 節點、topic 與參數

| 節點 / 執行檔 | 輸入 | 輸出 |
|---|---|---|
| `calibration_gui`（節點 `auto_handeye_calibration`） | `/joint_states`、TF、`/robot_description(_semantic)`、偵測狀態 | `~/markers`（MarkerArray）、`~/ghost_state`（DisplayRobotState）、`~/ghost_trajectory`、`~/planned_path`（DisplayTrajectory），都是 transient local；呼叫 `/compute_ik`、`/move_action`、`/execute_trajectory`；停止時送 `/trajectory_execution_event` |
| `calibration_cli` | 同 GUI | 標準輸出、校正結果 YAML |
| `fiducial_detector` | `image_topic`、`camera_info_topic` | TF `camera → marker_frame`、`~/debug_image`、`~/status` |
| `calibration_publisher` | `calibration_file` | 靜態 TF |
| `generate_board` | 標靶定義 | PNG、PDF、`*_target.yaml` |

GUI / CLI 的主要參數（全部唯讀，完整清單見 `ros_interface.DEFAULT_PARAMS`）：

| 參數 | 預設 | 說明 |
|---|---|---|
| `move_group_name`、`base_frame`、`tool_frame` | `manipulator`、`base_link`、`flange` | 規劃 group、姿態參考座標系、IK link |
| `joint_names` | 空 | 由 SRDF 的 group 定義（chain、joint、link、subgroup）加上 URDF 推導；無法推導時，以一次 plan-only 請求向 MoveIt 取得 |
| `ik_service`、`move_group_action`、`execute_action`、`execution_event_topic`、`joint_states_topic` | 標準名稱 | |
| `velocity_scaling` / `acceleration_scaling`（上限 `max_*`） | 0.1（上限 0.5） | |
| `settle_time` | 1.0 s | 到位後的等待時間 |
| `joint_jump_threshold_deg` / `_m` | 90° / 0.2 m | 相對於中心組態，revolute / prismatic |
| `joint_state_max_age`、`plan_max_age`、`start_tolerance`、`goal_check_tolerance`、`stop_ack_timeout` | 0.5 s、60 s、0.01 rad、0.01 rad、3 s | 安全檢查 |
| `start_tolerance_m`、`goal_check_tolerance_m` | 0.001 m | 線性（prismatic）關節的對應值 |
| `path_excursion_deg` / `_m`、`path_step_max_deg` / `_m`、`max_move_deg` / `_m` | 10° / 0.02 m、30° / 0.05 m、90° / 0.2 m | 規劃路徑檢查 |
| `sample_mode` | `builtin` | `builtin` / `none` / `easy_handeye2`（`handeye_namespace`）/ `trigger`（`trigger_service`，std_srvs/Trigger） |
| `setup` | `eye_on_base` | `eye_on_base` / `eye_in_hand` |
| `robot_base_frame`、`robot_effector_frame` | 空（= `base_frame`、`tool_frame`） | 內建求解 |
| `tracking_base_frame`、`tracking_marker_frame` | 空 | 相機座標系、標靶座標系 |
| `tf_max_age`、`stable_window`、`stable_translation_mm`、`stable_rotation_deg` | 0.5 s、1.0 s、0.5 mm、0.1° | 取樣條件 |
| `joint_limits_override`、`joint_weights`、`ik_extra_seeds` | 空、空、2 | 使用者關節範圍、加權 IK 偏好（見上文） |
| `sample_retries` | 2 | 因暫時性原因（標靶 TF 太少 / 過舊 / 不穩定、缺少偵測狀態）被拒絕的樣本，會在新的時間窗內重新量測；條件本身不變 |
| `detector_status_topic`、`detector_min_markers`、`detector_max_rms_px` | 空、1、1.0 px | 偵測品質條件 |
| `solver_method` | `park` | |
| `tf_source` | `external` | `builtin` 時在程序內執行偵測器 |
| `image_topic`、`camera_info_topic`、`detector_max_rate`、`preview_image_topic` | `/camera/image_raw`、`/camera/camera_info`、5 Hz、空 | 相機輸入；預覽 topic 空白時使用內建偵測器的除錯影像 |
| `target_*` | grid、`DICT_APRILTAG_36h11`、4×6、0.04 m、0.01 m | 標靶定義（profile 的 `detection.target`） |
| `quality_good_mm/deg`、`quality_marginal_mm/deg` | 1.0 / 0.2、3.0 / 0.5 | 判定門檻 |
| `language` | 空（系統語系） | `en` / `zh_TW`；也可以在 GUI 頂端列切換 |
| `execute_motion` | **false** | 只能在命令列設定 |

## RViz

以 `rviz:=true` 啟動時會開啟 RViz，使用 `rviz/auto_handeye_calibration.rviz`，Fixed Frame 跟著 `base_frame`。若要改用自己的 RViz 設定，請加入以下 display：

- `MarkerArray`：`/auto_handeye_calibration/markers`
- `moveit_rviz_plugin/RobotState`：`/auto_handeye_calibration/ghost_state`
- `moveit_rviz_plugin/Trajectory`：`/auto_handeye_calibration/ghost_trajectory`（勾選 *Show Trail*）
- `moveit_rviz_plugin/Trajectory`：`/auto_handeye_calibration/planned_path`

## 限制

- 實機使用經驗僅限一套設備（見開頭的「狀態」）。
- 碰撞檢查只涵蓋 MoveIt planning scene 中已有的物體。相機、校正板與治具需要自行加入場景。
- 跳過不可達的姿態後，相鄰姿態之間的移動距離可能比排序時估計的長。
- 內建求解的精度取決於 TF 時間同步。相機與機器人 TF 必須使用同一個時鐘。
- 偵測器一律處理最新的影像（較舊的影格會被丟棄），精度優先、速率次之。除錯影像會限制頻率（`debug_max_rate`，2 Hz）並縮小（`debug_max_width`，800 px），預覽不會拖慢偵測。
- MoveIt 2 Humble 的已知行為（mock 測試中出現過一次）：若「停止」剛好在 move_group 驗證一個剛收到的 ExecuteTrajectory goal 時送達，move_group 會記錄「Stopped trajectory execution」，但該 goal 永遠不會結束，執行功能會一直卡住。手臂不會移動。本工具會回報已無法下達停止指令（請以急停 / 教導器確認手臂），之後每個執行請求都會逾時，直到重新啟動 move_group。

## 測試

單元測試是純 Python，不需要 ROS 程序，也不需要顯示器。涵蓋取樣、角度 wrap、求解、偵測、profile、校正板產生器與 GUI 字串目錄。

```bash
source /opt/ros/humble/setup.bash
python3 -m pytest -q test/
```

整合測試只能對 **mock** 手臂執行。請使用獨立的 `ROS_DOMAIN_ID` 並設定 `ROS_LOCALHOST_ONLY=1`，絕不要用在實體機器人上。

```bash
export ROS_DOMAIN_ID=<未使用的 id> ROS_LOCALHOST_ONLY=1
ros2 launch test/integration/crx30ia_mock_moveit.launch.py         # 測試用的 mock MoveIt
python3 test/integration/headless_e2e.py [--execute] [--slow]      # 後端；--execute 會移動 MOCK 手臂
python3 test/integration/builtin_e2e.py [--inprocess-detector]     # 模擬相機 -> 偵測器 -> 求解，與真值比較
QT_QPA_PLATFORM=offscreen python3 test/integration/gui_smoke.py OUT_DIR   # 離屏 GUI 冒煙測試
QT_QPA_PLATFORM=offscreen python3 test/integration/gui_run_e2e.py OUT_DIR # 透過真實元件執行「全部執行」
```

整合測試的內容：
- `headless_e2e.py` 不加 `--execute` 時，所有移動路徑都必須被拒絕；加上 `--execute` 時，會在 mock 上規劃並執行。`--slow` 另外執行較慢的案例：狀態過舊的等待、移動中停止、停止競爭、穩定 / 取樣時停止，以及 server 消失與 stop 無回應逾時。
- `builtin_e2e.py` 執行 eye-on-base 與 eye-in-hand，涵蓋偵測器、求解、`calibration_publisher` 與 CLI。

`test/integration/crx30ia_mock_moveit.launch.py` 是測試用的 mock FANUC CRX-30iA MoveIt，需要 FANUC 的 `fanuc_crx_description` 與 `fanuc_moveit_config`。

## 授權

Apache-2.0，見 `LICENSE` 與 `NOTICE`。
