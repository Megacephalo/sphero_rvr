[English](README.md)

# sphero_rvr_description

Sphero RVR / RVR+ 履帶機器人的 URDF/xacro 模型與網格檔，以及本專案使用的完整感測平台
（RVR 底盤、外殼、ZED 2i 相機）。

> **狀態：** 已依 OpenSpec 變更
> [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/) 重構：
> 符合 ROS 規範的座標框架、可切換硬體後端的 `<ros2_control>` 區塊、共用的校正檔、正確的慣性參數，
> 以及全新的啟動檔。

## 先決條件

- ROS 2 Humble，並安裝 `robot_state_publisher`、`joint_state_publisher`、`xacro`、`rviz2`
- 僅 `whole_model.urdf.xacro` 需要（選用）：同一工作區內的 `zed_wrapper`（來自 `zed-ros2-wrapper`，
  需要 ZED SDK），可用 `vcs import src < src/sphero_rvr/sphero_rvr.repos` 匯入。模型使用它的
  `zed_camera` 巨集，把 `zed2i_camera_link` 掛在 `base_link` 上的 (0.08, 0, 0.142) m；
  缺少時相關測試會自動略過
- 執行時需要所選後端的外掛：`sphero_rvr_hardware`（`real`）或 `ros2_control` 的 mock 元件
  （`mock`）。`gazebo`（`gz_ros2_control`）與 `isaac`（`topic_based_ros2_control`）是預留給日後模擬
  的位置，未宣告為相依套件；若要使用請自行安裝對應外掛

## 安裝

```bash
cd ~/ros2_ws
rosdep install --from-paths src/sphero_rvr/sphero_rvr_description --ignore-src -y
colcon build --packages-select sphero_rvr_description
source install/setup.bash
```

## 執行

```bash
ros2 launch sphero_rvr_description display.launch.py                  # 在 RViz 中顯示 RVR 底盤
ros2 launch sphero_rvr_description display.launch.py model:=platform  # RVR + 外殼 + ZED 2i
```

| `display.launch.py` 參數 | 預設值 | 說明 |
|---|---|---|
| `model` | `base` | `base`（僅 RVR）或 `platform`（`whole_model.urdf.xacro`） |
| `hardware` | `mock` | 寫入描述檔的後端 |
| `prefix` | 空字串 | 座標框架／關節名稱前綴 |
| `rviz` | `true` | 是否啟動 RViz |
| `rviz_config` | `rviz/display.rviz` | RViz 設定檔 |

### 模型參數（`sphero_rvr.urdf.xacro`）

| 參數 | 預設值 | 說明 |
|---|---|---|
| `hardware` | `real` | `real` → `sphero_rvr_hardware/RvrSystemHardware`、`mock` → `mock_components/GenericSystem`、`gazebo` → `gz_ros2_control/GazeboSimSystem`、`isaac` → `topic_based_ros2_control/TopicBasedSystem`；其他值會報錯 |
| `prefix` | 空字串 | 所有連結與關節的名稱前綴 |
| `calibration_file` | `config/calibration.yaml` | `ticks_per_revolution`、`wheel_radius`、`wheel_separation`、`front_reversed`（RVR 的哪一端是前方，預設 `false`） |
| `ticks_per_revolution`、`wheel_radius` | 取自校正檔 | 覆寫值 |
| `port` | `/dev/ttyTHS1` | 序列埠裝置（`real`） |
| `io_thread_priority` | `60` | 序列 I/O 執行緒的 SCHED_FIFO 優先權（`real`）；0 表示停用 |
| `controllers_file` | 空字串 | 給 `gz_ros2_control` 的控制器參數（`gazebo`） |

座標框架：`base_link`、`imu_link`、`left_wheel_link`、`right_wheel_link`（驅動輪，關節為
`left_wheel_joint`/`right_wheel_joint`）、`rear_left_wheel_link`、`rear_right_wheel_link`
（mimic 關節）、`housing_link`。輪子正向旋轉會使機器人朝 +x 前進。

## 物理參數

質量以 xacro 屬性定義：`sphero_rvr.urdf.xacro` 中的 `base_mass`（0.80 kg）與 `wheel_mass`
（0.05 kg），以及 `housing.urdf.xacro` 中的 `housing_mass`（0.20 kg）。RVR 總質量依 Sphero 公布的
約 1 kg 設定；各部件的分配與外殼質量為估計值，請秤重後更新。慣性張量由碰撞幾何形狀計算得出。
沒有幾何形狀的連結（`imu_link`）是純座標框架，不帶慣性參數。

## 執行測試

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_description
colcon test-result --verbose
```

- `test/test_model_structure.py`：每個後端都能展開並通過 `check_urdf`、未知後端會被拒絕、
  各後端介面一致、校正值正確傳遞、座標框架名稱與前綴、輪軸方向、mimic 關節、Gazebo 隔離、完整平台可解析。
- `test/test_model_inertials.py`：慣性參數有效、總質量約 1 kg、輪子慣性。
- `test/test_display_launch.py`：`display.launch.py` 會發布 `/robot_description`。
- `ament_lint_common`（flake8、pep257、xmllint 等）。

## 專案結構

```
config/calibration.yaml              共用的里程計校正檔
launch/display.launch.py             robot_state_publisher + joint_state_publisher + RViz
meshes/                              STL 網格檔（底盤、輪子、外殼）
model/
  sphero_rvr.urdf.xacro              RVR 底盤、輪子、imu_link
  sphero_rvr.ros2_control.xacro      <ros2_control> 區塊與後端選擇
  sphero_rvr.gazebo.xacro            gz_ros2_control + IMU 感測器（僅 hardware:=gazebo）
  housing.urdf.xacro                 感測器外殼
  whole_model.urdf.xacro             RVR + 外殼 + ZED 2i
  inertials.xacro                    實心長方體／輪子慣性巨集
  materials.urdf                     顏色定義
rviz/display.rviz
test/                                pytest 與啟動檔測試
```

## 授權與致謝

本模型衍生自 [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr)
（因斯布魯克大學）的 `sphero_rvr_description` 套件，該套件以 GPLv3 授權。因此本套件同樣以
GNU 通用公眾授權條款第 3 版（GPLv3）發布，詳見 [LICENSE](LICENSE)。
