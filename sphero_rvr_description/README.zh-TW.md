[English](README.md)

# sphero_rvr_description

Sphero RVR / RVR+ 履帶機器人的 URDF/xacro 模型與網格檔，以及本專案使用的完整感測平台
（RVR 底盤、外殼、ZED 2i 相機）。

> **狀態：** 正依 OpenSpec 變更
> [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/)（任務群組 7）重構：
> 加入可切換硬體後端的 `<ros2_control>` 區塊、符合 ROS 規範的座標框架名稱、正確的慣性參數，
> 以及全新的啟動檔。以下內容描述目前的狀態。

## 先決條件

- ROS 2 Humble，並安裝 `robot_state_publisher`、`joint_state_publisher`、`xacro`、`rviz2`
- 僅 `whole_model.urdf.xacro` 需要：同一工作區內的 `zed2i_ros2_description`；`whole_robot.launch.py` 另外會從 `robot_playground`
  讀取預設的 RViz 設定

## 安裝

```bash
cd ~/ros2_ws
colcon build --packages-select sphero_rvr_description
source install/setup.bash
```

## 執行

```bash
# 僅 RVR 底盤，並開啟 RViz
ros2 launch sphero_rvr_description sphero_rrvr_model.launch.py

# 完整平台（RVR + 外殼 + ZED 2i）；RViz 預設關閉
ros2 launch sphero_rvr_description whole_robot.launch.py enable_rviz2:=true
```

`whole_robot.launch.py` 參數：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `urdf_file` | `model/whole_model.urdf.xacro` | 要展開的 xacro 檔 |
| `rviz_config` | `robot_playground/params/sphero_rvr_view.rviz` | RViz 設定檔 |
| `enable_rviz2` | `false` | 是否啟動 RViz |

## 執行測試

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_description
colcon test-result --verbose
```

`test/test_model_inertials.py` 會檢查 RVR 底盤與外殼模型能通過 `check_urdf` 解析，且每個連結都具備
物理上合理的慣性參數（質量為正、慣性張量有效、RVR 總質量約 1 kg、輪子慣性符合實心圓柱）。已知問題（將於任務群組 7 修正）：完整平台模型目前無法解析
（ZED 2i 是以 `zed2i_camera_link` 而非其根連結 `zed2i_base_link` 接上）；此外，現有啟動檔無法通過 flake8，將於任務群組 7 中整個替換，
並同時加入模型測試（xacro 展開、`check_urdf`、輪軸方向、後端選擇）。

## 物理參數

質量以 xacro 屬性定義：`sphero_rvr.urdf.xacro` 中的 `base_mass`（0.80 kg）與 `wheel_mass`
（0.05 kg），以及 `housing.urdf.xacro` 中的 `housing_mass`（0.20 kg）。RVR 總質量依 Sphero 公布的
約 1 kg 設定；各部件的分配與外殼質量為估計值，請秤重後更新。慣性張量由碰撞幾何形狀計算得出。

## 專案結構

```
launch/
  sphero_rrvr_model.launch.py   在 RViz 中顯示 RVR 底盤
  whole_robot.launch.py         完整平台
  single_robot_test_view.rviz
meshes/                         STL 網格檔（底盤、輪子、外殼）
model/
  sphero_rvr.urdf.xacro         RVR 底盤、輪子、Gazebo Sim 差速驅動外掛
  housing.urdf.xacro            感測器外殼
  whole_model.urdf.xacro        RVR + 外殼 + ZED 2i
  inertials.xacro               實心長方體／輪子慣性巨集
  materials.urdf                顏色定義
test/
  test_model_inertials.py       模型與慣性測試
```

## 授權與致謝

本模型衍生自 [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr)
（因斯布魯克大學）的 `sphero_rvr_description` 套件，該套件以 GPLv3 授權。因此本套件同樣以
GNU 通用公眾授權條款第 3 版（GPLv3）發布，詳見 [LICENSE](LICENSE)。
