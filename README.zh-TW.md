[English](README.md)

# sphero_rvr

Sphero RVR / RVR+ 履帶機器人的 ROS 2 軟體堆疊：以 C++ 撰寫的 `ros2_control` 驅動程式，
負責控制左右履帶，並從 RVR 的編碼器計數回傳高精度的輪式里程計；另含機器人模型與啟動設定。

> **狀態：** 規格待審核；各套件目前僅有骨架。實作將依照 OpenSpec 變更
> [`add-ros2-control-rvr-driver`](openspec/changes/add-ros2-control-rvr-driver/)，
> 以測試驅動開發（TDD）方式進行。

## 先決條件

- Ubuntu 22.04 與 ROS 2 Humble（`ros-humble-desktop` 或 `ros-humble-ros-base`）
- `ros2_control`、`ros2_controllers`、`robot_localization`、`xacro`
  ```bash
  sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers \
                   ros-humble-robot-localization ros-humble-xacro
  ```
- 實機使用時：Jetson Orin（或其他 Linux 主機）透過 UART 連接 RVR
  （預設 `/dev/ttyTHS1`，115200 baud），且使用者需加入 `dialout` 群組
- 編輯規格時：[OpenSpec](https://github.com/Fission-AI/OpenSpec) CLI（`openspec`）

## 安裝

```bash
cd ~/ros2_ws/src
git clone <本儲存庫> sphero_rvr
cd ~/ros2_ws
rosdep install --from-paths src/sphero_rvr --ignore-src -y
colcon build --packages-up-to sphero_rvr_bringup
source install/setup.bash
```

## 執行

尚未提供。實作完成後（任務 8.x）：

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=real   # 實體機器人
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock   # 無硬體
```

## 執行測試

```bash
cd ~/ros2_ws
colcon build --packages-up-to sphero_rvr_bringup
colcon test --packages-select sphero_rvr_core sphero_rvr_hardware sphero_rvr_bringup sphero_rvr_description
colcon test-result --verbose
```

單元測試不需要硬體。需要實體機器人的測試須手動啟用，`colcon test` 永遠不會執行它們。

## 專案結構

```
sphero_rvr/
├── openspec/                  規格與變更提案（規格驅動工作流程）
├── sphero_rvr_core/           不依賴 ROS 的 C++ 函式庫：通訊協定、序列傳輸、RVR 用戶端
├── sphero_rvr_hardware/       ros2_control SystemInterface 外掛
├── sphero_rvr_bringup/        控制器、EKF、啟動檔、校正工具、驗證報告
└── sphero_rvr_description/    URDF/xacro 模型與網格檔
```

## 開發流程

1. 所有變更先以 OpenSpec 變更的形式放在 `openspec/changes/` 下提出並審查
   （`openspec list`、`openspec show <change>`、`openspec validate --all --strict`）。
2. 每個任務依 RED → GREEN → REFACTOR 實作，每個任務一個聚焦的 commit。
3. 完成的變更以 `openspec archive <change>` 歸檔。

## 致謝

通訊協定的實作以官方
[Sphero RVR SDK](https://github.com/sphero-inc/sphero-sdk-raspberrypi-python) 的行為為準。
機器人模型源自 [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr)。
