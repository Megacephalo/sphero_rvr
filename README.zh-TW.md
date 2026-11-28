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
git clone https://github.com/Megacephalo/sphero_rvr.git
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

## 授權

| 套件 | 授權 |
|---|---|
| `sphero_rvr_core`、`sphero_rvr_hardware`、`sphero_rvr_bringup` | MIT，詳見 [LICENSE](LICENSE) |
| `sphero_rvr_description` | GPLv3，詳見 [sphero_rvr_description/LICENSE](sphero_rvr_description/LICENSE) |

採用 MIT 是為了與 Sphero 唯一的開源 RVR SDK
[sphero-sdk-microbit-makecode](https://github.com/sphero-inc/sphero-sdk-microbit-makecode) 一致；
Sphero 其他的 RVR SDK 皆採用無法沿用的專有授權協議。模型衍生自以 GPLv3 授權的模型（見下方），因此採用 GPLv3。

本專案為獨立專案，與 Sphero, Inc. 無任何關係，亦未獲其背書。「Sphero」與「RVR」僅用於說明相容性。
本儲存庫不包含專有的 Sphero SDK，也未複製任何 SDK 原始碼；選用的特性量測工具會使用您本機自行安裝的 SDK。

## 致謝

通訊協定為獨立實作，參考官方
[Sphero RVR SDK](https://github.com/sphero-inc/sphero-sdk-raspberrypi-python) 的可觀察行為。
機器人模型源自 [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr)。
