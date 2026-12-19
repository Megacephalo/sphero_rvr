[English](README.md)

# sphero_rvr

Sphero RVR / RVR+ 履帶機器人的 ROS 2 軟體堆疊：以 C++ 撰寫的 `ros2_control` 驅動程式，
負責控制左右履帶，並從 RVR 的編碼器計數回傳高精度的輪式里程計；另含機器人模型與啟動設定。

> **狀態：** 已實作並通過測試（225 項自動化測試，於 Jetson Orin 上同樣通過）；已在實機上完成台架特性量測。
> 里程計精度的地面驗證尚待進行。進度記錄於 OpenSpec 變更
> [`add-ros2-control-rvr-driver`](openspec/changes/add-ros2-control-rvr-driver/)。

## 先決條件

- Ubuntu 22.04 與 ROS 2 Humble（`ros-humble-desktop` 或 `ros-humble-ros-base`），
  x86_64（開發用筆電）與 ARM64（Jetson Orin）皆可直接原生建置
- 其餘相依套件（`ros2_control`、`ros2_controllers`、`robot_localization`、`xacro`、
  `pyserial`、測試工具等）都已宣告在各 `package.xml` 中，由 `rosdep` 自動安裝
  （見[安裝](#安裝)）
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

啟動檔也會啟動 ZED 2i，此時機器人模型也會包含相機。兩者都需要 `zed-ros2-wrapper` 裡的 `zed_wrapper`、
ZED SDK 與 CUDA；沒有這些時請加上 `use_camera:=false`。rosdep 無法安裝這個套件，請在執行 `rosdep install` 前先匯入：

```bash
cd ~/ros2_ws && vcs import src < src/sphero_rvr/sphero_rvr.repos   # 需要 python3-vcstool
```

模擬後端（`hardware:=gazebo`、`hardware:=isaac`）目前只是預留位置，待日後整合 Gazebo／Isaac Sim；
因此刻意不把它們的外掛宣告為相依套件。

## 執行

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py                  # 實體機器人與 ZED 2i —— 收到 /cmd_vel 會移動
ros2 launch sphero_rvr_bringup rvr.launch.py use_camera:=false                  # 不啟動相機
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock use_camera:=false   # 無硬體
ros2 launch sphero_rvr_description display.launch.py          # 在 RViz 中顯示模型
```

可從另一台電腦以 [`sphero_rvr_teleop`](sphero_rvr_teleop/README.zh-TW.md) 的終端機程式操控，
或使用任何發布 `geometry_msgs/TwistStamped` 至 `/cmd_vel` 的程式：

```bash
ros2 run sphero_rvr_teleop teleop
# 或使用通用的鍵盤節點
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_link
```

一般的 `Twist` 會被忽略。輸出：`/odom`（輪式里程計）、
`/odometry/filtered`（EKF）、`/imu/data`、`/joint_states`、`/tf`。各套件的 README 列出所有參數。架構、通訊協定、類別圖與循序圖見
[技術文件](docs/README.md)。

## 部署到 Jetson Orin

1. UART：RVR 接在 `/dev/ttyTHS1`（115200 8N1）。請確認沒有序列主控台佔用該埠
   （`systemctl status nvgetty`），且使用者已加入 `dialout` 群組
   （`sudo usermod -aG dialout $USER`，然後重新登入）。
2. 取得程式碼並建置：
   ```bash
   cd ~/ros2_ws/src && git clone git@github.com:Megacephalo/sphero_rvr.git
   cd ~/ros2_ws && rosdep install --from-paths src/sphero_rvr --ignore-src -y
   colcon build --packages-up-to sphero_rvr_bringup && source install/setup.bash
   ```
3. 在不移動機器人的情況下檢查連線：
   `ros2 run sphero_rvr_core rvr_hil_smoke`（應輸出 `PASS`）。
4. 啟動：`ros2 launch sphero_rvr_bringup rvr.launch.py`。
5. 即時優先權（建議）：在 `/etc/security/limits.d/` 中允許使用者 `rtprio 99`，然後重新登入；
   控制迴圈即以 `SCHED_FIFO` 50 執行，序列 I/O 執行緒以 `SCHED_FIFO` 60 執行。
6. 與開發用筆電同步時間（chrony；即使沒有網路，筆電也會為機器人網路提供時間）：
   ```bash
   sudo sphero_rvr_bringup/scripts/setup_chrony.sh server 10.42.50.0/24   # 在筆電上
   sudo sphero_rvr_bringup/scripts/setup_chrony.sh client 10.42.50.1      # 在機器人上
   chronyc tracking                                                       # 在機器人上
   ```

UART 同時只能由一個程式使用：請先停止舊的 `sphero_rvr_ros2` 節點（或任何 `rvr_characterise`）。

## 從 `sphero_rvr_ros2` 遷移

| 舊版 | 取代方式 |
|---|---|
| `ros2 run sphero_rvr_ros2 rvrp_node` | `ros2 launch sphero_rvr_bringup rvr.launch.py` |
| 話題 `sphero/odom/unfiltered` | `/odom`（輪式里程計）或 `/odometry/filtered`（EKF） |
| 話題 `sphero/imu` | `/imu/data` |
| 參數 `port ID` | 啟動參數 `port`／硬體參數 `port` |
| 參數 `cmd_vel topic` | `/cmd_vel`，型別改為 `TwistStamped`（需要時於啟動時重新映射） |
| 座標框架 `Sphero_RVR+_*` | `base_link`、`imu_link`、`left_wheel_link` 等 |

## 執行測試

```bash
cd ~/ros2_ws
colcon build --packages-up-to sphero_rvr_bringup sphero_rvr_teleop
colcon test --packages-select sphero_rvr_core sphero_rvr_hardware sphero_rvr_bringup \
  sphero_rvr_description sphero_rvr_teleop
colcon test-result --verbose
```

單元測試不需要硬體；`sphero_rvr_bringup` 也會以 mock 後端執行完整堆疊。需要實體機器人的測試
（`rvr_hil_smoke`、`rvr_characterise`）須手動啟用，`colcon test` 永遠不會執行它們。

## 專案結構

```
sphero_rvr/
├── docs/                      技術文件（繁體中文）：架構、通訊協定、各種圖表
├── sphero_rvr.repos           選用的原始碼相依套件，供 vcs import 使用（zed-ros2-wrapper）
├── openspec/                  規格與變更提案（規格驅動工作流程）
├── sphero_rvr_core/           不依賴 ROS 的 C++ 函式庫：通訊協定、序列傳輸、RVR 用戶端
├── sphero_rvr_hardware/       ros2_control SystemInterface 外掛
├── sphero_rvr_bringup/        控制器、EKF、啟動檔、特性量測／校正工具、報告
├── sphero_rvr_description/    URDF/xacro 模型與網格檔
└── sphero_rvr_teleop/         從另一台電腦操控機器人的終端機程式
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
本儲存庫不包含、也不需要專有的 Sphero SDK，且未複製任何 SDK 原始碼：整個堆疊（包含工具）完全獨立運作。

## 致謝

通訊協定為獨立實作，參考官方
[Sphero RVR SDK](https://github.com/sphero-inc/sphero-sdk-raspberrypi-python) 的可觀察行為。
機器人模型源自 [ROS Sphero RVR](https://git.uibk.ac.at/informatik/stair/ros-sphero-rvr)。
