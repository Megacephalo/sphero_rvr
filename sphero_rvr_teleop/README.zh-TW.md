[English](README.md)

# sphero_rvr_teleop

在終端機中遠端操控 Sphero RVR 的程式，例如從連上機器人 Wi-Fi 網路的筆電操控。程式會在 `/cmd_vel`
發布 `geometry_msgs/TwistStamped`，並顯示能否連到機器人、資料延遲多久，以及機器人實際的移動情形。

## 先決條件

- ROS 2 Humble，且 `RMW_IMPLEMENTATION` 與 `ROS_DOMAIN_ID` 和機器人相同，見
  [中介軟體](../sphero_rvr_bringup/README.zh-TW.md#中介軟體zenoh)
- 時鐘與機器人同步（`sphero_rvr_bringup/scripts/setup_chrony.sh`）
- 機器人上已啟動 `rvr.launch.py`

操控用的電腦不需要安裝驅動程式套件。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-select sphero_rvr_teleop && source install/setup.bash
```

## 執行

**機器人會移動。** 請先把車體架空，或清空周圍地面。

```bash
ros2 run sphero_rvr_teleop teleop
ros2 run sphero_rvr_teleop teleop --ros-args -p linear_speed:=0.1 -p max_linear_speed:=0.3
```

| 按鍵 | 動作 |
|---|---|
| Enter | 啟用操控，或重新鎖定 |
| W / X、上 / 下 | 前進 / 後退 |
| A / D、左 / 右 | 左轉 / 右轉 |
| Q / E、Z / C | 左前 / 右前、左後 / 右後 |
| S、空白鍵 | 停止 |
| `+` / `-` | 加速 / 減速 |
| Esc、Ctrl+C | 停止並離開 |

| 參數 | 預設值 | 說明 |
|---|---|---|
| `linear_speed` | 0.2 | 起始線速度（m/s） |
| `angular_speed` | 1.0 | 起始角速度（rad/s） |
| `max_linear_speed` | 0.5 | `+` 可達的線速度上限（m/s） |
| `max_angular_speed` | 2.0 | `+` 可達的角速度上限（rad/s） |

### 安全機制

- **啟動時鎖定。** 按下 Enter 之前不會送出任何指令。連線狀況不佳時，按 Enter 也無法啟用，
  畫面會顯示原因。
- **按住才會動。** 放開按住的按鍵後，程式會在 0.2 秒內送出停止指令。終端機無法得知按鍵何時放開，
  因此單按一下會讓機器人移動 0.6 秒。如果桌面環境要超過 0.6 秒才開始重複按鍵，起步時會頓一下，
  請在鍵盤設定中縮短這段延遲。
- **自動鎖定。** 沒有機器人訂閱 `/cmd_vel`、超過 0.5 秒沒有收到 `/odom`，或 `/odom` 的延遲超過
  0.3 秒、低於 −0.3 秒（兩邊時鐘不一致）時會鎖定，必須再按一次 Enter 才能繼續。
- **離開時停止。** 鎖定或離開時會持續送出 0.3 秒的零速度，之後不再送出任何指令。
- **連線中斷。** `diff_drive_controller` 會在最後一則指令 0.5 秒後讓機器人停止。

請勿與其他發布 `/cmd_vel` 的程式（例如 Nav2）同時使用，否則機器人會同時執行兩邊的指令。

## 執行測試

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_teleop
colcon test --packages-select sphero_rvr_teleop && colcon test-result --verbose
```

不需要硬體。最後一項測試會在虛擬終端機中執行程式，並操控模擬的機器人。會發布 `/cmd_vel` 的測試
都自行設定 `ROS_DOMAIN_ID`，因此不會移動真正的機器人。使用 Zenoh 時，需要本機的路由器
（`rmw-zenohd`）。

## 專案結構

```
rvr_teleop/keymap.py   按鍵對應的方向與動作
rvr_teleop/speed.py    速度設定與上限
rvr_teleop/drive.py    鎖定、按住才會動、停止指令
rvr_teleop/link.py     與機器人的連線是否安全
rvr_teleop/view.py     畫面文字
rvr_teleop/app.py      主迴圈
rvr_teleop/node.py     ROS：/cmd_vel、/odom、/odometry/filtered
rvr_teleop/screen.py   curses
rvr_teleop/main.py     程式進入點
test/                  單元、ROS 與端對端測試
```

設計說明：[`add-teleop-tui`](../openspec/changes/add-teleop-tui/design.md)。

## 授權

MIT，見 [LICENSE](../LICENSE)。
