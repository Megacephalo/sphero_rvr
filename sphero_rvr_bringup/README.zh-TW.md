[English](README.md)

# sphero_rvr_bringup

Sphero RVR 的啟動檔、`ros2_control` 控制器與 `robot_localization` EKF 設定、校正與特性量測工具，以及納入版本控制的驗證報告。

> **狀態：** 啟動檔、控制器與 EKF 設定以及特性量測工具皆已可使用；實機驗證尚待完成。請參閱 [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md)。

## 先決條件

ROS 2 Humble；詳見[儲存庫 README](../README.zh-TW.md#先決條件)。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_bringup
```

## 執行

### 特性量測工具（`rvr_characterise`）

獨立的工具（Python + `pyserial`，**不使用 Sphero SDK**），透過 UART 與 RVR 通訊，將編碼器計數、
機器人時間（`CoreTime`）、韌體里程計（`Locator`）與 IMU 偏航角記錄為 CSV，並可在行駛時記錄。
此工具需要實體機器人；`colcon test` 不會執行其中任何硬體指令。使用前請先停止其他佔用 UART 的驅動程式。

```bash
ros2 run sphero_rvr_bringup rvr_characterise probe                       # 檢查連線
ros2 run sphero_rvr_bringup rvr_characterise record --seconds 10 --csv still.csv
ros2 run sphero_rvr_bringup rvr_characterise out-and-back --speed 0.2 --drive-seconds 2.5 --seconds 6 --csv oab.csv
ros2 run sphero_rvr_bringup rvr_characterise spin --speed 0.1 --drive-seconds 6 --seconds 8 --csv spin.csv
ros2 run sphero_rvr_bringup rvr_characterise timeout-check --seconds 2 --csv timeout.csv
```

全域選項：`--port`（預設 `/dev/ttyTHS1`）、`--baud`、`--nordic`/`--st`/`--source`（定址位元組）、
`--tap FILE`（附加含時間戳記的原始 TX/RX 封包）。每次記錄會輸出 JSON 摘要（樣本數、間隔 p50/p95/max、
CoreTime 配對時間差、錯誤計數）。**`straight`、`out-and-back`、`spin` 與 `timeout-check` 會使機器人移動**，請先清出空間。

校正（不需要機器人；會寫入共用的校正檔）：

```bash
ros2 run sphero_rvr_bringup rvr_characterise calibrate \
  --out-and-back oab1.csv oab2.csv oab3.csv \
  --straight run1.csv:2.00 run2.csv:2.00 \
  --spin spin1.csv:1 spin2.csv:1 spin3.csv:1 \
  --output ~/ros2_ws/src/sphero_rvr/sphero_rvr_description/config/calibration.yaml
```

`--straight` 接上以捲尺量得的距離（公尺），`--spin` 接上以外部參考計數的旋轉圈數；兩者都需要機器人
**放在地面上**。在車體懸空時錄得的旋轉資料會被拒絕（「not on the floor」）。

### 啟動檔

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py                      # 實體機器人 —— 收到 /cmd_vel 時機器人會移動
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock       # 無硬體
ros2 launch sphero_rvr_bringup rvr.launch.py use_ekf:=false       # 僅使用輪式里程計
```

| 參數 | 預設值 | 說明 |
|---|---|---|
| `hardware` | `real` | `real` 或 `mock`（Gazebo / Isaac Sim 會自行啟動 `controller_manager`） |
| `use_ekf` | `true` | 啟動 `robot_localization`；此時由 EKF 發布 `odom → base_link` |
| `prefix` | 空字串 | 座標框架前綴；base 框架為 `<prefix>base_link` |
| `port` | `/dev/ttyTHS1` | 序列埠裝置 |
| `params_file` | `config/controllers.yaml` | 控制器參數 |
| `ekf_file` | `config/ekf.yaml` | EKF 參數 |
| `calibration_file` | `sphero_rvr_description/config/calibration.yaml` | 共用校正檔 |

話題：`/cmd_vel`（`geometry_msgs/Twist`，輸入）、`/odom`（輪式里程計）、`/odometry/filtered`（EKF）、
`/imu/data`、`/joint_states`、`/tf`。`diff_drive_controller` 會在最後一則 `/cmd_vel` 0.5 秒後停止輪子；
韌體則在最後一道序列指令 250 ms 後停止馬達。

## 執行測試

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_bringup && colcon test-result --verbose
```

## 結構

```
config/            controllers.yaml、ekf.yaml
python/rvr_bringup 啟動輔助函式（合併校正值）
launch/            啟動檔
tools/             rvr_characterise Python 套件（需手動執行，需要機器人）
scripts/           ros2 run 進入點
test/characterise/ 工具的 pytest 測試
test/bringup/      設定檔測試；test_rvr_mock_launch.py 以 hardware:=mock 執行完整堆疊
test/              啟動檔與工具測試
doc/validation/    驗證報告
```

## 授權

MIT 授權，詳見 [LICENSE](../LICENSE)。
