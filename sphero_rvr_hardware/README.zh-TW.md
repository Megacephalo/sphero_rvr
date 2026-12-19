[English](README.md)

# sphero_rvr_hardware

`ros2_control` 的 `SystemInterface` 外掛（`sphero_rvr_hardware/RvrSystemHardware`），透過 `sphero_rvr_core` 驅動 RVR 履帶，並回報由編碼器計數換算的輪子位置與速度，以及 IMU 狀態。

> **狀態：** 已實作並通過單元測試；實機驗證尚待完成。請參閱 [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md)。

## 先決條件

ROS 2 Humble；詳見[儲存庫 README](../README.zh-TW.md#先決條件)。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_hardware
```

## 執行

此外掛由 `controller_manager` 依機器人描述中的 `<ros2_control>` 區塊載入（請見
`sphero_rvr_description`，`hardware:=real`）。硬體參數：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `ticks_per_revolution` | —（必填） | 每圈輪子的編碼器計數（於 `wheel_radius` 0.033 時實測為 1610.6） |
| `wheel_radius` | —（必填） | 公尺；只有與 `ticks_per_revolution` 的比值有意義 |
| `port` | `/dev/ttyTHS1` | 序列埠裝置 |
| `baud_rate` | `115200` | |
| `stream_period_ms` | `33` | 請求值；韌體實際約每 40.8 ms 傳送一次 |
| `command_timeout_ms` | `250` | 指令中斷時韌體會自動停止馬達 |
| `max_wheel_speed` | `1.5` | m/s 上限 |
| `stale_data_timeout_ms` | `200` | 編碼器資料超過此時間未更新，或連線後超過此時間仍未收到第一筆資料時，`read()` 失敗 |
| `io_thread_priority` | `0` | 序列 I/O 執行緒的 SCHED_FIFO 優先權（1–99）；機器人描述對實機設定為 60。需要 `rtprio` 限制允許；若被拒絕，會記錄警告並改用一般排程 |
| `front_reversed` | `false` | 機器人的前方是 RVR 本身的後方時（例如相機朝向那一側）設為 `true`：左右履帶互換並反向（指令與編碼器皆同），IMU 軸旋轉 180° |
| `imu_yaw_offset` | `-1.5708` | 弧度，RVR IMU 軸（x 向右、y 向前）轉換到 base 座標系的旋轉角 |

兩個關節都需要 `<param name="side">left|right</param>`、`velocity` 指令介面，以及
`position`/`velocity` 狀態介面。可選的 `<sensor>` 會輸出 `orientation.{x,y,z,w}`、
`angular_velocity.{x,y,z}`（rad/s）與 `linear_acceleration.{x,y,z}`（m/s²）。馬達故障、序列埠錯誤或
編碼器資料過期時，`read()` 會回傳 `ERROR`。

**外掛啟用且控制器下達速度指令時，機器人會移動。**

## 執行測試

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_hardware && colcon test-result --verbose
```

## 結構

```
include/sphero_rvr_hardware/   公開標頭檔
src/                            外掛實作
test/                           使用假 RVR 用戶端的單元測試
```

## 授權

MIT 授權，詳見 [LICENSE](../LICENSE)。
