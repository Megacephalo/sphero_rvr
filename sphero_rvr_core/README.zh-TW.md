[English](README.md)

# sphero_rvr_core

不依賴 ROS 的 C++17 函式庫，實作 Sphero API v2 通訊協定、POSIX 序列傳輸層，以及 RVR 用戶端（驅動、感測資料串流、通知）。由於不依賴任何 ROS 執行期套件，日後可擴充為完整的 Sphero RVR SDK C++ 移植版本。

> **狀態：** 通訊協定、序列傳輸層與 RVR 用戶端已實作並通過單元測試。請參閱 [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md)。

## 先決條件

ROS 2 Humble；詳見[儲存庫 README](../README.zh-TW.md#先決條件)。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_core
```

## 執行

這是函式庫而非執行檔。典型用法：

```cpp
sphero_rvr_core::PosixSerialTransport transport({"/dev/ttyTHS1", 115200});
sphero_rvr_core::SteadyClock clock;
sphero_rvr_core::RvrClient rvr(transport, clock);
if (rvr.connect().ok()) {            // 喚醒、設定指令逾時、開始串流
  rvr.drive_tank_si(0.1F, 0.1F);     // 每側履帶 m/s —— 機器人會移動
  auto snap = rvr.snapshot();        // 最新的編碼器計數、IMU、故障狀態
}
```

### 硬體迴路冒煙測試

```bash
ros2 run sphero_rvr_core rvr_hil_smoke            # 連線、串流 5 秒並回報 —— 不會移動
ros2 run sphero_rvr_core rvr_hil_smoke --drive    # 另外以 0.1 m/s 行駛 1 秒 —— 機器人會移動
```

## 執行測試

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_core && colcon test-result --verbose
```

## 結構

```
include/sphero_rvr_core/   公開標頭檔
src/                        實作
test/                       GoogleTest 單元測試
test/fixtures/              從官方 SDK 擷取的序列封包基準資料
```

## 授權

MIT 授權，詳見 [LICENSE](../LICENSE)。
