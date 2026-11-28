[English](README.md)

# sphero_rvr_core

不依賴 ROS 的 C++17 函式庫，實作 Sphero API v2 通訊協定、POSIX 序列傳輸層，以及 RVR 用戶端（驅動、感測資料串流、通知）。由於不依賴任何 ROS 執行期套件，日後可擴充為完整的 Sphero RVR SDK C++ 移植版本。

> **狀態：** 目前僅有骨架。請參閱 [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md)。

## 先決條件

ROS 2 Humble；詳見[儲存庫 README](../README.zh-TW.md#先決條件)。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_core
```

## 執行

尚未提供。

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

GNU 通用公眾授權條款第 3 版（GPLv3），詳見 [LICENSE](../LICENSE)。
