[English](README.md)

# sphero_rvr_hardware

`ros2_control` 的 `SystemInterface` 外掛（`sphero_rvr_hardware/RvrSystemHardware`），透過 `sphero_rvr_core` 驅動 RVR 履帶，並回報由編碼器計數換算的輪子位置與速度，以及 IMU 狀態。

> **狀態：** 目前僅有骨架。請參閱 [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md)。

## 先決條件

ROS 2 Humble；詳見[儲存庫 README](../README.zh-TW.md#先決條件)。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_hardware
```

## 執行

尚未提供。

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

GNU 通用公眾授權條款第 3 版（GPLv3），詳見 [LICENSE](../LICENSE)。
