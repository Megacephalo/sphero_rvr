[English](README.md)

# sphero_rvr_bringup

Sphero RVR 的啟動檔、`ros2_control` 控制器與 `robot_localization` EKF 設定、校正與特性量測工具，以及納入版本控制的驗證報告。

> **狀態：** 目前僅有骨架。請參閱 [`add-ros2-control-rvr-driver`](../openspec/changes/add-ros2-control-rvr-driver/tasks.md)。

## 先決條件

ROS 2 Humble；詳見[儲存庫 README](../README.zh-TW.md#先決條件)。

## 安裝

```bash
cd ~/ros2_ws && colcon build --packages-up-to sphero_rvr_bringup
```

## 執行

尚未提供。

## 執行測試

```bash
cd ~/ros2_ws
colcon test --packages-select sphero_rvr_bringup && colcon test-result --verbose
```

## 結構

```
config/            控制器、EKF 與校正參數
launch/            啟動檔
tools/             特性量測與校正腳本（需手動執行，需要機器人）
test/              啟動檔與工具測試
doc/validation/    驗證報告
```

## 授權

GNU 通用公眾授權條款第 3 版（GPLv3），詳見 [LICENSE](../LICENSE)。
