# Sphero RVR / RVR+ 技術文件

本文是 `sphero_rvr` 軟體堆疊技術文件的主文章（繁體中文），涵蓋整個 ROS 2 工作區中與 Sphero RVR+ 相關的程式碼與函式庫：C++ 驅動程式（`sphero_rvr_core`、`sphero_rvr_hardware`）、機器人模型與啟動設定（`sphero_rvr_description`、`sphero_rvr_bringup`）、筆電用的操控程式（`sphero_rvr_teleop`）、量測工具 `rvr_characterise`，以及相關套件 `zed-ros2-wrapper`（選用）與 `sphero_rvr_ros2`（舊版，即將退役）。

本文說明整體架構、資料流、安全機制與專案狀態；各元件的細節放在文末「延伸閱讀」列出的四篇補充文章。圖表以 [Mermaid](https://mermaid.js.org/) 撰寫，GitHub 與 VS Code（安裝 Mermaid 擴充套件後）都能直接顯示。

> **文件版本基準：** 2026-12-19，`main` commit `8414a1a`。OpenSpec 變更 `add-ros2-control-rvr-driver` 進度 67/72（剩下的是實地驗證 9.2–9.6），其他變更的進度見「進行中的變更」。

## 系統總覽

### 專案目的

`sphero_rvr` 是 Sphero RVR / RVR+ 履帶機器人的 ROS 2（Humble）軟體堆疊，目標有三個：

1. 以標準 **`ros2_control`** 介面控制機器人：輸入 `/cmd_vel`，輸出 `/odom`、`/joint_states`、`/imu/data`。
2. 以 RVR 串流回傳的**原始編碼器 tick** 計算高精度輪式里程計，不依賴韌體內部那套不透明的 `Locator` 融合估測。
3. 保留一層**不依賴 ROS 的 C++ 核心函式庫**，日後可擴充成完整的 C++（或 Rust）版 Sphero SDK。

整個堆疊不依賴 Sphero 官方 SDK：沒有任何套件、工具或測試 import 它，也沒有複製它的程式碼。官方 SDK 採專有授權，因此協定是依照可觀察的行為與實際擷取的位元組獨立實作的。

### 硬體環境

```mermaid
flowchart LR
    subgraph Host["主機：Jetson Orin 開發套件<br/>Ubuntu 22.04 · ROS 2 Humble"]
        CM["controller_manager<br/>ros2_control_node"]
        UART["/dev/ttyTHS1<br/>115200 8N1"]
    end
    subgraph RVR["Sphero RVR+"]
        NORDIC["Nordic 處理器<br/>target 0x01<br/>電源 / 連線"]
        ST["ST 處理器<br/>target 0x02<br/>驅動 / 運動感測"]
        MOT["左右履帶馬達<br/>+ 磁性編碼器"]
        IMU["IMU<br/>四元數 / 陀螺儀 / 加速度計"]
    end
    LAPTOP["開發筆電<br/>10.42.50.1<br/>chrony 時間伺服器"]

    CM --- UART
    UART <-->|"Sphero API v2 封包"| NORDIC
    UART <--> ST
    ST --- MOT
    ST --- IMU
    LAPTOP <-.->|"Wi-Fi · ROS 2（Zenoh） · NTP"| Host
```

| 項目 | 數值 |
|---|---|
| 驅動方式 | 履帶差速（skid-steer），左右各一個驅動馬達 |
| 串列連線 | UART `/dev/ttyTHS1`，115200 baud，8N1，無流量控制 |
| 處理器 | Nordic（`0x01`）、ST（`0x02`），共用同一條 UART |
| 編碼器 | 帶號 int32 累加計數，前進遞增；7767.7 ticks/m |
| 串流頻率 | 請求 33 ms，實際送達約 40.8 ms（≈ 24.5 Hz） |
| 韌體指令逾時 | 250 ms 內沒收到新指令就自動停車 |

### 套件分層

```mermaid
flowchart TB
    subgraph ROS["ROS 2 層"]
        BRINGUP["sphero_rvr_bringup<br/>launch · 控制器 YAML · EKF · 量測工具"]
        DESC["sphero_rvr_description<br/>URDF/xacro · 網格 · 校正檔 · ros2_control 區塊"]
        HW["sphero_rvr_hardware<br/>RvrSystemHardware 外掛（pluginlib）"]
    end
    subgraph CORE["不依賴 ROS 的 C++17 層"]
        LIB["sphero_rvr_core<br/>協定 · 傳輸 · 請求追蹤 · 串流解碼 · RvrClient"]
    end
    subgraph EXT["外部 ROS 套件"]
        R2C["ros2_control / ros2_controllers<br/>diff_drive_controller 等"]
        RL["robot_localization<br/>ekf_node"]
    end
    ZED["zed_wrapper（zed-ros2-wrapper）<br/>（選用）"]

    BRINGUP --> DESC
    BRINGUP --> R2C
    BRINGUP --> RL
    DESC -->|"hardware:=real 時載入"| HW
    HW --> LIB
    HW --> R2C
    DESC -.->|"whole_model.urdf.xacro"| ZED
```

| 套件 | 語言 | 授權 | 角色 |
|---|---|---|---|
| `sphero_rvr_core` | C++17 | MIT | 協定編解碼、POSIX 序列傳輸、請求／回應配對、串流解碼、背景 I/O 執行緒。**只用 ament_cmake 建置與匯出，沒有 ROS 執行期依賴。** |
| `sphero_rvr_hardware` | C++17 | MIT | `hardware_interface::SystemInterface` 外掛：把 tick 換算成關節位置／速度，把關節速度指令換算成 m/s |
| `sphero_rvr_description` | xacro / Python | GPLv3 | 機器人模型、`ros2_control` 區塊（四種後端）、共用校正檔 `config/calibration.yaml` |
| `sphero_rvr_bringup` | Python / YAML | MIT | `rvr.launch.py`、控制器與 EKF 設定、`rvr_characterise` 量測／校正工具、chrony 與 Zenoh 設定腳本 |
| `sphero_rvr_teleop` | Python | MIT | 在筆電終端機執行的操控程式：按住按鍵才會行駛，啟動時為鎖定狀態；發布 `TwistStamped` 至 `/cmd_vel` |

### 端到端資料流

```mermaid
flowchart LR
    TW["/cmd_vel<br/>geometry_msgs/TwistStamped"] --> DDC["diff_drive_controller"]
    DDC -->|"velocity 指令介面<br/>rad/s"| HWW["RvrSystemHardware::write()"]
    HWW -->|"rad/s × r = m/s"| CL["RvrClient::drive_tank_si()"]
    CL -->|"DID 0x16 CID 0x32<br/>fire-and-forget"| SER["PosixSerialTransport"]
    SER --> RVR(("RVR"))

    RVR -->|"串流通知 DID 0x18 CID 0x3D<br/>≈ 24.5 Hz"| IO["I/O 執行緒<br/>FrameDecoder + Layout"]
    IO -->|"Snapshot（加鎖複製）"| HWR["RvrSystemHardware::read()"]
    HWR -->|"position / velocity<br/>IMU 10 個狀態介面"| DDC
    HWR --> JSB["joint_state_broadcaster"]
    HWR --> ISB["imu_sensor_broadcaster"]
    DDC --> ODOM["/odom"]
    JSB --> JS["/joint_states"]
    ISB --> IMUT["/imu/data"]
    ODOM --> EKF["ekf_node"]
    IMUT --> EKF
    EKF --> FILT["/odometry/filtered<br/>TF odom→base_link"]
```

重點：

- 控制迴圈（`controller_manager`，50 Hz）**永遠不會阻塞在序列 I/O 上**。`read()` 只複製一份快照，`write()` 只送出不等待回應的指令。
- 需要等回應的指令（喚醒、設定串流等）只會在生命週期回呼（`on_configure`）中送出。
- `odom → base_link` 的 TF 只由一個節點發布：啟用 EKF 時由 EKF 發布，否則由 `diff_drive_controller` 發布。

### 主要設計決策摘要

完整內容請見 `openspec/changes/add-ros2-control-rvr-driver/design.md`。

| 編號 | 決策 | 原因 |
|---|---|---|
| D1 | 三個套件加模型放在同一個 repo；core 不依賴 ROS | core 可重用、測試只需毫秒；跨套件的變更可以一次原子提交 |
| D2 | 用 C++ 重新實作協定，不嵌入 Python SDK | ros2_control 外掛本身是 C++；避免 GIL 與 IPC 延遲；官方 SDK 授權不允許散布 |
| D3 | core 內部分層：Transport → Frame 編解碼 → RvrClient | 每一層都能用假物件單獨測試 |
| D4 | 單一 I/O 執行緒，快照在鎖內複製 | 控制迴圈保持即時友善 |
| D5 | 用原始 tick 計算里程計，處理溢位繞回，以主機收到的時間為時戳 | `CoreTime` 韌體時戳恆為 0，不能用 |
| D6 | 用 tank-drive SI 指令，速度閉迴路交給韌體 | 韌體使用編碼器的頻率比 UART 能傳的高 |
| D7 | 在 URDF 裡用 `hardware` 參數選後端（real/mock/gazebo/isaac） | 上層堆疊對所有後端完全一致 |
| D8 | 框架名稱改用 `prefix`（預設空字串） | 舊名 `Sphero_RVR+_*` 的 `+` 不符合 ROS 命名規則 |
| D10 | 量測工具用 Python 自行實作協定 | C++ client 完成前就需要量測資料 |

### 安全機制總表

整個系統共有四層停車保護：

| 層級 | 觸發條件 | 反應 | 設定位置 |
|---|---|---|---|
| 指令來源 | 最後一則 `/cmd_vel` 的時間戳記已超過 0.5 s | `diff_drive_controller` 輸出 0 | `controllers.yaml` 的 `cmd_vel_timeout` |
| 外掛 | 編碼器資料超過 200 ms 沒更新（連線後尚未收到第一筆時，從連線時起算）、I/O 錯誤、馬達故障 | `read()` 回傳 ERROR；馬達故障時還會先 `stop()` | `stale_data_timeout_ms` |
| 生命週期 | deactivate、cleanup、shutdown | 送出 `drive(0,0)`、停止串流、關閉傳輸 | — |
| 韌體 | 250 ms 內沒有新的驅動指令（主機當機） | 機器人自行停車，實測約 400 ms 內完全停止 | `command_timeout_ms` |

> **實機安全守則：** 任何會讓馬達轉動的測試（HIL `--drive`、`rvr.launch.py hardware:=real` 搭配 `/cmd_vel`、量測工具的行駛指令），執行前都必須先確認機器人的物理狀態：台架測試要把車體架空，地面測試要確認周圍有足夠的淨空。

## 專案狀態與路線圖

### OpenSpec 開發流程

所有功能都先寫規格，再實作（spec-first），實作時遵循 TDD。設定在 `openspec/config.yaml`，schema 為 spec-driven：proposal → specs → design → tasks。

```mermaid
flowchart LR
    P["/opsx:propose<br/>proposal.md"] --> S["specs/capability/spec.md<br/>需求 + 情境"]
    S --> D["design.md<br/>決策 D1…、風險、遷移"]
    D --> T["tasks.md<br/>可勾選的任務"]
    T --> A["/opsx:apply<br/>每個任務：RED → GREEN → REFACTOR<br/>一個任務一個 commit"]
    A --> V["openspec validate --all --strict"]
    V --> AR["/opsx:archive<br/>規格合併到 openspec/specs/"]
```

常用指令：`openspec list`、`openspec show <change>`、`openspec validate --all --strict`、`openspec archive <change>`。`.claude/commands/opsx/` 與 `.claude/skills/openspec-*` 提供對應的 Claude Code 指令。

#### 進行中的變更

| 變更 | 能力（capability） | 進度 |
|---|---|---|
| `add-ros2-control-rvr-driver` | `rvr-serial-protocol`、`rvr-serial-transport`、`rvr-client`、`rvr-hardware-interface`、`rvr-robot-description`、`rvr-bringup`、`rvr-odometry-validation` | 67/72 |
| `adopt-rmw-zenoh` | `rvr-middleware` | 16/17 |
| `stamp-velocity-commands` | `rvr-bringup` | 5/6 |
| `add-teleop-tui` | `rvr-teleop` | 8/8 |
| `retire-sphero-rvr-ros2` | `legacy-driver-retirement` | 0/6 |

`add-ros2-control-rvr-driver` 剩下的任務（都需要把機器人放在地面上）：

| 任務 | 內容 | 驗收標準 |
|---|---|---|
| 9.2 | 執行校正並提交校正檔 | — |
| 9.3 | 直線精度：5 次 × 2 m | 平均誤差 ≤ 0.04 m |
| 9.4 | 航向精度：5 次原地轉 360° | 融合後誤差 ≤ 5°；純輪式誤差只記錄 |
| 9.5 | 依量測到的誤差設定里程計與 IMU 共變異數 | — |
| 9.6 | 提交驗證報告 `sphero_rvr_bringup/doc/validation/<日期>.md` | — |

> 這些任務完成後，請更新 [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md) 的「控制器設定重點」（共變異數）與「共用校正檔」（校正值），以及 [驗證：測試策略與量測校正](03-verification.md) 的「量測結果摘要」。

#### 提交歷史里程碑

```mermaid
flowchart LR
    M1["量測<br/>不依賴 SDK 的量測工具<br/>擷取黃金封包<br/>記錄量測結果"] --> M2["模型<br/>每個 link 都有合法慣量<br/>改寫成 ros2_control 用的模型<br/>display.launch.py"]
    M2 --> M3["核心<br/>大端序讀寫 · 封包編解碼<br/>序列傳輸 · 請求追蹤<br/>指令與串流解碼 · 多執行緒 client"]
    M3 --> M4["整合<br/>ros2_control 硬體外掛<br/>bringup + 控制器 + EKF<br/>校正指令 · HIL 冒煙測試"]
    M4 --> M5["部署<br/>台架驗證<br/>I/O 執行緒 SCHED_FIFO<br/>chrony 時間同步"]
```

### 未來方向

- **完整的 C++／Rust SDK**：`sphero_rvr_core` 刻意保持不依賴 ROS，可以逐步加入 LED、電池、顏色感測器等指令（見 [通訊協定與核心函式庫](01-protocol-and-core.md) 的「擴充指南：新增一個指令」）。
- **模擬器整合**：`gazebo` 後端已經可用，`isaac` 後端只完成了展開與解析，執行期整合會在之後的變更中處理。
- **用 C++ 取代 Python 量測工具**：等 core 驗證完成後，可以用 `sphero_rvr_core` 改寫 `rvr_characterise`。
- **Lock-free 快照**：如果日後互斥鎖出現競爭，可以在相同的 API 後面改用 triple buffer（D4）。
- **Nav2 / SLAM**：不在目前的範圍內，但 `/odometry/filtered` 與 TF 已經依照 REP-105 準備好。

## 延伸閱讀

| 補充文章 | 內容 | 適合的情境 |
|---|---|---|
| [通訊協定與核心函式庫](01-protocol-and-core.md) | 封包格式、旗標、跳脫、**校驗和圖**、解碼狀態機、黃金封包；core 的**類別圖**、執行緒模型、**連線／驅動／斷線循序圖**、擴充指南 | 想看線路上的位元組，或要新增一個 RVR 指令 |
| [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md) | ros2_control 外掛類別圖、生命週期、里程計數學、IMU 座標轉換；URDF/TF 樹、後端選擇、控制器、EKF、話題與參數 | 想知道 `/cmd_vel` 怎麼變成馬達指令、tick 怎麼變成 `/odom` |
| [驗證：測試策略與量測校正](03-verification.md) | 測試分層、假物件、黃金封包、執行測試；量測工具架構、量測流程、校正計算、量測結果 | 要寫測試、跑測試，或重新校正里程計 |
| [部署、維運與舊版遷移](04-deployment-and-migration.md) | 實體接線、Jetson Orin 部署、即時排程、時間同步、日常操作、故障排除；舊版驅動退役與遷移、ZED 2i、授權 | 要接線、在機器人上部署、排除故障，或從 `sphero_rvr_ros2` 遷移 |

## 文件維護規則

這份文件會隨專案持續更新，請遵守以下規則：

1. **repo 是唯一的正本。** 本目錄（`docs/`）的 Markdown 是正本，與程式碼一起做版本控制與審查；Notion 上的同名文章是發布用的副本，變更合併進 `main` 後再同步過去。只存在於 Notion 的是維護者個人環境的網路設定筆記（IP、MAC、SSID 等），這些不放進公開的 repo。
2. **文件與程式碼同一個 commit。** 只要變更了行為、參數、話題、指令或架構，就在同一個 commit 裡更新對應的文章。
3. **以程式碼為準。** 文件與程式碼不一致時，程式碼才是事實；請修正文件，不要反過來遷就文件。
4. **量測數據要註明來源。** 引用量測結果時，請標出日期與報告位置，例如 `sphero_rvr_bringup/doc/characterisation.md` 或 `sphero_rvr_bringup/doc/validation/<日期>.md`。
5. **圖表跟著改。** 類別新增或刪除成員、流程步驟改變時，同步修改 Mermaid 原始碼。圖表只畫重要成員，不必列出每個私有欄位。
6. **主文章只放全貌。** 跨元件的架構、資料流、安全機制與專案狀態寫在本文；單一元件的細節寫在對應的補充文章。新增補充文章時，要同時更新本文的「延伸閱讀」，以及每篇補充文章開頭與結尾的相關文章連結。
7. **更新版本基準。** 每次大幅修改後，更新上方的「文件版本基準」，並在下方變更紀錄加一行。
8. **OpenSpec 規格優先。** 需求層級的描述放在 `openspec/` 的規格裡，文件只說明「目前實作如何滿足需求」。

### 變更紀錄

| 日期 | 版本基準 | 變更 |
|---|---|---|
| 2026-12-19 | `8414a1a` | 改用 Zenoh 與相同的 `ROS_DOMAIN_ID`；ZED 2i 模型改取自 `zed_wrapper`；加入 `sphero_rvr_teleop` |
| 2026-11-29 | `9a3fccd` | 初版：1 篇主文章與 4 篇補充文章，涵蓋 core、hardware、description、bringup、量測工具、測試、部署與舊版套件 |
