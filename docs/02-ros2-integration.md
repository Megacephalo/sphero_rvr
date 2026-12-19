# ROS 2 整合：硬體介面、模型與啟動

> 本文是 [技術文件總覽](README.md) 的補充文章：說明 C++ 核心如何接上 ros2_control，以及機器人模型、控制器、EKF 與啟動流程。
>
> 其他補充文章：[通訊協定與核心函式庫](01-protocol-and-core.md) · [驗證：測試策略與量測校正](03-verification.md) · [部署、維運與舊版遷移](04-deployment-and-migration.md)

## 一、硬體介面 sphero_rvr_hardware

`ros2_control` 的 `SystemInterface` 外掛，透過 pluginlib 匯出為 `sphero_rvr_hardware/RvrSystemHardware`（`sphero_rvr_hardware.xml`）。它負責把 `sphero_rvr_core` 的 tick 與 IMU 資料轉換成 ROS 的狀態介面，並把關節速度指令轉換成 RVR 的履帶速度。

### 類別圖

```mermaid
classDiagram
    direction LR

    class SystemInterface {
        <<ros2_control>>
        +on_init(info) CallbackReturn
        +export_state_interfaces()
        +export_command_interfaces()
        +on_configure / on_activate / on_deactivate
        +on_cleanup / on_shutdown
        +read(time, period) return_type
        +write(time, period) return_type
    }

    class RvrSystemHardware {
        -DeviceFactory factory_
        -DeviceParams params_
        -double ticks_per_revolution_
        -double wheel_radius_
        -double imu_yaw_offset_
        -ms stale_timeout_
        -array~double,2~ position_
        -array~double,2~ velocity_
        -array~double,2~ command_
        -array~int64,2~ accumulated_ticks_
        -optional~TimedTicks~ last_ticks_
        -array~double,10~ imu_values_
        -unique_ptr~RvrDevice~ device_
        -bool active_
        +set_device_factory(factory)
        -stop()
        -update_imu(imu)
    }

    class RvrDevice {
        <<interface>>
        +connect() Status
        +disconnect()
        +drive(left_mps, right_mps) Status
        +snapshot() Snapshot
        +now() TimePoint
        +io_realtime() bool
    }

    class SerialDevice {
        <<匿名命名空間>>
        -SteadyClock clock_
        -PosixSerialTransport transport_
        -RvrClient client_
    }

    class FakeDevice {
        <<testing>>
        共用 FakeDeviceState
    }

    class DeviceParams {
        +string port = "/dev/ttyTHS1"
        +int baud_rate = 115200
        +int stream_period_ms = 33
        +int command_timeout_ms = 250
        +float max_wheel_speed = 1.5
        +int io_thread_priority = 0
    }

    SystemInterface <|-- RvrSystemHardware
    RvrSystemHardware *-- RvrDevice : device_
    RvrSystemHardware *-- DeviceParams
    RvrDevice <|.. SerialDevice
    RvrDevice <|.. FakeDevice
    SerialDevice *-- RvrClient
    SerialDevice *-- PosixSerialTransport
    SerialDevice *-- SteadyClock
    RvrSystemHardware ..> SerialDevice : 預設工廠 make_serial_device()
```

`RvrDevice` 是外掛真正需要的最小介面。測試透過 `set_device_factory()` 注入 `FakeDevice`，因此外掛的所有邏輯（參數驗證、里程計、IMU 轉換、錯誤處理）都不需要序列埠就能測試。

### 硬體參數（URDF `<hardware><param>`）

| 參數 | 必填 | 預設值 | 驗證條件 | 說明 |
|---|---|---|---|---|
| `ticks_per_revolution` | **是** | — | > 0 | 刻意不給預設值：沒有校正就無法啟動 |
| `wheel_radius` | **是** | — | > 0 | m |
| `port` | 否 | `/dev/ttyTHS1` | — | 序列裝置 |
| `baud_rate` | 否 | 115200 | > 0 | |
| `stream_period_ms` | 否 | 33 | 33 ≤ v < 65536 | 請求的串流週期 |
| `command_timeout_ms` | 否 | 250 | 0 < v < 65536 | 韌體看門狗 |
| `max_wheel_speed` | 否 | 1.5 | > 0 | m/s，送出前會先限幅 |
| `stale_data_timeout_ms` | 否 | 200 | > 0 | 超過這個時間沒有新編碼器資料，`read()` 回報錯誤；連線後尚未收到第一筆資料時，從連線時起算 |
| `imu_yaw_offset` | 否 | −π/2 | 任意 | RVR 本體座標到 `base_link` 的偏航角 |
| `io_thread_priority` | 否 | 0 | 0–99 的整數 | `SCHED_FIFO` 優先權。模型預設傳入 60 |

數值必須能被完整解析成有限的 double，例如 `"1.5abc"` 會被拒絕。任何一個參數不合法，`on_init` 都會回傳 `ERROR`，並在 log 中標出參數名稱與錯誤的值。

#### 關節與感測器的要求

- 必須**剛好有 2 個關節**，各自帶有 `<param name="side">left|right</param>`，而且左右各一個。
- 每個關節都要有 `velocity` 指令介面，以及 `position`、`velocity` 狀態介面。
- `<sensor>` 是選用的。如果有，會匯出 10 個 IMU 狀態介面。

匯出的介面：**2 個指令介面 + 14 個狀態介面**（4 個關節狀態 + 10 個 IMU 狀態）。

### 生命週期

```mermaid
stateDiagram-v2
    [*] --> Unconfigured : on_init()<br/>解析並驗證參數、關節
    Unconfigured --> Inactive : on_configure()<br/>device_ = factory_(params)<br/>device_->connect()
    Unconfigured --> [*] : on_init / on_configure 失敗 → ERROR
    Inactive --> Active : on_activate()<br/>指令/位置/速度歸零<br/>last_ticks_ = snapshot().latest（鎖定原點）
    Active --> Inactive : on_deactivate()<br/>stop()：送出 drive(0,0)
    Inactive --> Unconfigured : on_cleanup()<br/>device_->disconnect()，reset
    Inactive --> Finalized : on_shutdown() = on_cleanup()
    Active --> Finalized : on_shutdown()
    Finalized --> [*]
```

- `on_configure` 連線失敗時，會記錄 `cannot connect to the RVR on <port>: <原因>` 並回傳 `ERROR`。
- 有要求即時優先權卻沒拿到時，只記錄 **WARN**，提示到 `/etc/security/limits.d` 設定 rtprio，但不會讓啟動失敗。
- `on_activate` 會把當下最新的 tick 設為位置原點，所以每次啟動後關節位置都從 0 開始。

### `read()`：讀取路徑

```mermaid
flowchart TB
    S["snap = device_->snapshot()"] --> A{"snap.io_error？"}
    A -- 是 --> E1["ERROR：serial I/O error"]
    A -- 否 --> B{"snap.motor_fault？"}
    B -- 是 --> E2["stop() 後回傳 ERROR"]
    B -- 否 --> C["堵轉：狀態由 false 變 true 時記錄 WARN<br/>（不是錯誤）"]
    C --> D{"now − latest.received > stale_timeout？<br/>（還沒有 latest 時，用連線時刻計算）"}
    D -- 是 --> E3["ERROR：no encoder data for > 200 ms"]
    D -- 否 --> D2{"已有 latest？"}
    D2 -- 否 --> K["OK"]
    D2 -- 是 --> F{"latest.received ≠ last_ticks_.received？<br/>（有新樣本）"}
    F -- 否 --> H["position 維持不變<br/>velocity 維持上一個值"]
    F -- 是 --> G1["accumulated += tick_delta(last, latest)<br/>last_ticks_ = latest"]
    G1 --> G2["若有 previous 且 dt > 0：<br/>velocity = tick_delta(prev, latest) × 2π/tpr ÷ dt"]
    G2 --> H2["position = accumulated × 2π / tpr"]
    H --> I
    H2 --> I{"有 IMU 感測器且有 IMU 資料？"}
    I -- 是 --> J["update_imu()"]
    I -- 否 --> K
    J --> K
```

#### 里程計數學

令 `tpr = ticks_per_revolution`、`r = wheel_radius`：

| 量 | 公式 | 單位 |
|---|---|---|
| 每 tick 的角度 | `2π / tpr` | rad |
| 關節位置 | `Σ tick_delta × 2π / tpr`（int64 累加，不會溢位） | rad |
| 關節速度 | `tick_delta(previous, latest) × 2π / tpr ÷ (t_latest − t_previous)` | rad/s |
| 指令轉換 | `v = ω × r` | m/s |

- `Δt` 用的是**主機實際收到兩個樣本的時間差**，而不是名目上的串流週期。實測接收抖動約 ±0.5 ms，在 41 ms 週期下大約是 1% 的速度雜訊。
- `control loop` 是 50 Hz，但編碼器資料只有 24.5 Hz，所以大約每兩次 `read()` 才會有一次新樣本。沒有新樣本時，位置與速度都維持原值。
- 目前的校正值：`tpr = 1610.6`、`r = 0.033 m`，等同 7767.7 ticks/m。對里程計來說，只有 `tpr / r` 的比值有意義。

### IMU 座標轉換

RVR 本體座標是 **x 向右、y 向前、z 向上**，`base_link` 則是 **x 向前、y 向左、z 向上**（REP-103）。兩者差一個繞 z 軸的旋轉，`imu_yaw_offset`（預設 −π/2）就是這個旋轉角：

```
令 c = cos(θ)，s = sin(θ)，θ = imu_yaw_offset

向量（陀螺儀、加速度計）：
  v' = [ c·vx − s·vy,  s·vx + c·vy,  vz ] × scale
  陀螺儀 scale = π/180（°/s → rad/s）
  加速度 scale = 9.80665（g → m/s²）

四元數：
  r      = (cos(θ/2), 0, 0, sin(θ/2))
  q_base = r ⊗ q_rvr ⊗ r*，最後正規化（範數 ≤ 1e-9 時改用單位四元數）
```

`imu_values_` 的順序對應狀態介面：`orientation.x/y/z/w`、`angular_velocity.x/y/z`、`linear_acceleration.x/y/z`。注意 RVR 串流的四元數順序是 `w, x, y, z`，ROS 介面則是 `x, y, z, w`。

### `write()`：寫入路徑

```mermaid
sequenceDiagram
    participant CM as controller_manager（50 Hz）
    participant DDC as diff_drive_controller
    participant HW as RvrSystemHardware
    participant D as RvrDevice（SerialDevice）
    participant C as RvrClient

    CM->>HW: read()
    HW->>D: snapshot()
    D->>C: snapshot()（加鎖複製）
    HW-->>CM: 更新 position / velocity / IMU
    CM->>DDC: update()
    DDC->>HW: command_[左/右] = ω（rad/s）
    CM->>HW: write()
    alt 未啟用（!active_）
        HW-->>CM: OK（什麼都不送）
    else 已啟用
        HW->>HW: v = ω × r（非有限值 → 0）
        HW->>D: drive(v_left, v_right)
        D->>C: drive_tank_si()（fire-and-forget）
        C-->>D: Status
        D-->>HW: Status
        HW-->>CM: OK / ERROR（傳送失敗）
    end
```

### 安全機制

外掛負責四層停車保護中的兩層：`read()` 在編碼器資料過期、I/O 錯誤或馬達故障時回傳 ERROR（馬達故障時會先停車），生命週期的 deactivate／cleanup／shutdown 則一定會送出 `drive(0,0)`。四層保護的完整總表與實機安全守則放在 [技術文件總覽](README.md) 的「安全機制總表」。

## 二、機器人模型與啟動 description / bringup

### `sphero_rvr_description` 檔案結構

| 檔案 | 用途 |
|---|---|
| `model/sphero_rvr.urdf.xacro` | RVR 本體模型（主要入口） |
| `model/sphero_rvr.ros2_control.xacro` | `<ros2_control>` 區塊與四種後端 |
| `model/sphero_rvr.gazebo.xacro` | Gazebo Sim 外掛，只在 `hardware:=gazebo` 時載入 |
| `model/inertials.xacro` | `box_inertial`、`wheel_inertial` 等巨集 |
| `model/materials.urdf` | 材質 |
| `model/housing.urdf.xacro` | 感測器外殼 |
| `model/whole_model.urdf.xacro` | 完整平台：RVR + 外殼 + ZED 2i（相機模型取自 `zed_wrapper` 的 `zed_camera` 巨集） |
| `config/calibration.yaml` | **共用校正檔**：同時供 URDF 與控制器使用 |
| `launch/display.launch.py` | 在 RViz 顯示模型 |
| `rviz/display.rviz` | RViz 設定 |
| `meshes/*.stl` | 本體與左右輪網格 |

#### xacro 參數

| 參數 | 預設值 | 說明 |
|---|---|---|
| `prefix` | `""` | 所有 link 與 joint 名稱的前綴，支援多機器人 |
| `hardware` | `real` | `real` / `mock` / `gazebo` / `isaac`，其他值會讓 xacro 直接報錯 |
| `calibration_file` | `config/calibration.yaml` | 校正檔路徑 |
| `ticks_per_revolution` | `""` | 不是空字串時覆寫校正檔的值 |
| `wheel_radius` | `""` | 不是空字串時覆寫校正檔的值 |
| `port` | `/dev/ttyTHS1` | 只在 `hardware:=real` 時使用 |
| `io_thread_priority` | `60` | I/O 執行緒的 `SCHED_FIFO` 優先權，比 controller_manager 的 50 高；0 表示關閉 |
| `controllers_file` | `""` | 只在 `hardware:=gazebo` 時使用 |

### TF 樹與幾何

```mermaid
flowchart TB
    ODOM["odom"] -->|"EKF 或 diff_drive_controller<br/>（只有其中一個發布）"| BASE["base_link"]
    BASE -->|"fixed · z 0.04"| IMU["imu_link"]
    BASE -->|"continuous · (0.059, 0.09, 0.03)<br/>軸 +y · 驅動關節"| LW["left_wheel_link"]
    BASE -->|"continuous · (−0.059, 0.09, 0.03)<br/>mimic left_wheel_joint"| RLW["rear_left_wheel_link"]
    BASE -->|"continuous · (0.059, −0.09, 0.03)<br/>軸 +y · 驅動關節"| RW["right_wheel_link"]
    BASE -->|"continuous · (−0.059, −0.09, 0.03)<br/>mimic right_wheel_joint"| RRW["rear_right_wheel_link"]
    BASE -.->|"fixed · whole_model 才有"| HOUS["housing_link"]
    BASE -.->|"fixed · (0.08, 0, 0.142)<br/>whole_model 才有"| ZED["zed2i_camera_link<br/>（ZED 2i 子樹）"]
```

- 關節軸是 +y，正向旋轉會讓機器人往 +x（前方）移動，測試 `test_positive_rotation_drives_forward` 會檢查這一點。
- 只有前輪 `left_wheel_joint`、`right_wheel_joint` 是 ros2_control 的驅動關節，後輪用 `mimic` 跟著轉，`joint_state_publisher` 與 RViz 會自動處理。
- 質量：本體 0.80 kg、每個輪子 0.05 kg，總計約 1 kg（Sphero 公布的重量）；外殼 0.20 kg。這些是估計值，實際秤重後要更新。
- 框架名稱依 D8 改成符合 ROS 命名規則的 `base_link`、`imu_link` 等，舊名 `Sphero_RVR+_*` 已不再使用。

### `ros2_control` 後端選擇

```mermaid
flowchart LR
    ARG{"xacro 參數 hardware"} -->|real| P1["sphero_rvr_hardware/RvrSystemHardware<br/>port · ticks_per_revolution · wheel_radius · io_thread_priority"]
    ARG -->|mock| P2["mock_components/GenericSystem<br/>calculate_dynamics=true"]
    ARG -->|gazebo| P3["gz_ros2_control/GazeboSimSystem<br/>+ sphero_rvr.gazebo.xacro"]
    ARG -->|isaac| P4["topic_based_ros2_control/TopicBasedSystem<br/>/isaac_joint_commands · /isaac_joint_states"]
    ARG -->|其他| X["xacro.fatal()：列出允許值"]
    P1 & P2 & P3 & P4 --> SAME["相同的關節與介面名稱<br/>left/right_wheel_joint：velocity 指令；position、velocity 狀態<br/>imu 感測器：10 個狀態介面"]
```

所有後端的關節與介面名稱都相同（由 `test_joint_and_interface_names_are_identical_across_backends` 保證），所以控制器、EKF 與更上層的程式完全不需要知道底下是哪個後端。每個狀態介面都設了 `initial_value`，讓 mock 後端在一開始就回報有限值（四元數為單位四元數，`linear_acceleration.z = 9.80665`）。

> `isaac` 後端在這次變更中只保證能展開與解析，實際與 Isaac Sim 的整合會在之後的變更中處理。

### 共用校正檔

`sphero_rvr_description/config/calibration.yaml`：

```yaml
ticks_per_revolution: 1610.6   # 7767.7 ticks/m × 2π × 0.033 m
wheel_radius: 0.033
wheel_separation: 0.18         # 幾何輪距；有效值（含打滑）待地面量測（task 9.2）
```

```mermaid
flowchart LR
    CAL[("calibration.yaml")] -->|"xacro.load_yaml()"| URDF["URDF 硬體參數<br/>ticks_per_revolution · wheel_radius"]
    CAL -->|"rvr_bringup.params.controller_parameters()"| DDC["diff_drive_controller<br/>wheel_radius · wheel_separation"]
    TOOL["rvr_characterise calibrate"] -->|"write_calibration()"| CAL
```

同一份檔案同時供硬體外掛與控制器使用，所以兩邊的輪徑永遠一致，不會出現外掛用一個半徑、控制器用另一個半徑的情況。校正檔的產生方式見 [驗證：測試策略與量測校正](03-verification.md) 的「校正計算」。

### `rvr.launch.py` 啟動流程

#### 啟動參數

| 參數 | 預設值 | 說明 |
|---|---|---|
| `hardware` | `real` | `real` 或 `mock`；gazebo/isaac 由各自的模擬器啟動 |
| `use_ekf` | `true` | 是否啟動 `robot_localization` 的 EKF |
| `prefix` | `""` | 框架前綴 |
| `port` | `/dev/ttyTHS1` | 序列裝置 |
| `params_file` | `sphero_rvr_bringup/config/controllers.yaml` | 控制器設定 |
| `ekf_file` | `sphero_rvr_bringup/config/ekf.yaml` | EKF 設定 |
| `calibration_file` | `sphero_rvr_description/config/calibration.yaml` | 校正檔 |

#### 流程

```mermaid
sequenceDiagram
    autonumber
    participant L as rvr.launch.py（OpaqueFunction _setup）
    participant P as rvr_bringup.params
    participant X as xacro
    participant RSP as robot_state_publisher
    participant CM as ros2_control_node
    participant SP as spawner × 3
    participant EKF as ekf_node

    L->>P: controller_parameters(params_file, calibration_file, use_ekf, prefix)
    P-->>L: 寫入暫存的 controllers.yaml<br/>（輪徑、輪距、enable_odom_tf = not use_ekf、前綴）
    L->>P: ekf_parameters(ekf_file, prefix)
    P-->>L: 寫入暫存的 ekf.yaml
    L->>X: process_file(sphero_rvr.urdf.xacro, hardware, prefix, port, calibration_file, controllers_file)
    X-->>L: robot_description（XML）
    L->>RSP: 啟動（robot_description）
    L->>CM: 啟動（robot_description + controllers.yaml，加上話題 remap）
    CM->>CM: 載入外掛 → on_init → on_configure（連線）→ on_activate
    L->>SP: joint_state_broadcaster
    L->>SP: imu_sensor_broadcaster
    L->>SP: diff_drive_controller
    opt use_ekf == true
        L->>EKF: 啟動 ekf_filter_node
    end
```

話題 remap（Gazebo 後端在 `sphero_rvr.gazebo.xacro` 中做相同的 remap）：

| 控制器原始話題 | 對外話題 |
|---|---|
| `/diff_drive_controller/cmd_vel` | `/cmd_vel` |
| `/diff_drive_controller/odom` | `/odom` |
| `/imu_sensor_broadcaster/imu` | `/imu/data` |

### ROS 節點與話題

```mermaid
flowchart LR
    TELEOP["任何 TwistStamped 來源<br/>例如 teleop_twist_keyboard（stamped:=true）"] -->|"/cmd_vel<br/>TwistStamped"| CM
    subgraph CM["ros2_control_node（controller_manager，50 Hz）"]
        DDC["diff_drive_controller"]
        JSB["joint_state_broadcaster"]
        ISB["imu_sensor_broadcaster"]
        HW["RvrSystemHardware"]
    end
    DDC -->|"/odom · Odometry · 25 Hz"| EKF["ekf_filter_node"]
    ISB -->|"/imu/data · Imu · 50 Hz"| EKF
    JSB -->|"/joint_states · 50 Hz"| RSP["robot_state_publisher"]
    RSP -->|"/tf（輪子）· /tf_static"| TF[("TF")]
    EKF -->|"/odometry/filtered · 25 Hz"| OUT["下游：SLAM / Nav2"]
    EKF -->|"odom→base_link"| TF
```

| 話題 | 型別 | 發布者 | 頻率（實測） |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped`（一般的 `Twist` 會被忽略） | 使用者 | — |
| `/odom` | `nav_msgs/Odometry` | `diff_drive_controller` | 25 Hz |
| `/odometry/filtered` | `nav_msgs/Odometry` | `ekf_filter_node` | 25 Hz |
| `/imu/data` | `sensor_msgs/Imu`，frame `imu_link` | `imu_sensor_broadcaster` | 50 Hz（新資料約 24.5 Hz） |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` | 50 Hz |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | `robot_state_publisher`、EKF | — |

### 控制器設定重點（`config/controllers.yaml`）

| 參數 | 值 | 原因 |
|---|---|---|
| `update_rate` | 50 Hz | 約為編碼器頻率（24.5 Hz）的兩倍 |
| `wheel_radius` / `wheel_separation` | 從校正檔載入 | 與硬體外掛共用同一份資料 |
| `open_loop` | false | 使用編碼器回授 |
| `position_feedback` | true | 用關節位置（累加的 tick）計算里程計 |
| `publish_rate` | 25 Hz | 配合資料頻率 |
| `use_stamped_vel` | true | `/cmd_vel` 使用 `TwistStamped`，保留每則指令的時間戳記 |
| `cmd_vel_timeout` | 0.5 s | 指令來源中斷時停車；從訊息的時間戳記起算，所以兩台主機的時鐘必須同步 |
| `velocity_rolling_window_size` | 2 | 低延遲 |
| `enable_odom_tf` | 啟動時設為 `not use_ekf` | 確保只有一個節點發布 `odom→base_link` |
| 線速度限制 | ±1.0 m/s，加速度 ±1.0 m/s² | 硬體上限 1.5 m/s，保留餘裕 |
| 角速度限制 | ±4.0 rad/s | |
| yaw 共變異數 | 0.05；z、roll、pitch 為 1e6 | 履帶打滑讓輪式 yaw 不可靠，2D 運動不使用 z/roll/pitch |

IMU 的靜態共變異數：方向 0.01、角速度 0.0005、加速度 0.01（對角線）。task 9.5 會依實地量測的誤差重新設定這些值。

### EKF 設定（`config/ekf.yaml`）

```mermaid
flowchart LR
    O["/odom"] -->|"vx、vyaw"| F["ekf_filter_node<br/>two_d_mode · 25 Hz<br/>world_frame = odom"]
    I["/imu/data"] -->|"只用 vyaw"| F
    F --> OF["/odometry/filtered"]
    F --> T["TF odom→base_link"]
```

- `odom0_config` 只使用前進速度 `vx` 與 yaw 角速度 `vyaw`；`imu0_config` 只使用 `vyaw`。
- 為什麼不直接用 IMU 方向？融合角速度比較穩健，而且 IMU yaw 角速度不受履帶打滑影響。EKF 會依共變異數，讓 IMU 的 yaw 角速度權重高於輪式 yaw 角速度。
- 驗收標準（task 9.4）：原地轉 360° 時，**融合後**的航向誤差 ≤ 5°。純輪式的航向誤差只記錄，不作為通過門檻。

### `rvr_bringup.params` 模組

`sphero_rvr_bringup/python/rvr_bringup/params.py`（純函式，有 pytest 單元測試）：

| 函式 | 作用 |
|---|---|
| `controller_parameters(controllers_file, calibration_file, use_ekf, prefix='')` | 深拷貝控制器 YAML，填入校正值、`enable_odom_tf`，並在 `base_frame_id`、輪子名稱、IMU 名稱與 frame 前加上前綴 |
| `ekf_parameters(ekf_file, prefix='')` | 在 `base_link_frame` 前加上前綴 |
| `write_yaml(params, path)` | 寫入 YAML，回傳路徑字串 |

---

## 相關文章

- 主文章：[技術文件總覽](README.md)
- [通訊協定與核心函式庫](01-protocol-and-core.md)
- [驗證：測試策略與量測校正](03-verification.md)
- [部署、維運與舊版遷移](04-deployment-and-migration.md)
