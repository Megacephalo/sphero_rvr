# 部署、維運與舊版遷移

> 本文是 [技術文件總覽](README.md) 的補充文章：說明實體接線、在 Jetson Orin 上部署與維運，以及舊版驅動的退役、相關套件與授權。
>
> 其他補充文章：[通訊協定與核心函式庫](01-protocol-and-core.md) · [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md) · [驗證：測試策略與量測校正](03-verification.md)

## 一、部署與維運

### 部署拓撲

```mermaid
flowchart LR
    subgraph LAPTOP["開發筆電（x86_64，Humble）<br/>10.42.50.1 · ROS_DOMAIN_ID=10"]
        DEV["編輯 · 單元測試 · OpenSpec<br/>RViz · sphero_rvr_teleop"]
        ZL["Zenoh 路由器<br/>rmw-zenohd（systemd）"]
        NTPS["chrony 伺服器<br/>local stratum 10"]
    end
    subgraph ORIN["Jetson Orin 開發套件（arm64，L4T R36.5.2）<br/>orin-sphero-wifi · ROS_DOMAIN_ID=10"]
        STACK["rvr.launch.py hardware:=real"]
        ZO["Zenoh 路由器<br/>rmw-zenohd（systemd）"]
        NTPC["chrony 用戶端"]
        TTY["/dev/ttyTHS1"]
    end
    RVR(("Sphero RVR+"))
    DEV <--> ZL
    ZL -->|"Wi-Fi 10.42.50.0/24<br/>TCP 7447"| ZO
    ZO <--> STACK
    NTPS -->|"NTP"| NTPC
    STACK --- TTY --- RVR
```

> **注意：** 兩台機器都使用 `ROS_DOMAIN_ID=10` 與 `RMW_IMPLEMENTATION=rmw_zenoh_cpp`，而且兩邊的路由器相連。在筆電的 domain 10 上發布 `/cmd_vel` 的測試會驅動真正的機器人，所以執行測試時請改用其他 domain。

### 安裝與建置

```bash
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers \
                 ros-humble-robot-localization ros-humble-xacro
cd ~/ros2_ws/src && git clone git@github.com:Megacephalo/sphero_rvr.git
cd ~/ros2_ws
rosdep install --from-paths src/sphero_rvr --ignore-src -y
colcon build --packages-up-to sphero_rvr_bringup
source install/setup.bash
```

### 中介軟體（Zenoh）

每台主機各以 systemd 服務 `rmw-zenohd` 執行一個路由器，筆電的路由器透過 TCP 連到機器人。兩台主機的 `ros-humble-*` 版本必須相同。

```bash
sudo sphero_rvr_bringup/scripts/setup_zenoh.sh robot                  # 機器人
sudo sphero_rvr_bringup/scripts/setup_zenoh.sh laptop 10.42.50.10     # 筆電（機器人位址）
sphero_rvr_bringup/scripts/setup_zenoh.sh --print-env                 # 加入兩台主機 shell 設定的環境變數
```

版本檢查、升級與還原步驟見 [`sphero_rvr_bringup` 的 README](../sphero_rvr_bringup/README.zh-TW.md)。

### UART 準備

1. 確認沒有序列主控台占用 `ttyTHS1`：`systemctl status nvgetty`。
2. 把使用者加入 `dialout` 群組：`sudo usermod -aG dialout $USER`，然後重新登入。
3. **同一時間只能有一個程式擁有 UART**：先停止舊版 `sphero_rvr_ros2` 節點與任何 `rvr_characterise` 程序。

#### 實體接線與序列埠

```mermaid
flowchart LR
    subgraph J["Jetson Orin Nano 40-pin 排針"]
        P8["Pin 8 · TXD"]
        P10["Pin 10 · RXD"]
        P6["Pin 6 · GND"]
        PWR["電源輸入（DC 圓頭）"]
    end
    subgraph R["Sphero RVR+ UART 埠"]
        RX["RX"]
        TX["TX"]
        GND["GND"]
        V5["5V（不接）"]
    end
    PB["行動電源<br/>5 V · ≥ 3 A（建議 4 A）"]
    P8 --> RX
    TX --> P10
    P6 --- GND
    PB -->|"USB-A 轉 DC 圓頭"| PWR
```

- **TX 接 RX、RX 接 TX、GND 共地。** RVR+ 的 UART 埠另有 5V 腳位，但電流不足以供電給 Jetson，不要接；Jetson 改由行動電源供電。
- 腳位圖：[NVIDIA Jetson Orin Nano GPIO Header Pinout – JetsonHacks](https://jetsonhacks.com/nvidia-jetson-orin-nano-gpio-header-pinout/)；RVR+ UART 腳位：[Sphero Public SDK – Python SDK Setup](https://sdk.sphero.com/raspberry-pi-setup/python-sdk-setup)。

| 情境 | 裝置 | 說明 |
|---|---|---|
| Jetson 40-pin 排針 UART | `/dev/ttyTHS1` | 驅動程式的預設值；在 JetPack 6（L4T R36.3）上實測可用 |
| 筆電或其他開發機＋USB-UART 線 | `/dev/ttyUSB0` | 線上的 Tx 接 RVR+ Rx、Rx 接 Tx、GND 接 GND；啟動時加上 `port:=/dev/ttyUSB0` |

只要把自己的帳號加入 `dialout` 群組即可讀寫序列埠，不需要用 udev 規則開放 `0666` 給所有人。Raspberry Pi 上的作法（修改 `/boot/firmware/cmdline.txt`、linorobot 的 udev 腳本）在 Jetson 上不需要。

### HIL 冒煙測試

```bash
ros2 run sphero_rvr_core rvr_hil_smoke                 # 不會動：連線、串流 5 秒、報告
ros2 run sphero_rvr_core rvr_hil_smoke --drive         # 會動：0.1 m/s 1 秒（請先把車體架空）
ros2 run sphero_rvr_core rvr_hil_smoke --port /dev/ttyUSB0 --seconds 10
```

```mermaid
flowchart TB
    A["connect()"] -->|失敗| F1["FAIL connect：結束碼 1"]
    A --> B["印出連線時間"]
    B --> C["等待 --seconds 秒"]
    C --> D["snapshot()：編碼器樣本數、中位數間隔、IMU、解碼錯誤"]
    D --> E{"有串流、無 I/O 錯誤、<br/>解碼錯誤 = 0？"}
    E -- 否 --> FAIL["FAIL"]
    E -- 是 --> G{"--drive？"}
    G -- 否 --> PASS["PASS"]
    G -- 是 --> H["以 0.1 m/s 驅動 1 秒，比較前後的 tick"]
    H --> PASS
```

參考值：連線 23–32 ms；中位數間隔約 40 ms；`--drive` 時左邊 +731、右邊 +753 ticks（約 0.095 m，含加減速）。

### 即時排程

在 `/etc/security/limits.d/` 新增一個檔案，允許使用者使用 `rtprio 99`，例如：

```
<使用者名稱>  -  rtprio  99
```

重新登入後啟動 `rvr.launch.py`，再用 `ps -L -o tid,cls,rtprio,comm -p $(pgrep -f ros2_control_node)` 檢查。預期結果：

| 執行緒 | 排程 | 優先權 |
|---|---|---|
| controller_manager 控制迴圈 | `SCHED_FIFO`（FF） | 50 |
| `RvrClient` 序列 I/O 執行緒 | `SCHED_FIFO`（FF） | 60（模型的 `io_thread_priority` 預設值） |
| 其他 19 個執行緒 | `SCHED_OTHER`（TS） | — |

I/O 執行緒的優先權比控制迴圈高，確保序列資料一到就能立刻讀取並解碼。如果沒有 rtprio 權限，外掛只會記錄警告，並以一般排程繼續執行。

### 時間同步（chrony）

所有樣本都以主機時間為時戳，所以筆電與機器人之間的時鐘差會直接影響跨機器的資料對齊（例如在筆電上錄的 rosbag）。

```bash
sudo sphero_rvr_bringup/scripts/setup_chrony.sh server 10.42.50.0/24   # 筆電
sudo sphero_rvr_bringup/scripts/setup_chrony.sh client 10.42.50.1      # 機器人
chronyc tracking                                                       # 機器人上檢查
sphero_rvr_bringup/scripts/setup_chrony.sh --print client 10.42.50.1   # 只印出設定，不安裝
```

- 伺服器有網路時與 `ntp.ubuntu.com` 同步；沒有網路時以 `local stratum 10` 繼續提供時間給機器人子網路。
- 用戶端只使用筆電作為時間來源。
- 安裝 chrony 會取代 `systemd-timesyncd`，原本的設定會備份成 `chrony.conf.before-sphero-rvr`。
- 實測偏差約 0.25 ms。

### 日常操作

```bash
ros2 launch sphero_rvr_bringup rvr.launch.py                       # 實機（會依 /cmd_vel 移動）與 ZED 2i
ros2 launch sphero_rvr_bringup rvr.launch.py use_camera:=false     # 不啟動相機
ros2 launch sphero_rvr_bringup rvr.launch.py hardware:=mock use_camera:=false   # 不需要硬體
ros2 launch sphero_rvr_bringup rvr.launch.py use_ekf:=false        # diff_drive 發布 odom TF
ros2 launch sphero_rvr_bringup rvr.launch.py port:=/dev/ttyUSB0
ros2 launch sphero_rvr_description display.launch.py model:=platform   # RVR + 外殼 + ZED 2i
ros2 run sphero_rvr_teleop teleop                                  # 在筆電上操控機器人
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p frame_id:=base_link
```

檢查狀態：

```bash
ros2 control list_controllers          # 三個控制器都應該是 active
ros2 control list_hardware_interfaces
ros2 topic hz /odom                    # ≈ 25 Hz
ros2 topic echo /imu/data --once
ros2 run tf2_tools view_frames
```

### 故障排除

| 症狀（log 訊息） | 可能原因 | 處理方式 |
|---|---|---|
| `cannot connect to the RVR on /dev/ttyTHS1: ... No such file or directory` | 裝置不存在 | 確認接線與裝置名稱，用 `port:=` 指定 |
| `... Permission denied (add your user to the 'dialout' group ...)` | 權限不足 | 加入 `dialout` 後重新登入 |
| `cannot connect ...: no response to DID 0x13 CID 0x0d` | 機器人沒電、關機，或 UART 被其他程式占用 | 開機、充電；停止其他使用 UART 的程式；檢查 `nvgetty` |
| `hardware parameter 'ticks_per_revolution' is required` | URDF 沒有校正值 | 確認 `calibration_file` 路徑正確 |
| `no encoder data for more than 200 ms` | 串流中斷、機器人進入睡眠 | 檢查接線與電量；確認保活機制正常 |
| `serial I/O error: the RVR link is down` | 線路被拔除，或裝置消失 | 重新接線後重新啟動 launch |
| `RVR reported a motor fault; stopping` | 馬達故障（會鎖存） | 檢查機構與電池；需要重新啟動才會清除 |
| `RVR motor N stalled`（WARN） | 履帶卡住 | 移除障礙物；這只是警告 |
| `could not give the serial I/O thread SCHED_FIFO priority` | 沒有 rtprio 權限 | 見上方「即時排程」 |
| 從筆電看不到話題 | `ROS_DOMAIN_ID` 不一致 | 讓兩邊的值一致（預設為 10） |
| 節點能啟動，但彼此找不到 | 本機的 Zenoh 路由器沒有執行 | `systemctl status rmw-zenohd` |
| 只看得到一部分節點 | FastDDS 與 Zenoh 混用 | 讓每個行程的 `RMW_IMPLEMENTATION` 一致，再執行 `ros2 daemon stop` |
| 兩台主機之間的通訊異常 | ROS 套件版本不同 | 用 `check_ros_versions.sh` 比對兩台主機的版本 |
| `odom→base_link` 跳動、出現兩個發布者 | 手動啟動了第二個 EKF，或 `enable_odom_tf` 被覆寫 | 只透過 `use_ekf` 控制 |

## 二、舊版驅動、相關套件與授權

### 舊版驅動 `sphero_rvr_ros2`（即將退役）

位置：`ros2_ws/src/sphero_rvr_ros2`（獨立的 git repo，Python，`ament_python`）。

#### 架構

```mermaid
classDiagram
    class Sphero_RVRP_Node {
        <<rclpy Node>>
        -SpheroRvrAsync _rvr
        +cmd_vel_callback(Twist)
        +run()
        +rvr_init() async
        +setup_listener() async
        +sphero_handler(data)
        +check_if_need_to_send_msg(types) bool
        +sleep_handler() async
        +ros2_spin_once() async
    }
    class SpheroRvrAsync {
        <<內附的官方 Python SDK>>
    }
    Sphero_RVRP_Node --> SpheroRvrAsync
```

- 改寫自 `linorobot/sphero_rvr`，內附官方 Python SDK（`sphero_rvr_ros2/sphero_sdk/`）。
- 使用韌體的 RC drive slew 模式驅動，並直接轉發韌體的 `Locator`/`Velocity` 估測值。
- 參數名稱含空白，例如 `port ID`、`cmd_vel topic`。

#### 已知問題（新堆疊取代它的原因）

| 問題 | 說明 |
|---|---|
| 大小寫錯誤 | `sphero_handler` 用 `'locator'`、`'velocity'`、`'gyroscope'` 比對 SDK 的大寫服務名稱，所以里程計很可能從來沒有發布過；`'velocity'` 分支裡又讀取 `data['Velocity']` |
| 等待所有串流 | 要收到 5 種串流後才發布訊息，很脆弱 |
| 里程計來源 | 韌體融合的估測值是黑盒，延遲未知 |
| 授權 | 內附專有 SDK，無法公開散布 |
| 測試 | 沒有行為測試 |
| 框架名稱 | `Sphero_RVR+_*` 不符合 ROS 命名規則 |

#### 遷移對照

| 舊版 | 新版 |
|---|---|
| `ros2 run sphero_rvr_ros2 rvrp_node` | `ros2 launch sphero_rvr_bringup rvr.launch.py` |
| `sphero/odom/unfiltered` | `/odom`（輪式）或 `/odometry/filtered`（EKF） |
| `sphero/imu` | `/imu/data` |
| `/sphero/pose` | 移除，改用 `/odometry/filtered` |
| 參數 `port ID` | 啟動參數 `port`／硬體參數 `port` |
| 參數 `cmd_vel topic` | `/cmd_vel`，型別改為 `TwistStamped`（需要時在 launch 中 remap） |
| 框架 `Sphero_RVR+_*` | `base_link`、`imu_link`、`left_wheel_link`… |

#### 退役計畫（`retire-sphero-rvr-ros2`）

```mermaid
flowchart LR
    PRE["1.1 前提：<br/>驗證報告（9.6）通過"] --> SW["2.1 參考掃描腳本<br/>搜尋 sphero_rvr_ros2、rvrp_node、舊話題"]
    SW --> UPD["2.2 更新 launch、alias、腳本"]
    UPD --> MV["2.3 把 checkout 移出工作區<br/>（筆電與開發套件）<br/>清除 build/install，跑一次新堆疊"]
    MV --> DEL["2.4 刪除；colcon list 不再出現"]
    DEL --> DOC["3.1 README 遷移表（中英文）"]
```

在退役完成之前，舊套件仍然可以建置，可以作為回退方案；但兩者**不能同時執行**，因為它們會搶同一個 UART。

### `zed-ros2-wrapper`（選用）

- 位置：`ros2_ws/src/zed-ros2-wrapper`，用 `vcs import src < src/sphero_rvr/sphero_rvr.repos` 匯入工作區。需要 ZED SDK 與 CUDA。
- `sphero_rvr_description/model/whole_model.urdf.xacro`（`display.launch.py model:=platform`，以及 `use_camera` 為 `true` 時的 `rvr.launch.py`）使用其中 `zed_wrapper` 的 `zed_camera` 巨集。根節點是 `zed2i_camera_link`（相機底部的螺絲孔），以固定關節 `zed_2i_joint` 掛在 `base_link` 上的 `(0.08, 0, 0.142)`。這樣模型中的連結名稱就和 `zed_wrapper` 查詢的名稱一致。
- `rvr.launch.py` 預設會啟動相機（`use_camera:=true`）。相機位於機器人模型中，所以 `zed_wrapper` 不發布 TF；沒有安裝它時，請加上 `use_camera:=false`。
- 它不在 rosdep 中，所以 `rosdep install` 不會自動安裝；只用 `sphero_rvr.urdf.xacro`（RVR 本體，`use_camera:=false`）時不需要它。
- 先前使用的 `zed2i_ros2_description` 已經不再需要。

### 工作區中的其他套件

| 套件 | 與本專案的關係 |
|---|---|
| `zed-ros2-wrapper` | StereoLabs 官方 ZED ROS 2 驅動，提供相機影像與深度，是平台上的感測器來源；平台模型的 ZED 2i 也取自這裡（見上一節） |
| `orbis_slam` | 另一個專案（有自己的 OpenSpec 與 README），使用 ZED 進行 SLAM。它是 `/odometry/filtered` 與 TF 的潛在下游使用者；更改框架名稱時，要一併檢查它的設定 |
| `log/` | colcon 測試紀錄（`COLCON_IGNORE`） |

### 授權與法律注意事項

| 套件 | 授權 | 原因 |
|---|---|---|
| `sphero_rvr_core`、`sphero_rvr_hardware`、`sphero_rvr_bringup`、`sphero_rvr_teleop` | MIT | 沿用 Sphero 唯一的開源 RVR SDK（`sphero-sdk-microbit-makecode`）的授權 |
| `sphero_rvr_description` | GPLv3 | 衍生自 UIBK 的 GPLv3 模型 `ros-sphero-rvr` |

- Sphero 的 Python、Node 與 Arduino SDK 都是專有授權：**不能複製 SDK 程式碼，也不能 import 或依賴它**（`test_tool_never_imports_the_sphero_sdk` 會檢查這一點）。
- 本專案與 Sphero, Inc. 無關，也沒有獲得其背書；「Sphero」與「RVR」只用來描述相容性。商業用途請先向 Sphero 確認。

---

## 相關文章

- 主文章：[技術文件總覽](README.md)
- [通訊協定與核心函式庫](01-protocol-and-core.md)
- [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md)
- [驗證：測試策略與量測校正](03-verification.md)
