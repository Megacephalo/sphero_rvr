# 驗證：測試策略與量測校正

> 本文是 [技術文件總覽](README.md) 的補充文章：說明自動化測試的分層與做法，以及實機量測與校正工具。
>
> 其他補充文章：[通訊協定與核心函式庫](01-protocol-and-core.md) · [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md) · [部署、維運與舊版遷移](04-deployment-and-migration.md)

## 一、測試策略

本專案嚴格採用 TDD（RED → GREEN → REFACTOR）：每個 OpenSpec 需求情境至少要有一個自動化測試。根目錄 README 記載目前共有 **225 個自動化測試**（參數化測試展開後的數量），在 x86 開發機與 Jetson Orin 上都能通過。

### 測試金字塔

```mermaid
flowchart TB
    subgraph OPT["選擇性執行（需要實機，colcon test 不會執行）"]
        HIL["rvr_hil_smoke<br/>連線 · 串流 · --drive"]
        CHAR["rvr_characterise<br/>量測 · 校正 · 驗證報告"]
    end
    subgraph INT["整合測試"]
        LT["launch_testing：hardware:=mock 端到端<br/>test_rvr_mock_launch.py"]
        PTY["序列傳輸 vs. openpty 虛擬終端<br/>test_transport.cpp"]
        PL["pluginlib 從 URDF 載入外掛<br/>PluginExport.ResourceManagerLoadsThePluginFromUrdf"]
    end
    subgraph UNIT["單元測試（毫秒級，不需要硬體）"]
        GT["GoogleTest / GoogleMock<br/>core：bytes · encoding · decoding · tracker · commands · streams · client<br/>hardware：參數 · 生命週期 · 里程計 · IMU · 錯誤"]
        PY["pytest<br/>量測工具協定與校正 · bringup 參數 · chrony · URDF 結構與慣量"]
    end
    UNIT --> INT --> OPT
```

### 各層測試與工具

| 層級 | 檔案 | 工具 | 重點 |
|---|---|---|---|
| 位元組序 | `core/test/test_bytes.cpp` | GoogleTest | 大端序、讀超過結尾時不消耗位元組 |
| 編碼 | `core/test/test_encoding.cpp` | GoogleTest | 校驗和、跳脫、黃金 TX 封包 |
| 解碼 | `core/test/test_decoding.cpp` | GoogleTest | 任意切割、重新同步、三種錯誤計數、黃金 RX 封包 |
| 傳輸 | `core/test/test_transport.cpp` | GoogleTest + `openpty` | 對真實的 pty 做 raw 模式讀寫，測試裝置消失、權限錯誤 |
| 請求追蹤 | `core/test/test_request_tracker.cpp` | GoogleTest + `FakeClock` | 序號繞回、配對、逾時、fire-and-forget |
| 指令 | `core/test/test_commands.cpp` | GoogleTest | 每個建構函式的位元組、限幅、NaN、串流週期下限 |
| 串流 | `core/test/test_streams.cpp` | GoogleTest | 縮放、原始 int32、截斷、未設定的 token、`tick_delta` 繞回 |
| Client | `core/test/test_rvr_client.cpp` | GoogleMock + `FakeTransport` + `FakeClock` | 連線順序、失敗拆除、保活、睡眠通知、堵轉／故障、I/O 錯誤、即時優先權 |
| 硬體外掛 | `hardware/test/test_rvr_system_hardware.cpp` | GoogleTest + `FakeDevice` | 26 個案例，見下表 |
| 模型 | `description/test/test_model_*.py`、`test_display_launch.py` | pytest、`check_urdf` | 所有後端都能展開、名稱合規、前綴、慣量合理、正轉向前 |
| Bringup 設定 | `bringup/test/bringup/test_config.py` | pytest | 校正合併、TF 唯一擁有者、EKF 融合設定 |
| chrony | `bringup/test/bringup/test_chrony.py` | pytest | 用 `--print` 產生的設定內容 |
| 量測工具 | `bringup/test/characterise/*.py` | pytest | 協定、黃金封包、Link、Session、校正、懸空偵測、**不 import SDK** |
| 端到端 | `bringup/test/test_rvr_mock_launch.py` | `launch_testing`（逾時 90 s） | 見下方「Mock 端到端測試」 |

### 測試替身（Test Doubles）

```mermaid
classDiagram
    direction LR
    class Transport { <<interface>> }
    class Clock { <<interface>> }
    class RvrDevice { <<interface>> }
    class FakeTransport {
        push_rx(bytes)
        set_on_write(hook)
        written() / clear_written()
        fail_next_open()
        inject_io_error()
    }
    class FakeClock {
        advance(step)
        set(t)
    }
    class FakeDevice {
        FakeDeviceState（共用狀態）
    }
    Transport <|.. FakeTransport
    Clock <|.. FakeClock
    RvrDevice <|.. FakeDevice
    note for FakeTransport "on_write hook 可模擬機器人：\n解析收到的指令並 push_rx() 回應"
    note for FakeClock "起始時間在 epoch 之後 1000 s，\n避免 now - delta 下溢"
```

- `FakeTransport` 與 `FakeClock` 放在 `sphero_rvr_core/include/sphero_rvr_core/testing/`，屬於公開標頭，下游套件也可以使用。
- `FakeClock` 只有在呼叫 `advance()` 時才會前進，所以逾時、保活、資料過期等與時間有關的行為都能確定性地測試，不需要 `sleep`。
- 硬體外掛透過 `set_device_factory()` 注入 `FakeDevice`，完全不需要序列埠。

### 硬體外掛測試案例

| 類別 | 案例 |
|---|---|
| 參數 | `MissingTicksPerRevolutionFailsInit`、`OutOfRangeParameterFailsInit`、`DefaultsAreAppliedToTheDevice`、`WrongJointCountFailsInit`、`MissingSideParameterFailsInit`、`OutOfRangeIoThreadPriorityFailsInit` |
| 介面 | `ExportsTwoCommandAndFourteenStateInterfaces` |
| 生命週期 | `ConfigureFailsWhenRobotDoesNotRespond`、`ActivationLatchesThePositionOrigin`、`DeactivationStopsTheRobot`、`CleanupDisconnects` |
| 里程計 | `PositionIsAccumulatedFromTicks`、`VelocityUsesTheReceiveInterval`、`PositionAccumulatesAcrossCounterWrap`、`NoNewSampleKeepsPositionAndVelocity` |
| 指令 | `WriteConvertsRadiansPerSecondToMetresPerSecond`、`NonFiniteCommandIsSentAsZero` |
| 啟動 | `WaitingForTheFirstEncoderSampleIsNotAnError`、`NoFirstEncoderSampleWithinTheTimeoutIsAnError`、`FirstEncoderSampleAfterActivationIsThePositionOrigin` |
| 錯誤 | `StaleEncoderDataIsAnError`、`TransportErrorIsAnError`、`MotorFaultIsAnErrorAndStopsTheRobot`、`MotorStallIsNotAnError` |
| IMU | `ImuIsConvertedToSiUnitsInTheBaseFrame` |
| 即時排程 | `IoThreadPriorityIsPassedToTheDevice`、`IoThreadPriorityDefaultsToNormalScheduling`、`RefusedIoThreadPriorityIsNotFatal` |
| 外掛匯出 | `PluginExport.ResourceManagerLoadsThePluginFromUrdf` |

### Mock 端到端測試

`test_rvr_mock_launch.py` 用 `hardware:=mock` 啟動完整的 `rvr.launch.py`，依序檢查：

1. `test_1_all_controllers_become_active`：三個控制器都進入 active 狀態。
2. `test_2_constant_command_moves_the_odometry`：持續發送 `/cmd_vel` 時，`/odom` 會前進。
3. `test_3_wheels_stop_when_commands_stop`：停止發送指令後，輪子會停止（驗證 `cmd_vel_timeout`）。
4. `test_4_only_the_ekf_publishes_odom_tf`：只有 EKF 發布 `odom→base_link`。
5. `test_5_cmd_vel_accepts_only_timestamped_commands`：`/cmd_vel` 只接受 `TwistStamped`。
6. `test_6_late_commands_are_not_executed`：時間戳記過舊的指令不會被執行。

### 黃金封包的雙重驗證

```mermaid
flowchart LR
    ROBOT(("實機 RVR+")) <-->|"rvr_characterise --tap"| TAP["原始 TX/RX 紀錄"]
    TAP -->|"挑選並註記"| FIX[("core/test/fixtures/rvr_frames.txt<br/>20 個封包")]
    FIX --> CPP["C++：test_encoding / test_decoding"]
    FIX --> PYT["Python：test_golden_frames.py"]
```

RX 封包由機器人產生，是獨立的事實依據；TX 封包被機器人以 `success` 接受，證明編碼正確。兩套獨立實作用同一份資料測試，任何一邊出錯都會被抓到。

### 執行測試

```bash
cd ~/ros2_ws
colcon build --packages-up-to sphero_rvr_bringup
colcon test --packages-select sphero_rvr_core sphero_rvr_hardware sphero_rvr_bringup sphero_rvr_description
colcon test-result --verbose
```

只跑單一套件或單一測試：

```bash
colcon test --packages-select sphero_rvr_core --ctest-args -R test_sphero_rvr_core
./build/sphero_rvr_core/test_sphero_rvr_core --gtest_filter='*Tracker*'
colcon test --packages-select sphero_rvr_bringup --ctest-args -R test_characterise
python3 -m pytest src/sphero_rvr/sphero_rvr_bringup/test/characterise -k calibration   # 需先 source install/setup.bash
```

### 新增測試的慣例

- 測試名稱要描述預期行為，例如 `StaleEncoderDataIsAnError`、`test_tool_never_imports_the_sphero_sdk`。
- 修 bug 時，先寫一個能重現 bug 的失敗測試。
- 外部依賴（序列埠、時鐘、裝置）一律替換成假物件。需要實機的測試只能放在選擇性執行的工具裡。
- 絕不能為了讓測試通過而刪除、跳過或放寬測試。

## 二、量測與校正工具 rvr_characterise

位置：`sphero_rvr_bringup/tools/rvr_characterise/`，安裝成 Python 套件 `rvr_characterise`，執行檔是 `ros2 run sphero_rvr_bringup rvr_characterise`。

### 為什麼要有這個工具

依設計決策 D10，在 C++ client 完成之前就需要實機資料：編碼器方向、解析度、串流頻率、韌體逾時，以及黃金封包。所以這個工具用 Python 加上 `pyserial`，**自行實作一套最小的協定**，完全不依賴 Sphero SDK（有測試確保它不會 import SDK）。它的協定程式碼用與 C++ 相同的位元組向量測試，因此兩套實作可以互相佐證。協定本身見 [通訊協定與核心函式庫](01-protocol-and-core.md)。

`colcon test` 只會執行它的純函式測試，**絕不會**執行任何會操作硬體的指令。

### 模組與類別圖

```mermaid
classDiagram
    direction LR
    class cli {
        <<module>>
        +parser() ArgumentParser
        +main(argv) int
        +run_calibration(args) int
        +PROFILES
        straight() / out_and_back() / spin() / single_pulse()
    }
    class Session {
        -Link _link
        -Layout _layout
        -float _command_period = 0.05
        +record(duration, period_ms, csv_path, drive, command_timeout_ms) dict
        -_ok(build) Packet
    }
    class Link {
        -port
        -FrameDecoder _decoder
        -int _seq
        -tap
        +on_notification
        +send(build) Packet
        +poll(size) list~Packet~
        +request(build, timeout=0.5) Packet
    }
    class protocol {
        <<module>>
        Flag · Packet
        checksum() · escape() · unescape()
        encode() · parse_body() · error_name()
    }
    class FrameDecoder {
        +feed(data) list~Packet~
        +checksum_errors
        +framing_errors
    }
    class commands {
        <<module>>
        Addressing(nordic, st, source)
        wake · drive_tank_si · set_command_timeout
        configure_streaming · start/stop/clear_streaming
    }
    class streams {
        <<module>>
        Service · Layout · tick_delta()
        ENCODERS · IMU · LOCATOR
    }
    class CsvRecorder {
        +write(**row)
    }
    class calibration {
        <<module>>
        Estimate(value, stdev, trials)
        ticks_per_metre_from_out_and_back()
        ticks_per_revolution()
        effective_wheel_radius()
        wheel_separation()
        write_calibration()
        NotOnFloor
    }
    class analysis {
        <<module>>
        ticks_per_metre() · ticks_per_revolution()
        effective_separation() · unwrap_degrees()
    }
    class stats {
        <<module>>
        intervals(timestamps) dict
    }

    cli --> Session
    cli --> Link
    cli --> calibration
    Session --> Link
    Session --> streams
    Session --> commands
    Session --> CsvRecorder
    Session --> stats
    Link *-- FrameDecoder
    Link --> protocol
    commands --> protocol
    calibration --> analysis
```

與 C++ 版的差異：

| 項目 | C++ 驅動程式 | Python 量測工具 |
|---|---|---|
| IMU 串流服務 | Quaternion / Gyroscope / Accelerometer | `IMU`（`0x0001`，pitch/roll/yaw 歐拉角，°） |
| 槽位 | 1：IMU 三服務；2：Encoders | 1：IMU；2：Locator + Encoders |
| Locator | 不使用 | 用來當作距離的參考值 |
| 執行緒 | 背景 I/O 執行緒 | 單執行緒輪詢（`Link.poll()`） |
| 指令送出 | 依控制迴圈頻率 | 每 50 ms 一次（`command_period`） |

### 子指令

共用選項：`--port`（`/dev/ttyTHS1`）、`--baud`（115200）、`--nordic`（0x01）、`--st`（0x02）、`--source`（無）、`--tap FILE`（把原始 TX/RX 位元組附加寫入檔案，格式 `<時間> TX|RX <HEX>`，黃金封包就是這樣擷取的）。

| 子指令 | 會不會動 | 行為 |
|---|---|---|
| `probe` | 否 | 用指定的定址送出 `wake`，以 JSON 印出回應 |
| `record` | 否 | 靜止串流 `--seconds` 秒 |
| `straight` | **會** | 以 `--speed` 直線前進 `--drive-seconds` 秒 |
| `out-and-back` | **會** | 前進 `--drive-seconds` 秒，再後退相同時間 |
| `spin` | **會** | 原地逆時針旋轉（左 −v、右 +v） |
| `timeout-check` | **會** | 只送出一次驅動指令，然後停止送指令，用來觀察韌體逾時 |
| `calibrate` | 否（離線） | 從 CSV 計算校正值，寫入 YAML |

錄製類子指令的選項：`--csv`（必填）、`--period`（≥ 33）、`--seconds`（10）、`--speed`（0.2 m/s）、`--drive-seconds`（2.5）。

CSV 欄位：`host_time, left, right, loc_x, loc_y, yaw, decode_errors`，每收到一筆編碼器樣本寫一列。

### 錄製工作階段循序圖

```mermaid
sequenceDiagram
    autonumber
    participant CLI as cli.main()
    participant S as Session.record()
    participant L as Link
    participant R as RVR
    participant CSV as CsvRecorder

    CLI->>L: Link(serial.Serial(port, 115200), tap)
    CLI->>S: record(duration, period, csv, drive_profile)
    S->>L: request(wake) → 檢查 error == 0
    S->>L: request(set_command_timeout(250))
    S->>L: request(configure_streaming(1, [IMU]))
    S->>L: request(configure_streaming(2, [Locator, Encoders]))
    S->>L: request(start_streaming(period))
    loop 直到 duration 結束
        opt 有 drive profile 且到了下一個 50 ms
            S->>L: send(drive_tank_si(profile(t)))
        end
        S->>L: poll()
        R-->>L: 串流通知
        L->>S: on_notification(pkt)
        S->>CSV: write(host_time, left, right, loc_x, loc_y, yaw, decode_errors)
    end
    Note over S,R: finally：一定會執行
    S->>L: send(drive_tank_si(0, 0))
    S->>L: request(stop_streaming)
    S->>L: request(clear_streaming)
    S-->>CLI: {samples, interval 統計, decode/checksum/framing 錯誤數}
```

機器人回應錯誤碼時，會丟出 `CommandRejected`；沒有回應時，會丟出 `RequestTimeout`（`Link.request` 預設逾時 0.5 s）。

### 校正計算

```mermaid
flowchart TB
    OAB["out-and-back CSV（多個）"] --> TPM["ticks_per_metre_from_out_and_back()<br/>每次的去程與回程各算一個值<br/>參考距離 = Locator 位移 hypot(Δx, Δy)<br/>tpm = (|ΔL| + |ΔR|) / 2 / 距離"]
    TPM --> TPR["ticks_per_revolution()<br/>tpr = tpm × 2π × r_nominal"]
    STR["straight CSV:公尺（捲尺量測）"] --> RAD["effective_wheel_radius()<br/>rev = (|ΔL| + |ΔR|) / 2 / tpr<br/>r = 量測距離 / (2π × rev)"]
    TPR --> RAD
    SPIN["spin CSV:圈數（人工計數）"] --> GC{"_check_ground_contact()<br/>tick 推算的旋轉 > 90°<br/>但 IMU yaw 角速度始終 < 1°/s？"}
    GC -- 是 --> NF["NotOnFloor：結束碼 2<br/>（車體懸空）"]
    GC -- 否 --> SEP["wheel_separation()<br/>b = (d_R − d_L) / (2π × 圈數)"]
    TPM --> SEP
    TPR & RAD & SEP --> OUT["write_calibration(output)<br/>ticks_per_revolution · wheel_radius · wheel_separation<br/>以及各自的 trials / stdev"]
```

- 每個估計值都是 `Estimate(value, stdev, trials)`，也就是平均值、樣本標準差與試驗次數。
- 沒有提供 `--straight` 時，使用 `--wheel-radius`（0.033）；沒有提供 `--spin` 時，使用 `--wheel-separation`（0.18）。
- **懸空偵測**是為了避免台架測試的資料被誤當成地面校正資料：履帶空轉時，tick 顯示車體轉了好幾圈，但 IMU 完全沒有變化。

#### 使用範例

```bash
# 地面上（先確認周圍淨空！）
ros2 run sphero_rvr_bringup rvr_characterise out-and-back --csv oab1.csv
ros2 run sphero_rvr_bringup rvr_characterise straight --csv s1.csv --speed 0.2 --drive-seconds 10
ros2 run sphero_rvr_bringup rvr_characterise spin --csv spin1.csv --drive-seconds 6

# 離線計算（不需要機器人）
ros2 run sphero_rvr_bringup rvr_characterise calibrate \
  --out-and-back oab1.csv oab2.csv oab3.csv \
  --straight s1.csv:2.00 s2.csv:2.01 \
  --spin spin1.csv:2 \
  --output calibration.yaml
```

產生的檔案確認無誤後，複製到 `sphero_rvr_description/config/calibration.yaml` 並提交（task 9.2）。這份檔案怎麼被 URDF 與控制器使用，見 [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md) 的「共用校正檔」。

### 量測結果摘要（2026-11-28，車體懸空）

完整報告：`sphero_rvr_bringup/doc/characterisation.md`。

| 項目 | 結果 |
|---|---|
| 請求往返時間 | ≈ 5 ms |
| 校驗和／訊框錯誤 | 0 / 0 |
| 串流週期 | 以 ≈ 20.4 ms 為單位量化，最少 2 個單位；請求 33 ms → 實際 40.8 ms（24.5 Hz） |
| 接收抖動 | ±0.5 ms |
| `CoreTime` | 恆為 0，無法使用 |
| 編碼器方向 | 前進時兩邊都遞增，不需要翻轉正負號；靜止雜訊 ±4 ticks |
| 每公尺 tick 數 | **7767.7 ± 5.3**（0.07%，以 Locator 為參考，6 段行程） |
| 左右比 | 0.988–0.998（左邊大約少 0.6%） |
| 往返誤差 | 單程的 0.4%（上限 2%） |
| 韌體逾時 | 250 ms 逾時加上減速，約 **400 ms** 內停止，滑行 335 ticks（4.3 cm） |

尚未完成（需要放在地面上量測）：有效輪距、直線精度（task 9.3）、航向精度（task 9.4）。

---

## 相關文章

- 主文章：[技術文件總覽](README.md)
- [通訊協定與核心函式庫](01-protocol-and-core.md)
- [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md)
- [部署、維運與舊版遷移](04-deployment-and-migration.md)
