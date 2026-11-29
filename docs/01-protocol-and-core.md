# 通訊協定與核心函式庫

> 本文是 [技術文件總覽](README.md) 的補充文章：說明線路上的 Sphero API v2 協定，以及實作它的 C++ 核心函式庫。
>
> 其他補充文章：[ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md) · [驗證：測試策略與量測校正](03-verification.md) · [部署、維運與舊版遷移](04-deployment-and-migration.md)

## 一、Sphero API v2 序列協定

實作位置：`sphero_rvr_core/include/sphero_rvr_core/protocol.hpp`、`src/protocol.cpp`、`bytes.hpp`、`commands.hpp`、`streams.hpp`。
Python 版的對應實作在 `sphero_rvr_bringup/tools/rvr_characterise/protocol.py`，兩者用同一組位元組測試向量互相驗證。

### 訊框（Frame）結構

線路上每個封包都包在 SOP／EOP 之間，內容是**跳脫過的**本體（body），本體最後一個位元組是校驗和：

```
┌──────┬──────────────────────────────────────────────────────────────┬──────┐
│ SOP  │                 escape( body ‖ checksum )                    │ EOP  │
│ 0x8D │                                                              │ 0xD8 │
└──────┴──────────────────────────────────────────────────────────────┴──────┘
```

未跳脫的本體依旗標決定有哪些欄位：

| 順序 | 欄位 | 長度 | 何時出現 | 說明 |
|---|---|---|---|---|
| 1 | `flags` | 1 | 一定有 | 見下方旗標表 |
| 2 | `target` | 1 | `flags & 0x10` | 目標處理器：`0x01` Nordic、`0x02` ST |
| 3 | `source` | 1 | `flags & 0x20` | 來源（機器人回應時會帶上） |
| 4 | `did` | 1 | 一定有 | Device ID（指令群組） |
| 5 | `cid` | 1 | 一定有 | Command ID |
| 6 | `seq` | 1 | 一定有 | 序號，用來配對請求與回應 |
| 7 | `error` | 1 | `flags & 0x01`（回應） | 錯誤碼，0 = success |
| 8 | `payload` | N | — | 大端序（big-endian）資料 |
| 9 | `checksum` | 1 | 一定有 | 見下方「校驗和（Checksum）」 |

#### 旗標位元

| 位元 | 常數 | 意義 |
|---|---|---|
| `0x01` | `kIsResponse` | 這是回應封包（含 `error` 欄位） |
| `0x02` | `kRequestsResponse` | 要求對方回應 |
| `0x04` | `kRequestsResponseIfError` | 只有出錯時才要求回應 |
| `0x08` | `kIsActivity` | 視為使用者活動，會重設機器人的閒置睡眠計時器 |
| `0x10` | `kHasTarget` | 本體含 `target` 位元組 |
| `0x20` | `kHasSource` | 本體含 `source` 位元組 |
| `0x80` | `kHasMoreFlags` | 擴充旗標，**本實作不支援**，解析時視為 header 錯誤 |

驅動程式送出的每個指令旗標都是 `0x1A` = `RequestsResponse | IsActivity | HasTarget`，不帶 `source`。這個定址方式是 2026-11-28 量測時決定的：SDK 風格（`0x01`/`0x02`）與 MakeCode 風格（`0x11`/`0x12` 加 source `0x01`）機器人都接受，最後選擇較簡單的前者。

### 位元組跳脫（Escaping）

本體與校驗和中如果出現 SOP、EOP 或 ESC，要換成兩個位元組：

| 原始位元組 | 跳脫後 |
|---|---|
| `0x8D`（SOP） | `0xAB 0x05` |
| `0xD8`（EOP） | `0xAB 0x50` |
| `0xAB`（ESC） | `0xAB 0x23` |

解跳脫時，如果 `0xAB` 出現在結尾，或後面接的不是上面三個值之一，就回傳 `ErrorCode::kFraming`。

> **注意：** 校驗和是對**未跳脫**的本體計算，算完後再和本體一起跳脫。所以校驗和本身也可能被跳脫（例如校驗和剛好是 `0xD8` 時）。

### 校驗和（Checksum）

Sphero API v2 **沒有使用 CRC**，用的是 8 位元「和的一補數」（one's-complement of the low byte of the sum）：

```
checksum = ~( Σ body[i] ) & 0xFF
```

驗證方式：把本體與校驗和一起加總，低 8 位元必須是 `0xFF`，因為 `x + ~x = 0xFF`。

```mermaid
flowchart TB
    subgraph ENC["編碼：protocol::encode()"]
        direction TB
        E1["body_of(packet)<br/>flags · target? · source? · did · cid · seq · error? · payload"] --> E2["sum = Σ body[i]<br/>（unsigned 累加）"]
        E2 --> E3["checksum = ~sum & 0xFF"]
        E3 --> E4["body.push_back(checksum)"]
        E4 --> E5["escaped = escape(body)"]
        E5 --> E6["frame = 0x8D ‖ escaped ‖ 0xD8"]
    end
    subgraph DEC["驗證：FrameDecoder::finish()"]
        direction TB
        D1["buffer（SOP 與 EOP 之間的位元組）"] --> D2{"unescape() 成功<br/>且長度 ≥ 5？"}
        D2 -- 否 --> DF["framing_errors++<br/>丟棄"]
        D2 -- 是 --> D3["sum = Σ bytes[i]<br/>（含校驗和）"]
        D3 --> D4{"(sum & 0xFF) == 0xFF？"}
        D4 -- 否 --> DC["checksum_errors++<br/>丟棄"]
        D4 -- 是 --> D5{"parse_body() 成功？"}
        D5 -- 否 --> DH["header_errors++<br/>丟棄"]
        D5 -- 是 --> D6["輸出 Packet"]
    end
```

#### 計算範例一：`wake` 指令（不需跳脫）

黃金封包 `TX wake`：`8D 1A 01 13 0D 00 C4 D8`

| 欄位 | flags | target | did | cid | seq | checksum |
|---|---|---|---|---|---|---|
| 值 | `1A` | `01`（Nordic） | `13`（Power） | `0D`（Wake） | `00` | `C4` |

```
sum      = 0x1A + 0x01 + 0x13 + 0x0D + 0x00 = 0x3B
checksum = ~0x3B & 0xFF = 0xC4      ✓
驗證：     0x3B + 0xC4 = 0xFF       ✓
```

#### 計算範例二：`wake` 的回應

黃金封包 `RX wake_response`：`8D 29 01 13 0D 00 00 B5 D8`

- `flags = 0x29` = `IsResponse | IsActivity | HasSource`，所以第二個位元組是 `source = 0x01`，而不是 target
- `error = 0x00`（success）
- `sum = 0x29 + 0x01 + 0x13 + 0x0D + 0x00 + 0x00 = 0x4A`，`~0x4A = 0xB5` ✓

#### 計算範例三：需要跳脫

黃金封包 `TX drive_tank_si_escaped`：`8D 1A 02 16 32 AB 05 00 00 00 00 00 00 00 00 0E D8`

- `seq = 0x8D` 剛好等於 SOP，所以在線上寫成 `AB 05`
- payload 是兩個 `float32` 的 0.0（8 個 `00`）
- 校驗和以**未跳脫**的 `seq = 0x8D` 計算：`0x1A + 0x02 + 0x16 + 0x32 + 0x8D = 0xF1`，`~0xF1 = 0x0E` ✓

### 增量式訊框解碼器狀態機

`protocol::FrameDecoder` 可以接受任意切割方式的位元組流（例如一次 1 byte，或一次 512 bytes），每個合法封包只輸出一次，遇到錯誤時會在下一個 SOP 重新同步。

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Idle : 非 SOP 位元組（忽略）
    Idle --> InFrame : SOP 0x8D / buffer.clear()
    InFrame --> InFrame : 一般位元組 / buffer.push_back()
    InFrame --> InFrame : SOP 0x8D / framing_errors++，buffer.clear()（重新同步）
    InFrame --> Idle : buffer 超過 max_frame_length（512）/ framing_errors++
    InFrame --> Finish : EOP 0xD8
    Finish --> Idle : 解跳脫 → 校驗和 → 解析 header<br/>成功則輸出 Packet，失敗則累加對應錯誤計數
```

三種錯誤計數（`framing_errors()`、`checksum_errors()`、`header_errors()`）分開累計，`RvrClient` 會把它們反映到診斷資訊中。實機量測期間，三種錯誤計數都是 0。

### 使用中的指令

由 `sphero_rvr_core/commands.hpp` 的建構函式產生，全部使用旗標 `0x1A`：

| 指令 | target | DID | CID | Payload | 用途 |
|---|---|---|---|---|---|
| `wake()` | `0x01` | `0x13` Power | `0x0D` | — | 喚醒；也作為每秒一次的保活訊號 |
| `set_command_timeout(ms)` | `0x02` | `0x16` Drive | `0x22` | `u16` ms | 韌體看門狗，預設 250 ms |
| `enable_motor_stall_notify(b)` | `0x02` | `0x16` | `0x25` | `u8` | 啟用馬達堵轉通知 |
| `enable_motor_fault_notify(b)` | `0x02` | `0x16` | `0x27` | `u8` | 啟用馬達故障通知 |
| `drive_tank_si(l, r, max)` | `0x02` | `0x16` | `0x32` | `f32` 左, `f32` 右（m/s） | 履帶速度；會限制在 ±max，NaN/Inf 轉成 0 |
| `configure_streaming(token, svcs)` | `0x02` | `0x18` Sensor | `0x39` | `u8` token，接著每個服務 `u16` id + `u8` 0x02 | 設定串流槽位 |
| `start_streaming(ms)` | `0x02` | `0x18` | `0x3A` | `u16` ms | 開始串流，ms 必須 ≥ 33，否則回傳 `kInvalidArgument` |
| `stop_streaming()` | `0x02` | `0x18` | `0x3B` | — | 停止串流 |
| `clear_streaming()` | `0x02` | `0x18` | `0x3C` | — | 清除槽位設定 |

#### 機器人主動送出的通知

| 通知 | DID | CID | Payload | 驅動程式的處理方式 |
|---|---|---|---|---|
| 串流資料 | `0x18` | `0x3D` | `u8` token + 各服務資料 | 解碼後更新 `Snapshot` |
| 即將睡眠 / 已睡眠 | `0x13` | `0x19` / `0x1A` | — | 設定 `wake_requested_`，I/O 執行緒會補送 `wake` |
| 馬達堵轉 | `0x16` | `0x26` | `u8` motor, `u8` triggered | 更新 `stalled[motor]`，呼叫回呼函式（只發警告，不算錯誤） |
| 馬達故障 | `0x16` | `0x28` | `u8` is_fault | 設定 `motor_fault`（只會鎖存，不會自動清除），`read()` 會回報錯誤並停車 |

#### 回應錯誤碼

`protocol::error_name()`：

| 碼 | 名稱 | 碼 | 名稱 |
|---|---|---|---|
| 0 | `success` | 6 | `failed` |
| 1 | `bad_did` | 7 | `bad_data_value` |
| 2 | `bad_cid` | 8 | `busy` |
| 3 | `not_yet_implemented` | 9 | `bad_tid` |
| 4 | `restricted` | 10 | `target_unavailable` |
| 5 | `bad_data_length` | 其他 | `unknown(0xNN)` |

### 串流資料格式

每個串流服務的每個欄位都是 32 位元。縮放欄位把 `[0, 2³²−1]` 線性對應到 `[min, max]`；原始欄位（編碼器）直接當成二補數 int32：

```
value = min + (raw_u32 / 4294967295.0) × (max − min)
```

| 服務 | ID | 欄位數 | 範圍 | 型別 | 單位 |
|---|---|---|---|---|---|
| Quaternion | `0x0000` | 4（w, x, y, z） | −1 … 1 | 縮放 | — |
| Accelerometer | `0x0002` | 3 | −16 … 16 | 縮放 | g |
| Gyroscope | `0x0004` | 3 | −2000 … 2000 | 縮放 | °/s |
| Locator | `0x0006` | 2 | −16000 … 16000 | 縮放 | m（僅診斷用） |
| Encoders | `0x000B` | 2（左, 右） | — | 原始 int32 | tick |

驅動程式使用的標準槽位配置（`streams::Layout::standard()`）：

| Token（槽位） | 服務順序 | 每筆 payload 長度 |
|---|---|---|
| 1 | Quaternion, Gyroscope, Accelerometer | 1 + 40 bytes |
| 2 | Encoders | 1 + 8 bytes |

> 為什麼不串流 `CoreTime`？在測試的 RVR+ 韌體上，它永遠是一個值為 0 的 32 位元字，而且啟用它會讓送達頻率從 40.8 ms 降到 61.4 ms。因此所有樣本都以**主機收到的單調時鐘時間**為時戳。

#### 編碼器繞回

計數器是 int32，`streams::tick_delta()` 先轉成 `uint32_t` 相減，再轉回 `int32_t`，所以跨越 `INT32_MAX → INT32_MIN` 時差值仍然正確：

```cpp
int32_t tick_delta(int32_t old_ticks, int32_t new_ticks) {
  return static_cast<int32_t>(static_cast<uint32_t>(new_ticks) - static_cast<uint32_t>(old_ticks));
}
```

### 黃金封包（Golden Frames）

`sphero_rvr_core/test/fixtures/rvr_frames.txt` 收錄了 2026-11-28 由 `rvr_characterise` 從實機擷取的 20 個封包，格式為 `<方向> <名稱> <hex>`：

- **RX**（機器人送出）：本身就是獨立的事實依據，用來驗證解碼器。
- **TX**（主機送出）：機器人以 `success` 接受，證明主機的編碼正確。
- 包含真實的跳脫案例：`drive_tank_si_escaped`、`streaming_data_token1_escaped`、`streaming_data_token2_escaped`。

C++ 的 `test_encoding.cpp`／`test_decoding.cpp` 與 Python 的 `test_golden_frames.py` 都使用同一份檔案。

### 位元組序工具

`ByteWriter`／`ByteReader`（`bytes.hpp`）負責大端序的 `u8/u16/u32/i8/i16/i32/f32`。`ByteReader` 讀取超出範圍時回傳 `kOutOfRange`，**而且不會消耗任何位元組**，所以呼叫端可以安全地重試或放棄。

## 二、核心函式庫 sphero_rvr_core

不依賴 ROS 的 C++17 靜態函式庫。`CMakeLists.txt` 只用 `ament_cmake` 建置與匯出 target，執行期只依賴 `Threads::Threads`。編譯選項為 `-Wall -Wextra -Wpedantic -Werror`。

### 檔案一覽

| 標頭檔 | 內容 |
|---|---|
| `result.hpp` | `Result<T>`、`Status`、`Error`、`ErrorCode`，公開 API 不丟出例外 |
| `bytes.hpp` | `ByteWriter`、`ByteReader`（大端序） |
| `clock.hpp` | `Clock` 介面、`SteadyClock`、`TimePoint` |
| `transport.hpp` | `Transport` 介面 |
| `serial_transport.hpp` | `PosixSerialTransport`、`SerialConfig` |
| `protocol.hpp` | `Packet`、`checksum`、`escape`/`unescape`、`encode`、`parse_body`、`FrameDecoder` |
| `request_tracker.hpp` | `RequestTracker`（序號配置與回應配對） |
| `commands.hpp` | 指令建構函式與 DID/CID 常數 |
| `streams.hpp` | `Service`、`Layout`、`EncoderTicks`、`ImuData`、`StreamSample`、`tick_delta` |
| `rvr_client.hpp` | `RvrClient`、`ClientConfig`、`Snapshot` |
| `testing/fake_clock.hpp` | `FakeClock`（測試用，只有呼叫 `advance()` 才會前進） |
| `testing/fake_transport.hpp` | `FakeTransport`（測試用，記憶體內傳輸，可用 hook 模擬機器人） |

另外還有一個執行檔 `tools/rvr_hil_smoke.cpp`，是選擇性執行的實機冒煙測試，見 [部署、維運與舊版遷移](04-deployment-and-migration.md) 的「HIL 冒煙測試」。

### 類別圖

```mermaid
classDiagram
    direction TB

    class Transport {
        <<interface>>
        +open() Status
        +close() void
        +is_open() bool
        +write(data) Status
        +read(timeout) Result~bytes~
    }
    class PosixSerialTransport {
        -SerialConfig config_
        -int fd_
        +open() Status
        +write(data) Status
        +read(timeout) Result~bytes~
    }
    class FakeTransport {
        <<testing>>
        +push_rx(bytes)
        +written() bytes
        +clear_written()
        +set_on_write(hook)
        +fail_next_open(fail)
        +inject_io_error()
    }
    class SerialConfig {
        +string device = "/dev/ttyTHS1"
        +int baud_rate = 115200
    }

    class Clock {
        <<interface>>
        +now() TimePoint
    }
    class SteadyClock
    class FakeClock {
        <<testing>>
        +advance(step)
        +set(t)
    }

    class Packet {
        +uint8 flags
        +optional~uint8~ target
        +optional~uint8~ source
        +uint8 did
        +uint8 cid
        +uint8 seq
        +optional~uint8~ error
        +vector~uint8~ payload
        +is_response() bool
    }
    class FrameDecoder {
        -bool in_frame_
        -vector~uint8~ buffer_
        +feed(data) vector~Packet~
        +checksum_errors() size_t
        +framing_errors() size_t
        +header_errors() size_t
    }

    class RequestTracker {
        -array~Slot,256~ slots_
        -uint8 next_
        +begin(did, cid, deadline, fire_and_forget) Result~uint8~
        +complete(response) bool
        +expire(now) void
        +take(seq) optional~Result~Packet~~
        +cancel(seq) void
        +pending() size_t
    }

    class Service {
        +uint16 id
        +uint8 field_count
        +bool raw_int32
        +double min
        +double max
        +byte_count() size_t
    }
    class Layout {
        -map~uint8, vector~Service~~ slots_
        +standard()$ Layout
        +decode(notification) Result~StreamSample~
    }
    class StreamSample {
        +optional~EncoderTicks~ encoders
        +optional~ImuData~ imu
        +optional~array~ locator_m
    }

    class ClientConfig {
        +ms request_timeout = 250
        +uint16 command_timeout_ms = 250
        +uint16 stream_period_ms = 33
        +float max_speed_mps = 1.5
        +ms keep_alive = 1000
        +ms read_timeout = 10
        +int io_thread_priority = 0
    }
    class Snapshot {
        +optional~TimedTicks~ latest
        +optional~TimedTicks~ previous
        +optional~TimedImu~ imu
        +uint64 encoder_samples
        +optional~double~ median_interval_s
        +array~bool,2~ stalled
        +bool motor_fault
        +bool io_error
        +size_t decode_errors
    }
    class RvrClient {
        -Transport& transport_
        -const Clock& clock_
        -thread io_thread_
        -RequestTracker tracker_
        -Snapshot state_
        +connect() Status
        +disconnect() void
        +connected() bool
        +drive_tank_si(left, right) Status
        +request(command) Result~Packet~
        +snapshot() Snapshot
        +on_motor_stall(handler)
        +on_motor_fault(handler)
        +io_thread_realtime() bool
        -io_loop()
        -handle(packet)
        -handle_notification(packet)
    }

    Transport <|.. PosixSerialTransport
    Transport <|.. FakeTransport
    PosixSerialTransport *-- SerialConfig
    Clock <|.. SteadyClock
    Clock <|.. FakeClock
    RvrClient o-- Transport : 參考（不擁有）
    RvrClient o-- Clock : 參考（不擁有）
    RvrClient *-- ClientConfig
    RvrClient *-- RequestTracker
    RvrClient *-- Layout
    RvrClient *-- Snapshot
    RvrClient ..> FrameDecoder : io_loop 內建立
    FrameDecoder ..> Packet : 產生
    RequestTracker ..> Packet : 配對
    Layout *-- Service
    Layout ..> StreamSample : 產生
```

設計重點：

- **依賴注入**：`RvrClient` 只持有 `Transport&` 與 `const Clock&` 的參考，生命週期由呼叫端管理。正式環境由 `sphero_rvr_hardware` 的 `SerialDevice` 同時擁有三者，測試則換成 `FakeTransport` 與 `FakeClock`。
- **不丟例外**：所有可能失敗的操作都回傳 `Result<T>` 或 `Status`（即 `Result<std::monostate>`）。這點很重要，因為例外不能穿越 ros2_control 外掛的邊界。
- **`Packet` 是純資料**：編碼與解析是自由函式，方便用黃金向量測試。

### 錯誤模型

```mermaid
classDiagram
    class ErrorCode {
        <<enumeration>>
        kOutOfRange
        kInvalidArgument
        kFraming
        kChecksum
        kUnsupportedHeader
        kTimeout
        kDevice
        kIo
        kNotFound
        kPermissionDenied
        kNotConnected
    }
    class Error {
        +ErrorCode code
        +string message
    }
    class Result~T~ {
        -variant~T, Error~ data_
        +ok() bool
        +value() T
        +error() Error
    }
    Error --> ErrorCode
    Result~T~ --> Error
```

| ErrorCode | 典型來源 |
|---|---|
| `kNotFound` | 序列埠裝置不存在（`ENOENT`） |
| `kPermissionDenied` | 沒有存取權限，訊息會提示把使用者加入 `dialout` 群組 |
| `kIo` | `poll`/`read`/`write` 失敗、裝置被拔除；傳輸會自動關閉 |
| `kTimeout` | 請求在 `request_timeout`（250 ms）內沒有收到回應 |
| `kDevice` | 機器人回應的錯誤碼不是 0，訊息格式如 `DID 0x18 CID 0x3a: bad_data_value` |
| `kNotConnected` | 尚未連線、I/O 執行緒已停止，或傳輸未開啟 |
| `kInvalidArgument` | 串流週期 < 33 ms、`io_thread_priority` 不在 0–99、不支援的 baud rate |
| `kOutOfRange` | 256 個序號全被占用、`ByteReader` 讀超過結尾、串流封包被截斷 |

### `PosixSerialTransport`

- 以 `O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC` 開啟裝置，再以 `cfmakeraw` 設成 raw 8N1，關閉 `CRTSCTS` 與 `IXON/IXOFF`，設定 `VMIN = VTIME = 0`，最後 `tcflush`。
- 支援的 baud rate：9600、19200、38400、57600、115200、230400、460800、921600。
- `write()`：遇到 `EAGAIN`/`EINTR` 時用 `poll(POLLOUT, 100 ms)` 等待；一定要寫完全部位元組，否則回傳錯誤並關閉。
- `read(timeout)`：以 `poll(POLLIN, timeout)` 等待，最多讀取 512 bytes。**逾時回傳空的 vector，不算錯誤**；`POLLERR`、`POLLNVAL` 或 `read()==0`（裝置消失）則回傳 `kIo` 並關閉傳輸。

### `RequestTracker`：序號與回應配對

256 個槽位，以 `seq` 為索引。`begin()` 從上一個序號往後找第一個空位，到 255 之後繞回 0。

```mermaid
stateDiagram-v2
    [*] --> Free
    Free --> Pending : begin(did, cid, deadline)
    Pending --> Done : complete(response)<br/>did/cid 相符，error==0 → Ok(packet)
    Pending --> Done : complete(response)<br/>error≠0 → Error(kDevice)
    Pending --> Done : expire(now ≥ deadline) → Error(kTimeout)
    Done --> Free : take(seq) 取出結果
    Pending --> Free : cancel(seq)
    Pending --> Free : fire_and_forget 且收到回應或逾時<br/>（不保留結果）
```

- **fire-and-forget**（`drive_tank_si`、保活用的 `wake`）：槽位仍然會占用，好讓回應能被正確「吃掉」，但不保留結果，收到回應或逾時就自動釋放。
- `complete()` 會檢查 `(did, cid, seq)` 三者都相符，避免延遲到達的舊回應被配對到重新使用的序號上。
- 這個類別本身**不是執行緒安全的**，`RvrClient` 用 `tracker_mutex_` 保護它。

### `RvrClient` 執行緒模型

```mermaid
flowchart LR
    subgraph Caller["呼叫端執行緒（controller_manager / 生命週期回呼）"]
        C1["connect() / disconnect()"]
        C2["request()：阻塞等待"]
        C3["drive_tank_si()：不阻塞"]
        C4["snapshot()：只複製"]
    end
    subgraph IO["I/O 執行緒 io_loop()<br/>可設 SCHED_FIFO 1–99"]
        L1["transport.read(10 ms)"] --> L2["decoder.feed()"]
        L2 --> L3["handle()：回應 → tracker.complete<br/>通知 → handle_notification"]
        L3 --> L4["tracker.expire(now)<br/>tracker_cv.notify_all()"]
        L4 --> L5{"閒置 ≥ 1 s<br/>或 wake_requested？"}
        L5 -- 是 --> L6["send(wake, fire_and_forget)"]
        L5 -- 否 --> L1
        L6 --> L1
    end
    WM[("write_mutex_<br/>序列化所有寫入")]
    TM[("tracker_mutex_ + tracker_cv_")]
    SM[("state_mutex_<br/>Snapshot")]

    C2 --> TM
    C3 --> WM
    L6 --> WM
    C4 --> SM
    L3 --> SM
    L3 --> TM
```

| 互斥鎖 | 保護對象 | 持有時間 |
|---|---|---|
| `write_mutex_` | `transport_.write()`、`last_send_` | 一次寫入（115200 baud 下約 1 ms／11 bytes） |
| `tracker_mutex_` | `tracker_`；搭配 `tracker_cv_` 喚醒等待中的 `request()` | 很短 |
| `state_mutex_` | `state_`（Snapshot）、`intervals_`、回呼函式 | 只用來複製；回呼函式**在鎖外**呼叫 |

規則：

- 所有序列埠**讀取**只在 I/O 執行緒進行，所以 `snapshot()` 永遠不會等待序列 I/O。
- `request()` 在 `tracker_cv_` 上每 10 ms（`read_timeout`）醒來檢查一次結果。如果 I/O 執行緒已停止，回傳 `kNotConnected`。
- 保活：距離上次送出指令超過 `keep_alive`（1 s），或收到即將睡眠／已睡眠通知時，I/O 執行緒會送出一個 fire-and-forget 的 `wake`。
- 即時排程：`io_thread_priority > 0` 時呼叫 `pthread_setschedparam(SCHED_FIFO)`。如果被拒絕（`EPERM`，通常是因為沒有 rtprio 限額）**不會視為錯誤**，執行緒會繼續以 `SCHED_OTHER` 執行，可用 `io_thread_realtime()` 查詢實際結果。

### 循序圖：`connect()`

```mermaid
sequenceDiagram
    autonumber
    participant HW as 呼叫端<br/>（on_configure）
    participant C as RvrClient
    participant T as Transport
    participant IO as I/O 執行緒
    participant R as RVR

    HW->>C: connect()
    C->>C: 檢查 io_thread_priority 0–99
    C->>T: open()
    T-->>C: Ok
    C->>C: 重設 Snapshot
    C->>IO: 啟動 io_loop()（選擇性設定 SCHED_FIFO）
    loop 依序：wake → set_command_timeout(250) → enable_stall_notify → enable_fault_notify → configure_streaming(1, IMU) → configure_streaming(2, Encoders) → start_streaming(33)
        C->>C: tracker.begin() 配置 seq
        C->>T: write(encode(cmd))
        T->>R: 位元組
        R-->>T: 回應封包
        IO->>T: read(10 ms)
        IO->>IO: decoder.feed() → tracker.complete()
        IO-->>C: tracker_cv.notify_all()
        C->>C: tracker.take(seq) → Ok / Error
        alt 任一步失敗
            C->>IO: stop_io_thread()
            C->>T: close()
            C-->>HW: Error（全部拆除）
        end
    end
    C->>C: connected_ = true
    C-->>HW: Ok
    loop 每 ≈ 40.8 ms
        R-->>IO: 串流通知（token 1 IMU / token 2 Encoders）
        IO->>IO: Layout.decode() → 更新 Snapshot
    end
```

實機量測的連線時間是 23–32 ms，單次請求往返約 5 ms。

### 循序圖：驅動與斷線

```mermaid
sequenceDiagram
    autonumber
    participant HW as 呼叫端
    participant C as RvrClient
    participant TR as RequestTracker
    participant T as Transport
    participant IO as I/O 執行緒
    participant R as RVR

    Note over HW,R: 驅動（每次 write()，50 Hz）
    HW->>C: drive_tank_si(l, r)
    C->>C: 若未連線則回傳 kNotConnected
    C->>TR: begin(0x16, 0x32, now+250ms, fire_and_forget=true)
    C->>T: write(encode(drive))（持有 write_mutex_）
    C-->>HW: Ok（不等待回應）
    R-->>IO: 回應
    IO->>TR: complete()（fire-and-forget → 直接釋放槽位）

    Note over HW,R: 斷線
    HW->>C: disconnect()
    C->>C: connected_ = false
    C->>T: drive_tank_si(0, 0)（fire-and-forget）
    C->>R: request(stop_streaming)
    C->>R: request(clear_streaming)
    C->>IO: stop_io_thread()（running_ = false，join）
    C->>T: close()
```

### 循序圖：通知處理

```mermaid
sequenceDiagram
    participant R as RVR
    participant IO as I/O 執行緒
    participant L as Layout
    participant S as Snapshot（state_mutex_）
    participant H as 使用者回呼

    R-->>IO: DID 0x18 CID 0x3D（串流資料）
    IO->>L: decode(packet)
    alt 解碼失敗
        IO->>S: decode_errors++
    else 含 Encoders
        IO->>S: previous = latest，記錄間隔（最多 32 筆）並更新中位數
        IO->>S: latest = {ticks, now}，encoder_samples++
    else 含 IMU
        IO->>S: imu = {data, now}
    end

    R-->>IO: DID 0x13 CID 0x19/0x1A（即將睡眠 / 已睡眠）
    IO->>IO: wake_requested_ = true → 下一輪送出 wake

    R-->>IO: DID 0x16 CID 0x26（堵轉 motor, triggered）
    IO->>S: stalled[motor] = triggered
    IO->>H: stall_handler(motor, triggered)（在鎖外呼叫）

    R-->>IO: DID 0x16 CID 0x28（故障 is_fault）
    IO->>S: motor_fault |= is_fault（鎖存）
    IO->>H: fault_handler(is_fault)

    Note over IO,S: transport.read() 失敗時：io_error = true，running_ = false，喚醒所有等待中的 request()
```

`Snapshot::median_interval_s` 是最近 32 次編碼器樣本間隔的中位數，用於診斷與 HIL 冒煙測試，實測約 40.0–40.8 ms。

### 擴充指南：新增一個指令

以新增 LED 指令為例，依 TDD 流程進行：

1. **先寫 OpenSpec 變更**，在 `rvr-serial-protocol`／`rvr-client` 規格中加入需求情境（scenario）。
2. **RED**：在 `test/test_commands.cpp` 寫測試，斷言 `commands::xxx()` 產生的位元組。最好先用 `rvr_characterise --tap` 從實機擷取真實封包，加入 `test/fixtures/rvr_frames.txt`。
3. **GREEN**：在 `commands.hpp` 加入 DID/CID 常數與建構函式宣告，在 `commands.cpp` 用 `command(target, did, cid, payload)` 實作。
4. 如果是需要回應的設定指令，呼叫 `RvrClient::request()`；如果是高頻指令，比照 `drive_tank_si` 改用 fire-and-forget 的 `send()`。
5. 如果會產生新的通知，在 `RvrClient::handle_notification()` 加入分支，必要時擴充 `Snapshot`。
6. 同步更新本文第一部分的「使用中的指令」表，以及第二部分的「類別圖」。

> core **絕對不能**引入 ROS 標頭（設計決策 D1）。如果需要 ROS 型別，請放在 `sphero_rvr_hardware`。

---

## 相關文章

- 主文章：[技術文件總覽](README.md)
- [ROS 2 整合：硬體介面、模型與啟動](02-ros2-integration.md)
- [驗證：測試策略與量測校正](03-verification.md)
- [部署、維運與舊版遷移](04-deployment-and-migration.md)
