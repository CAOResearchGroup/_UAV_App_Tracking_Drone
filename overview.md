# Tổng quan Kiến trúc, Input/Output & Logic Hoạt động — Python Multi-Drone (`src/multi_drone`)

Tài liệu này tổng hợp toàn bộ kiến trúc phần mềm, hợp đồng **Input / Output**, luồng vận hành đa luồng/đa tiến trình và chi tiết các thuật toán cốt lõi của `src/multi_drone/` (đặc biệt là **chuyển đổi hệ tọa độ FLD ↔ FRD ↔ NED**, **hiệu chuẩn trước cất cánh**, **điều phối đội hình Leader–Follower**, **setpoint trực tiếp Offboard** và **hàng rào an toàn**).

---

## 1. Tổng quan hệ thống & Kiến trúc đa luồng / đa tiến trình

**Python Multi-Drone** là hệ thống điều phối tập trung đa UAV chạy **PX4** theo mô hình **Leader–Follower**:

```text
PX4 Leader & Followers ──(UART)──▶ Module Wi-Fi / LR900-P ──(UDP/TCP MAVLink 2)──▶ Router / PC (GCS)
                                                                                         │
                         ◀────────(Setpoint Offboard & Command riêng từng SysID)─────────┘
```

Mỗi UAV vẫn dùng bộ điều khiển bay **PX4 onboard** để tự ổn định thái độ, vận tốc và bám mục tiêu. Máy tính trung tâm (Ground Station) chỉ đảm nhận:
1. Thu thập, giải mã và kiểm tra độ mới của telemetry từ tất cả UAV.
2. Quy đổi tọa độ từ các gốc local NED riêng về hệ tọa độ chung (và ngược lại).
3. Tính toán giá trị đặt (setpoint) cho từng drone ở tần số điều khiển (`rate_hz`, mặc định `20 Hz`).
4. Giám sát điều kiện an toàn, ghi log JSONL, xuất CSV và hiển thị đồ thị thời gian thực.

### 1.1. Sơ đồ kiến trúc tổng thể

```mermaid
flowchart LR
    subgraph UAV["1. Tầng UAV / Transport"]
        PX4["PX4 Leader & Followers (Autopilot 12)"]
        SIM["SimTransport (simulator.py)"]
        CONN["MavlinkTransport (connection.py)"]
        PX4 <-->|"MAVLink 2 (UDP/TCP)"| CONN
        SIM <-.->|"--sim"| CONN
    end

    subgraph RX["2. Luồng nhận RX (mavlink-io)"]
        TEL["Telemetry 52 trường (telemetry.py)"]
        NOTIF["StatusTextAssembler (notifications.py)"]
        RATE["TelemetryRates (telemetry_rates.py)"]
        CMD["CommandService (commands.py)"]
        PARAM["ParameterService (parameters.py)"]
        REG["Registry (models.py)"]
        CONN --> TEL
        TEL --> NOTIF
        TEL --> REG
        TEL --> CMD
        TEL --> PARAM
        RATE -->|"CMD 511"| CMD
    end

    subgraph CTRL["3. Luồng Điều khiển 20 Hz (formation-control)"]
        CAL["FrameCalibrator & FrameTransform (frames.py)"]
        SAF["Safety Guard (safety.py)"]
        COORD["Coordinator (formation.py)"]
        SP["SetpointController (setpoints.py)"]
        ALG["AlgorithmRunner (algorithm_runtime.py - spawn)"]
        REG --> CAL
        REG --> SAF
        SAF --> COORD
        SAF --> SP
        CAL --> COORD
        CAL --> SP
        COORD <-->|"Pipe (timeout 30 ms)"| ALG
        COORD -->|"target_to_local"| CONN
        SP -->|"target_to_local"| CONN
        COORD -->|"failsafe / offboard"| CMD
        SP -->|"offboard / arm"| CMD
    end

    subgraph UI["4. Giao diện, Đồ thị & Lưu trữ"]
        CLI["CLI Shell fleet> (ui.py, app.py)"]
        PLOT["PlotService -> Qt/PyQtGraph (plotting.py - spawn)"]
        LOG["EventLog (logger.py - Thread riêng)"]
        EXP["CSV Exporter & Replay (exporter.py)"]
        CLI <--> COORD
        CLI <--> SP
        CLI <--> CAL
        REG -->|"Snapshot 10 Hz"| PLOT
        PLOT -->|"Queue đổi Hz"| RATE
        RX --> LOG
        CTRL --> LOG
        LOG --> EXP
    end
```

### 1.2. Bản đồ 24 module trong `src/multi_drone/`

| Tầng | Module | Vai trò trong luồng hoạt động |
|---|---|---|
| **Truyền thông & Mô hình** | [__init__.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/__init__.py), [__main__.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/__main__.py) | Khai báo package và điểm vào khi chạy `python -m multi_drone`. |
| | [models.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/models.py) | Định nghĩa `Vec3`, `Sample`, `VehicleState`, `Registry` (khóa `RLock` + `deepcopy` snapshot), `Packet`, `Target`, cùng danh mục `FACT_GROUPS` / `FACT_NAMES` (52 trường). |
| | [config.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/config.py) | Nạp và kiểm tra hợp lệ `Config` & `DroneConfig` (`system_id`, `role`, `offset`, `origin`, `yaw_offset`, giới hạn an toàn, `failsafe`). |
| | [connection.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/connection.py) | Lớp trừu tượng `Transport` và `MavlinkTransport` dùng tường minh dialect MAVLink v2 (`udpin`, `udpout`, `tcp`, `tcpin`). |
| | [simulator.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/simulator.py) | `SimTransport` mô phỏng động học đa UAV không cần phần cứng/thư viện ngoài; hỗ trợ tiêm lỗi `bias`, `yaw`, `move`, `drop`, `freeze`, `reject`. |
| **Telemetry & Thông báo** | [telemetry.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/telemetry.py) | Giải mã bản tin MAVLink sang 52 trường chuẩn QGC v5.1.4, lọc `autopilot == 12`, chống lặp/đảo `time_boot_ms`, phát hiện reboot, tạo `sample_batches` cho đồ thị. |
| | [telemetry_rates.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/telemetry_rates.py) | `TelemetryRates` quản lý hàng đợi yêu cầu tần số stream theo nhóm (`vehicle`, `gps`, `localPosition`...) qua `MAV_CMD_SET_MESSAGE_INTERVAL` (511). |
| | [notifications.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/notifications.py) | `StatusTextAssembler` ghép tối đa 32 chunk `STATUSTEXT` (50 byte/chunk) trước khi decode UTF-8, phát hiện thiếu đoạn sau 2 giây, giữ tối đa 100 dòng/drone. |
| **Lệnh & Tham số PX4** | [commands.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/commands.py) | `CommandService` tuần tự hóa lệnh theo `(sysid, compid, cmd)`, quản lý `Future`, `correlation_id`, xử lý `IN_PROGRESS` (gia hạn tới 30 s) và `fallback`. |
| | [parameters.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/parameters.py) | `ParameterService` đọc/ghi parameter theo `PARAM_ENCODE_BYTEWISE`, xác minh đọc lại sau ghi, cache LRU tối đa `4.096` param/drone × `32` drone. |
| **Toán học & An toàn** | [frames.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/frames.py) | `fld_to_frd`, `fld_to_ned`, `parse_fld_spec`, `gps_relative_ned`, `FrameTransform` và `FrameCalibrator` (5 chế độ hiệu chuẩn trước cất cánh). |
| | [safety.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/safety.py) | `Safety` kiểm tra kết nối, độ mới dữ liệu, chất lượng EKF, pin, ranh giới không gian, `max_speed`, `max_tracking_error` và `min_separation`. |
| **Điều phối & Thuật toán** | [formation.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/formation.py) | `Coordinator` điều phối đội hình Leader–Follower (`idle → priming → switching → active`), hỗ trợ `offset_frame` (`ned`/`body`), `arrival_time`, `match_leader_yaw`. |
| | [setpoints.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/setpoints.py) | `SetpointController` xử lý setpoint trực tiếp từng drone/cả đội: `takeoff` (Offboard không GPS/RC), `goto`, `move` (qua `App.move_relative`), `spin`, `fleet`, `thrust`. |
| | [algorithm_runtime.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/algorithm_runtime.py) | `AlgorithmRunner` chạy thuật toán offset mặc định hoặc nạp file `.py` (`step(context)`) trong process `spawn` tách biệt, có deadline `algorithm_timeout`. |
| **Giao diện & Lưu trữ** | [app.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/app.py) | Lớp `App` điều phối toàn bộ vòng đời phiên kết nối, luồng `_receive_loop`, `_control_loop`, xác nhận kép ACK + heartbeat cho lệnh bay và parameter. |
| | [ui.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/ui.py) | `Shell` (`fleet>`) và `main()`: parse tham số dòng lệnh, thực thi tương tác/script/batch, in JSON chuẩn, hỗ trợ subcommand `replay` và `export`. |
| | [logger.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/logger.py) | `EventLog` ghi JSONL bất đồng bộ (hàng đợi `1.024`, xoay vòng `4 × 8 MiB`), chịu lỗi ổ đĩa và hàm `replay` chỉ đọc. |
| | [exporter.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/exporter.py) | `export_csv` ghép các file JSONL xoay vòng theo thứ tự thời gian, tái dựng `common.*` qua `FrameTransform` và xuất ra các file `.csv`. |
| | [plotting.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/plotting.py), [plot_data.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/plot_data.py), [plot_resize.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/plot_resize.py), [plot_window.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/plot_window.py) | Quản lý tiến trình đồ thị Qt/PyQtGraph tách biệt (`10 Hz` batch, lịch sử `120 s / 12.002 điểm/trường`, kéo/thả, gộp/tách, co giãn, bộ chọn Hz, khung thông báo). |

---

## 2. Hợp đồng Input / Output của App

### 2.1. Toàn bộ các nguồn Input

| Nguồn Input | Định dạng / Giao thức | Nơi tiếp nhận | Chi tiết & Ràng buộc |
|---|---|---|---|
| **1. Tham số CLI khi khởi chạy** | Cờ dòng lệnh `argparse` / subcommand | [ui.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/ui.py) (`main`) | • Chế độ kết nối (loại trừ nhau): `--sim` (mặc định nếu không truyền) hoặc `--connect <URI>` (`udpin:`, `udpout:`, `tcp:`, `tcpin:`).<br>• Tùy chọn: `--config <PATH>`, `--script <FILE>`, `--execute "<CMD>"` (lặp lại được), `--log-dir <DIR>`, `--plots`, `--csv` (tự export khi thoát).<br>• Subcommand offline: `replay <PATH.jsonl> [--speed] [--kind]` và `export <PATH.jsonl> [-o DIR] [--drone ID] [--sparse] [--no-rotated]`. |
| **2. File cấu hình JSON** | JSON (`config/*.json`) | [config.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/config.py) (`Config.load`) | • `drones[]`: `system_id` (1..255, duy nhất), `role` (`leader` đúng 1 drone hoặc `follower`), `offset` (`[x,y,z]`), `origin` (`[x,y,z]` hoặc `null`), `yaw_offset` (rad).<br>• `frame_confirmed` (bool), `source_system` (mặc định `250`, khác ID drone), `rate_hz` (`5..50`, mặc định `20`), `algorithm_timeout` (`< 1/rate_hz`, mặc định `0.03 s`).<br>• Ngưỡng freshness: `heartbeat_timeout` (`3 s`), `state_timeout` (`0.6 s`), `health_timeout` (`3 s`).<br>• Giới hạn an toàn: `min_altitude` (`0.5 m`), `max_altitude` (`30 m`), `max_radius` (`100 m`), `max_speed` (`2 m/s`), `min_separation` (`1 m`), `max_tracking_error` (`10 m`), `min_battery` (`20%`), `battery_id` (`0`), `failsafe` (`hold` \| `land` \| `rtl`). |
| **3. Lệnh vận hành CLI** | Chuỗi văn bản tại `fleet>` hoặc `--script` | [ui.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/ui.py) (`Shell.execute`) | Parse bằng `shlex.split(line, comments=True)`. Hỗ trợ `TARGET = <ID> \| <ID1,ID2> \| all \| leader \| followers`. Nhóm lệnh: giám sát (`list`, `status`, `watch`, `messages`, `plot`), bay cơ bản (`arm`, `disarm`, `kill`, `takeoff`, `position`, `hold`, `land`, `rtl`), parameter (`params list\|get\|set`), hiệu chuẩn (`calibrate ...`), setpoint trực tiếp (`setpoint ...`), đội hình/thuật toán (`formation ...`, `algorithm ...`), mô phỏng (`sim ...`), log (`log`, `log export`). |
| **4. Gói tin MAVLink 2 từ PX4** | Binary MAVLink v2 over UDP/TCP (hoặc `SimTransport`) | [connection.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/connection.py) → [telemetry.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/telemetry.py) | • `HEARTBEAT`: xác định kết nối, `armed`, `mode`, `system_status` (chỉ nhận `autopilot == 12`, bỏ qua GCS `type == 6`).<br>• `ATTITUDE` / `ATTITUDE_QUATERNION`: `roll, pitch, yaw` (lưu `state.yaw` radian gốc; hiển thị đồ thị 0–360°), `rollRate, pitchRate, yawRate`.<br>• `LOCAL_POSITION_NED`: `state.position`, `state.velocity`, `localPosition.*`.<br>• `POSITION_TARGET_LOCAL_NED`: `localPositionSetpoint.*` (chỉ nhận `coordinate_frame == 1`, lọc theo `type_mask`).<br>• `GLOBAL_POSITION_INT` & `ALTITUDE`: `global_position` (`lat, lon, alt, velocity`), `altitudeAMSL`, `altitudeRelative`.<br>• `VFR_HUD`, `GPS_RAW_INT`, `ESTIMATOR_STATUS`, `BATTERY_STATUS`, `EXTENDED_SYS_STATE` (`landed_state`), `HOME_POSITION` (`home_amsl`), `SYS_STATUS`, `STATUSTEXT`, `COMMAND_ACK`, `PARAM_VALUE`. |
| **5. Plugin thuật toán Python** | File `.py` có hàm `step(context)` | [algorithm_runtime.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/algorithm_runtime.py) | • **Input vào `step(context)`**: dict gồm `dt`, `elapsed`, `offset_frame` (`"ned"` hoặc `"body"`), `leader` (`id, position, velocity, yaw, state_age` theo hệ **common**), `followers[]` (mỗi phần tử thêm `offset` theo NED chung, và `offset_fld` nếu đang ở `offset_frame == "body"`).<br>• **Output của `step(context)`** (trở thành input cho `Coordinator`): dict `{str(follower_id): {...}}` chứa đúng tập follower IDs; mỗi mục chọn `position` hoặc `velocity` hoặc `thrust`, kèm tùy chọn `yaw` (rad) và `arrival_time` (s). |
| **6. Yêu cầu từ cửa sổ đồ thị** | Dict qua `multiprocessing.Queue` (`requests`) | [plotting.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/plotting.py) | Chỉ nhận yêu cầu đổi tần số telemetry `{system_id, group, hz, epoch}` (`vehicle`: 5–100 Hz; `localPosition` / `localPositionSetpoint`: 5–50 Hz; `gps` / `estimatorStatus` / `battery`: 5–30 Hz; bước 5 Hz). Không có kênh gửi lệnh bay từ GUI. |

### 2.2. Toàn bộ các kênh Output

| Kênh Output | Định dạng / Giao thức | Nơi phát sinh | Chi tiết & Ý nghĩa |
|---|---|---|---|
| **1. Gói tin điều khiển gửi xuống PX4** | MAVLink v2 (`srcSystem=250`, `srcComponent=190`, nhắm đích danh `target_system`, `target_component`) | [connection.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/connection.py) | • `HEARTBEAT` (1 Hz): `type=6` (GCS), `autopilot=8`, `system_status=4`.<br>• `COMMAND_LONG`: `400` (`[1]` arm, `[0]` disarm, `[0, 21196]` force disarm `kill`), `22` (`NAV_TAKEOFF`, z = `home_amsl + height`), `176` (`DO_SET_MODE`: `position`, `takeoff`, `hold`, `offboard`, `land`, `rtl`), `511` (`SET_MESSAGE_INTERVAL`, `interval_us = 1e6 / hz`).<br>• `SET_POSITION_TARGET_LOCAL_NED` (20 Hz): `coordinate_frame = 1` (`MAV_FRAME_LOCAL_NED`), luôn ignore gia tốc (bits 6..8) và `yaw_rate` (bit 11); tự set bits cho `position` (0..2), `velocity` (3..5), `yaw` (10) tùy trường nào có mặt.<br>• `SET_ATTITUDE_TARGET`: gửi khi `target.thrust is not None`, `type_mask = 7` (bỏ qua tốc độ góc thân, giữ attitude quaternion `[cos(yaw/2), 0, 0, sin(yaw/2)]` + collective `thrust` trong `[0.0, 1.0]`).<br>• `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET` (mã hóa `PARAM_ENCODE_BYTEWISE`). |
| **2. Kết quả CLI (`stdout`)** | JSON trên từng dòng (`allow_nan=False`) | [ui.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/ui.py) (`print_json`) | Trạng thái thiếu xuất là `null`, không điền 0 giả. Lệnh điều khiển trả `{"status": "accepted" \| "partial" \| "failed", "results": [...]}` với `target`, `action`, `result`, `result_name`, `acknowledged`, `state_confirmed`, `correlation_id`, `error`, `recent_messages`. |
| **3. Đồ thị & Thông báo Qt** | Cửa sổ PySide6 / PyQtGraph (tiến trình riêng) | [plot_window.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/plot_window.py) | Hiển thị giá trị số thực tế của 52 trường, vẽ đồ thị theo lô 10 Hz nhưng bảo toàn từng mẫu nhận (tối đa `120 s` / `12.002 điểm/trường`), ngắt nét `NaN` khi mất mẫu/stale, hiển thị ACK & Hz thực nhận 2 s gần nhất, lịch sử `STATUSTEXT` & `APP_COMMAND`. |
| **4. Nhật ký phiên JSONL** | File JSON Lines trong `logs/` | [logger.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/logger.py) | Tên `logs/<UTC>-<UUID8>.jsonl` (tối đa `4 file × 8 MiB/phiên`, bản ghi ≤ `64 KiB`, hàng đợi `1.024`). Các `kind` chính: `session`, `connected`, `telemetry`, `vehicle_state` (1 Hz), `command_sent`, `command_ack`, `command_timeout`, `parameter_request`, `parameter_value`, `parameter_verified`, `frame_calibrated`, `formation_start/active/state/stopped`, `setpoint_takeoff_started/arming`, `setpoint_direct_started/active/arrived/stopped`, `setpoint_spin_started`, `setpoint` (gồm cả `common` và `local`), `failsafe_request`, `disconnected`. |
| **5. Bộ file CSV phân tích** | CSV UTF-8 (`*_csv/`) | [exporter.py](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/src/multi_drone/exporter.py) | • `telemetry_drone_<ID>.csv` (**67 cột**): `t_sec, utc, monotonic, system_id, message, mode, armed, landed_state`, 7 cột tọa độ hệ chung (`common.x/y/z/vx/vy/vz/yaw_deg`), và đủ **52 trường** telemetry.<br>• `setpoints.csv` (**20 cột**): `t_sec, utc, monotonic, system_id`, 7 cột `common.*`, 7 cột `local.*`, `thrust, arrival_time`.<br>• `tracking.csv` (**11 cột**): `t_sec, utc, monotonic, phase, leader_id, follower_id, err_x, err_y, err_z, err_norm, state_age`. |

---

## 3. Luồng hoạt động tổng thể từ đầu đến cuối

### 3.1. Sơ đồ tuần tự một phiên bay chuẩn

```mermaid
sequenceDiagram
    actor Op as Người vận hành (CLI)
    participant App as App / Control Loop (20 Hz)
    participant Link as MavlinkTransport
    participant PX4 as PX4 Leader & Follower

    Op->>App: Khởi chạy (--connect hoặc --sim)
    App->>Link: Mở cổng UDP/TCP & bật mavlink-io + formation-control
    PX4-->>Link: HEARTBEAT (SysID 1, 2, 3...)
    Link-->>App: telemetry.ingest() phát hiện drone mới
    App->>PX4: Tự gửi MAV_CMD_SET_MESSAGE_INTERVAL (511)
    Op->>App: calibrate body / manual / gps / offset
    App->>App: FrameCalibrator thu mẫu 1.5s -> tính origin, yaw_offset, frame_confirmed=true
    Op->>App: setpoint takeoff all 1.0 time=3
    App->>PX4: Priming 1.2s (SET_POSITION_TARGET_LOCAL_NED) -> OFFBOARD -> ARM -> nâng mượt
    Op->>App: formation start
    App->>App: setpoints.release(followers) -> Priming 1.2s -> OFFBOARD followers
    loop Mỗi chu kỳ 50 ms (20 Hz)
        PX4-->>App: LOCAL_POSITION_NED + ATTITUDE + ESTIMATOR + BATTERY
        App->>App: Safety.fleet() kiểm tra điều kiện bay & tách khoảng cách
        App->>App: AlgorithmRunner.step(context) -> Safety.targets() -> _slew()
        App->>App: FrameTransform.target_to_local() đổi sang local NED từng follower
        App->>PX4: SET_POSITION_TARGET_LOCAL_NED (+ SET_ATTITUDE_TARGET nếu có thrust)
    end
    Op->>App: formation stop / land all
    App->>PX4: Dừng bám -> AUTO.LAND -> Disarm
    Op->>App: log export / quit
    App->>App: Xả EventLog JSONL -> xuất CSV (nếu --csv) -> đóng tiến trình
```

### 3.2. Ba luồng thực thi nền trong `App`

1. **Luồng nhận & chuẩn hóa (`App._receive_loop` — chạy liên tục trên thread `mavlink-io`)**:
   - Gọi `transport.receive(0.01)` (timeout 10 ms).
   - Gọi `telemetry.tick(now)` để kiểm tra hết hạn (`> 2 s`) các chuỗi `STATUSTEXT` bị đứt đoạn.
   - Nếu có gói tin hợp lệ (`telemetry.ingest(packet, now)` trả `True`):
     - Chuyển cho `commands.handle(packet)` (`COMMAND_ACK`) và `parameters.handle(packet)` (`PARAM_VALUE`).
     - Ghi bản tin thô vào `EventLog` (`kind="telemetry"`).
     - Nếu là `HEARTBEAT` lần đầu của một `system_id`, đăng ký vào `_discovered` và gọi `telemetry_rates.discover(system_id)`.
   - Chống gói cũ & reboot trong `Telemetry._accept_timestamp`:
     - Bỏ qua gói có `time_boot_ms == previous`.
     - Nếu `time_boot_ms < previous` (trừ trường hợp tràn 32-bit `> 0xF0000000` sang `< 0x0FFFFFFF`): lưu vào `reboot_candidates`. Chỉ sau **3 gói liên tiếp có timestamp tăng dần ở mốc mới** mới kết luận PX4 vừa reboot, đồng thời xóa sạch toàn bộ `position`, `armed`, `mode`, `home_amsl`, `sensors`, `facts` cũ.
   - Mỗi `1 giây`: gửi `HEARTBEAT` của GCS, chụp `registry.snapshot()` ghi `vehicle_state` vào log.
   - Mỗi vòng lặp: chạy `commands.tick(now)`, `parameters.tick(now)` (xử lý timeout lệnh/param) và `telemetry_rates.tick(...)` (gửi lần lượt từng request 511 chưa có ACK).

2. **Luồng điều khiển 20 Hz (`App._control_loop` — chạy trên thread `formation-control`)**:
   - Chu kỳ `period = 1 / config.rate_hz` (mặc định `0.05 s`).
   - Mỗi tick lần lượt gọi `coordinator.tick(start)` (điều phối đội hình followers) và `setpoints.tick(start)` (điều phối các job `setpoint` trực tiếp như Leader hoặc cất cánh/quay).
   - Cả `Coordinator` và `SetpointController` đều kiểm tra: nếu khoảng thời gian thực giữa 2 tick `now - last_tick > 0.4 s` (CPU bị treo/treo lịch), tự động dừng vòng Offboard ngay lập tức vì không thể đảm bảo dòng stream liên tục cho PX4.

3. **Luồng gửi lệnh & Parameter (`App.command`, `App.parameter`)**:
   - **Lệnh bay (`arm`, `disarm`, `kill`, `takeoff`, `position`, `hold`, `land`, `rtl`)**:
     - Nếu lệnh nhắm vào bất kỳ follower nào đang bám đội hình, `App.command` dừng `Coordinator` trước (truyền `skip_ids=ids` để không gửi lệnh failsafe đè lên lệnh operator vừa gõ). Tương tự, dừng `SetpointController` trên các ID mục tiêu.
     - Gửi qua `CommandService.send` (chặn gửi trùng cùng `(sysid, compid, cmd)` trừ khi `replace=True` ở lệnh `kill`).
     - **Xác nhận kép (ACK + Heartbeat mới)** trong cửa sổ tối đa `3 s`:
       - Với `arm` / `disarm` / `kill`: phải thấy `HEARTBEAT` xác nhận đúng `armed == True/False`.
       - Với `position` / `takeoff` (mode-only khi chưa arm hoặc thiếu `home_amsl`): phải thấy `HEARTBEAT` mới (`heartbeat_at >= sent_at`) xác nhận mode `POSCTL` hoặc `TAKEOFF`.
     - Nếu có drone thất bại, chờ thêm `0.2 s` để thu thập `STATUSTEXT` theo sau `COMMAND_ACK` rồi gắn vào trường `recent_messages` của JSON kết quả.
   - **Ghi Parameter (`App.parameter("set", ...)`)**:
     - Chặn nếu không có trạng thái `armed is False` và `landed == 1` (`ON_GROUND`) còn mới (`<= health_timeout`).
     - Quy trình 3 bước chặt chẽ: `get` (lấy `param_type`) → kiểm tra lại trạng thái mặt đất lần 2 → `set` (đóng gói `PARAM_ENCODE_BYTEWISE` kiểu `B/b/H/h/I/i/float32`) → `get` lần cuối đối chiếu giá trị đọc lại (`math.isclose` cho float32).

---

## 4. Chi tiết các Logic hoạt động cốt lõi

### 4.1. Logic Chuyển đổi Hệ tọa độ & Hiệu chuẩn (`frames.py`)

Phần này hiện thực trực tiếp mô hình toán học trong [BodyFrameToNED.pdf](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/docs/BodyFrameToNED.pdf) và [Leader_Follower_Frame_Convert.pdf](file:///Users/vungocson0503/Desktop/CAO%20Research%20Group/Python_Multi_Drone/docs/Leader_Follower_Frame_Convert.pdf).

#### A. Ba hệ quy chiếu cần phân biệt rõ

1. **Local NED của từng PX4 (`{L}` cho Leader, `{F}` cho Follower)**:
   - Quy ước trục: `X = North`, `Y = East`, `Z = Down` (`Z < 0` là bay lên cao).
   - Mỗi PX4 tự thiết lập gốc local $O_L, O_F$ khi khởi tạo bộ ước lượng trạng thái (EKF). Do đó **tuyệt đối không được** lấy tọa độ `LOCAL_POSITION_NED` của Follower trừ thẳng cho Leader khi chưa quy đổi gốc.
2. **Hệ thân giao diện FLD (Forward–Left–Down)**:
   - Dùng cho người vận hành nhập vị trí tương đối trực quan (`left`, `right`, `front`, `back`, hoặc vector `[F, L, D]`):
     - $x_d > 0$: phía **trước** mũi UAV.
     - $y_d > 0$: phía bên **trái** UAV.
     - $z_d > 0$: nằm **thấp hơn** UAV (theo trục Down).
   - **Điểm dễ nhầm lẫn**: PX4 quy ước hệ thân chuẩn là **FRD (Forward–Right–Down)**, ngược dấu trục ngang với FLD. Do đó trong `frames.py`, hàm `fld_to_frd` luôn đảo dấu thành phần thứ hai:
     $$\mathbf{d}^{\text{FRD}} = \begin{bmatrix} x_d \\ -y_d \\ z_d \end{bmatrix}$$
3. **Hệ NED chung (`common`)**:
   - Trong hệ thống hiện tại, hệ quy chiếu chung trùng với hệ local NED của Leader (`origin_L = [0, 0, 0]`, `yaw_offset_L = 0`).

#### B. Bước 1 — Chuyển độ lệch thân FLD sang NED của Leader (`fld_to_ned`)

Gọi $\psi_L$ (radian) là góc yaw của Leader ($\psi_L = 0$ hướng Bắc, dương theo chiều kim đồng hồ khi nhìn từ trên xuống: $+\pi/2$ hướng Đông, $\pi$ hướng Nam, $-\pi/2$ hướng Tây).

Ma trận quay từ thân FRD sang NED quanh trục Down ($+z$) là:

$$R_{\text{NED}_L \leftarrow \text{FRD}_L}(\psi_L) = R_z(\psi_L) = \begin{bmatrix} \cos\psi_L & -\sin\psi_L & 0 \\ \sin\psi_L & \cos\psi_L & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

Áp dụng lên $\mathbf{d}^{\text{FRD}} = [x_d, -y_d, z_d]^T$ (`fld_to_ned(vec, yaw_rad)` = `rotate_z(fld_to_frd(vec), yaw_rad)`):

$$\mathbf{d}_L = \begin{bmatrix} \Delta N \\ \Delta E \\ \Delta D \end{bmatrix} = \begin{bmatrix} \cos\psi_L & \sin\psi_L & 0 \\ \sin\psi_L & -\cos\psi_L & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} x_d \\ y_d \\ z_d \end{bmatrix} \iff \begin{cases} \Delta N = x_d \cos\psi_L + y_d \sin\psi_L \\ \Delta E = x_d \sin\psi_L - y_d \cos\psi_L \\ \Delta D = z_d \end{cases}$$

Kiểm chứng trực giác với 4 hướng mũi Leader:

| Hướng mũi Leader | $\psi_L$ | $\mathbf{d}_L = [\Delta N, \Delta E, \Delta D]^T$ | Ý nghĩa hình học |
|---|---|---|---|
| Bắc | $0$ | $[x_d,\ -y_d,\ z_d]^T$ | Tiến về Bắc ($+N$), bên trái là Tây ($-E$). |
| Đông | $+\pi/2$ | $[y_d,\ x_d,\ z_d]^T$ | Tiến về Đông ($+E$), bên trái là Bắc ($+N$). |
| Nam | $\pi$ | $[-x_d,\ y_d,\ z_d]^T$ | Tiến về Nam ($-N$), bên trái là Đông ($+E$). |
| Tây | $-\pi/2$ | $[-y_d,\ -x_d,\ z_d]^T$ | Tiến về Tây ($-E$), bên trái là Nam ($-N$). |

#### C. Bước 2 — Biến đổi thuận & ngược giữa Local `{F}` và Common `{L}` (`FrameTransform`)

Mỗi drone được cấu hình bởi:
- `origin` ($\mathbf{t}_{F \to L}^L = \overrightarrow{O_L O_F}^L$): vector từ gốc local Leader tới gốc local Follower, biểu diễn trong hệ `{L}`.
- `yaw_offset` ($\Delta\psi = \text{wrap}(\psi_L(0) - \psi_F(0))$): góc lệch hướng trục giữa hệ `{F}` và hệ `{L}` (khi 2 hệ local NED đã căn cùng trục Bắc–Đông–Xuống thì $\Delta\psi = 0$ và $R_z(\Delta\psi) = I_3$).

**1. Phép biến đổi thuận (`to_common_*` — từ Local `{F}` sang Common `{L}`)** — dùng trong `Safety`, `Coordinator._context`, `exporter.py`:

$$\mathbf{p}_F^L = R_z(\Delta\psi)\,\mathbf{p}_F^F + \mathbf{t}_{F \to L}^L, \qquad \mathbf{v}_F^L = R_z(\Delta\psi)\,\mathbf{v}_F^F, \qquad \psi_{\text{common}} = \text{wrap}(\psi_F + \Delta\psi)$$

**2. Phép biến đổi ngược (`to_local_*` / `target_to_local` — từ Common `{L}` về Local `{F}` gửi PX4)** — dùng trong `Coordinator._send` và `SetpointController._send`:

Vì $R_z(\Delta\psi) \in SO(3)$ trực giao nên $R_z(\Delta\psi)^{-1} = R_z(\Delta\psi)^T = R_z(-\Delta\psi)$:

$$\mathbf{p}_{F,\text{des}}^F = R_z(-\Delta\psi)\left(\mathbf{p}_{F,\text{des}}^L - \mathbf{t}_{F \to L}^L\right), \qquad \mathbf{v}_{F,\text{des}}^F = R_z(-\Delta\psi)\,\mathbf{v}_{F,\text{des}}^L, \qquad \psi_{\text{local}} = \text{wrap}(\psi_{\text{common}} - \Delta\psi)$$

**3. Công thức tổng hợp khi bay bám theo hướng thân Leader (`formation frame body`)**:

$$\mathbf{p}_{F,\text{des}}^F = R_z(-\Delta\psi)\left[\mathbf{p}_L^L + R_{\text{NED}_L \leftarrow \text{FRD}_L}(\psi_L)\begin{bmatrix} x_d \\ -y_d \\ z_d \end{bmatrix} - \mathbf{t}_{F \to L}^L\right]$$

Khi hai hệ local NED cùng hướng trục ($\Delta\psi = 0$):

$$\mathbf{p}_{F,\text{des}}^F = \mathbf{p}_L^L + \mathbf{d}_L - \mathbf{t}_{F \to L}^L$$

#### D. Bước 3 — Logic Hiệu chuẩn trước cất cánh (`FrameCalibrator.calibrate`)

Hiệu chuẩn giúp người vận hành không phải tự tính tay vector $\mathbf{t}_{F \to L}^L$. Trình tự thực hiện trong `frames.py`:

1. **Kiểm tra điều kiện mặt đất (`_check_ground_ready`)**: Tất cả UAV tham gia phải có heartbeat tươi, `autopilot == 12`, đang `disarmed`, `landed == 1` (`ON_GROUND` còn mới), có yaw và local position không stale (riêng chế độ `gps` đòi hỏi thêm `GLOBAL_POSITION_INT` còn mới).
2. **Thu mẫu đứng yên trong `duration`** (`0.5..10.0 s`, mặc định `1.5 s`):
   - Thu các mẫu mới (chỉ lấy khi `attitude_at`, `position_at`, `global_position.received_at` thay đổi).
   - Yêu cầu ít nhất `3` mẫu yaw và `3` mẫu position (trừ chế độ `yaw`).
   - Kiểm tra ổn định đứng yên: `circular_std(yaw) <= 5.0°` (`max_yaw_std_deg`) và `max_dev(pos) <= 0.25 m` (`max_pos_dev_m`).
   - Tính trung bình vòng góc yaw $\bar{\psi}_n = \text{circular\_mean}(\psi_n)$ và trung bình vị trí $\bar{\mathbf{p}}_n$.
3. **Xác định $\mathbf{d}_{\text{init}}^L$ và $\Delta\psi$ theo 5 chế độ (`MODES`)**:

| Chế độ (`calibrate ...`) | Cách tính $\mathbf{d}_{\text{init}}^L$ | Căn lệch yaw ($\Delta\psi$) | Cập nhật config |
|---|---|---|---|
| `body` (`ID:F,L,D` hoặc `ID:DIR:DIST`) | Đọc cấu hình FLD rồi xoay theo yaw Leader lúc đứng yên: $\mathbf{d}_{\text{init}}^L = \text{fld\_to\_ned}(\mathbf{d}_{\text{init}}^{\text{FLD}}, \bar{\psi}_L)$ | Mặc định `align_yaw = False` ($\Delta\psi = 0$, giả định 2 hệ NED cùng trục theo `BodyFrameToNED.pdf`). Nếu truyền `--parallel` mới tính $\text{wrap}(\bar{\psi}_L - \bar{\psi}_F)$. | Cập nhật `origin`, `yaw_offset`, đặt `frame_confirmed = True`. |
| `manual` (`ID:N,E,D`) | Nhập trực tiếp khoảng cách theo hệ NED chung. | `align_yaw = True`: $\Delta\psi = \text{wrap}(\bar{\psi}_L - \bar{\psi}_F)$ (đòi hỏi đặt mũi các drone song song). | Cập nhật `origin`, `yaw_offset`, đặt `frame_confirmed = True`. |
| `offset` | Lấy `drone.offset` đang cấu hình làm $\mathbf{d}_{\text{init}}^L$. | `align_yaw = True` | Cập nhật `origin`, `yaw_offset`, đặt `frame_confirmed = True`. |
| `gps` | Tính tự động từ độ lệch `GLOBAL_POSITION_INT` trung bình qua `gps_relative_ned` (bán kính Trái Đất $6.378.137\text{ m}$). | `align_yaw = True` | Cập nhật `origin`, `yaw_offset`, đặt `frame_confirmed = True`. |
| `yaw` | Không tính $\mathbf{d}_{\text{init}}^L$. | `align_yaw = True` | Chỉ cập nhật `yaw_offset`, giữ nguyên `origin` và `frame_confirmed`. |

4. **Tính vector tịnh tiến (`FrameTransform.from_calibration`)**:
   $$\mathbf{t}_{F \to L}^L = \bar{\mathbf{p}}_L^L(0) + \mathbf{d}_{\text{init}}^L - R_z(\Delta\psi)\,\bar{\mathbf{p}}_F^F(0)$$
5. **Tự kiểm chứng trực tiếp (Live Verification)**:
   Tính lại khoảng cách tương đối từ snapshot mới nhất $\mathbf{d}_{\text{live}} = \text{to\_common}(\mathbf{p}_F^F) - \mathbf{p}_L^L$. Nếu $\|\mathbf{d}_{\text{live}} - \mathbf{d}_{\text{init}}^L\| > 0.25\text{ m}$, hiệu chuẩn bị từ chối bằng `SafetyError` (không bật `frame_confirmed`).

#### E. Ví dụ tính số minh họa (khớp Mục 5.1 & 5.2 trong `BodyFrameToNED.pdf`)

1. **Lúc hiệu chuẩn trên mặt đất**:
   - Leader đang hướng Đông ($\psi_L(t_0) = +90^\circ = \pi/2$), Follower đặt bên **trái** Leader $2\text{ m}$ cùng độ cao $\Rightarrow \mathbf{d}_{\text{init}}^{\text{FLD}} = [0, 2, 0]^T$.
   - Đổi sang FRD $[0, -2, 0]^T$, xoay theo $\psi_L = 90^\circ \Rightarrow \mathbf{d}_{\text{init}}^L = [2, 0, 0]^T$ (đúng thực tế: bên trái hướng Đông là hướng Bắc).
   - PX4 báo $\mathbf{p}_L^L(0) = [10, 5, -3]^T$, $\mathbf{p}_F^F(0) = [0.5, -0.3, 0.1]^T$ (với $R_F^L = I_3$):
     $$\mathbf{t}_{F \to L}^L = \begin{bmatrix} 10 \\ 5 \\ -3 \end{bmatrix} + \begin{bmatrix} 2 \\ 0 \\ 0 \end{bmatrix} - \begin{bmatrix} 0.5 \\ -0.3 \\ 0.1 \end{bmatrix} = \begin{bmatrix} 11.5 \\ 5.3 \\ -3.1 \end{bmatrix}\text{ m}$$
2. **Trong quá trình bay**:
   - Giả sử Leader ở $\mathbf{p}_L^L = [10, 5, -3]^T$, hướng Đông ($\psi_L = 90^\circ$), $\mathbf{t}_{F \to L}^L = [10.6, 4.7, -2.8]^T$, lệnh đội hình thân FLD là $\mathbf{d}_{\text{des}}^{\text{FLD}} = [2, 1, 1]^T$ (trước $2\text{ m}$, trái $1\text{ m}$, thấp hơn $1\text{ m}$):
   - Đổi FLD sang NED Leader: $\mathbf{d}_L = [1, 2, 1]^T$ (tiến $2\text{ m}$ về Đông, trái $1\text{ m}$ về Bắc, xuống $1\text{ m}$).
   - Vị trí đặt trong hệ Leader: $\mathbf{p}_{F,\text{des}}^L = [10, 5, -3]^T + [1, 2, 1]^T = [11, 7, -2]^T$.
   - Đổi ngược về local NED của Follower để gửi PX4:
     $$\mathbf{p}_{F,\text{des}}^F = \begin{bmatrix} 11 \\ 7 \\ -2 \end{bmatrix} - \begin{bmatrix} 10.6 \\ 4.7 \\ -2.8 \end{bmatrix} = \begin{bmatrix} 0.4 \\ 2.3 \\ 0.8 \end{bmatrix}\text{ m}$$

---

### 4.2. Logic Điều phối Đội hình (`Coordinator`) & Thuật toán (`AlgorithmRunner`)

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> priming: "formation start (kiểm tra Safety.fleet + release setpoints)"
    priming --> switching: "t >= 1.2s (gửi lệnh OFFBOARD cho followers)"
    switching --> active: "Tất cả ACK OK + heartbeat mode == OFFBOARD (<= 4s)"
    switching --> idle: "Từ chối / timeout -> stop() + failsafe"
    active --> idle: "formation stop / lỗi Safety / Pilot rời OFFBOARD / timeout thuật toán"
```

Chi tiết từng bước bên trong `Coordinator.tick`:
1. **Pha `priming` (1,2 s)** và **`switching` (≤ 4 s)**: Giữ target tại chính vị trí hiện tại của từng follower (ghi nhận lúc `start()`) và phát stream liên tục ở 20 Hz để PX4 đủ điều kiện chấp nhận chuyển vào `OFFBOARD`.
2. **Pha `active`**:
   - Kiểm tra tất cả follower vẫn còn trong mode `OFFBOARD` (nếu có drone đổi mode → phát hiện **pilot/autopilot takeover** và dừng ngay).
   - Nếu `offset_frame == "body"`: kiểm tra thêm `leader_state.yaw` và `attitude_at` còn mới trong ngưỡng `state_timeout`.
   - Xây dựng `context` trong hệ **common NED**: vị trí, vận tốc, yaw, `state_age` của Leader & Followers. Nếu `offset_frame == "body"`, `Coordinator._context` tính động `effective_offset = fld_to_ned(drone.offset, leader_common_yaw)` để plugin dùng trực tiếp `f["offset"]` như bình thường.
   - Gọi `AlgorithmRunner.step(context, algorithm_timeout)`:
     - Nếu dùng builtin: `position = leader.position + follower.offset`.
     - Nếu nạp file `.py`: gửi `context` qua `multiprocessing.Pipe` tới worker process (`spawn`), chờ tối đa `algorithm_timeout` (`30 ms`). Quá hạn là terminate/kill worker và dừng đội hình.
   - Kiểm tra an toàn lần 1 trên `desired` (`Safety.targets`).
   - Mượt hóa (`_slew`):
     - Nếu có `arrival_time` (từ `formation time` hoặc từ plugin): nội suy tuyến tính vị trí `start + (goal - start) * frac` và xuất kèm **vận tốc feedforward** `(goal - start) / dur` (kiểm tra tốc độ không vượt `max_speed`).
     - Nếu không có `arrival_time`: giới hạn bước di chuyển mỗi tick `<= max_speed * dt`.
     - Nếu bật `match_leader_yaw` (`formation yaw on`) và plugin không trả `yaw` riêng: gán `yaw = common_yaw(leader)`.
   - Kiểm tra an toàn lần 2 trên `targets` sau khi `_slew` rồi gọi `_send` (đổi về local NED của từng follower qua `FrameTransform.target_to_local`) và ghi log `formation_state` mỗi 5 tick (4 Hz).
3. **Khi `stop()`**: Nếu đang chạy (`phase != "idle"`), gửi lệnh `failsafe` (`hold`/`land`/`rtl`) chỉ cho các follower **còn đang ở `OFFBOARD`** và còn heartbeat (tránh ghi đè mode pilot vừa chuyển tay và không bao giờ đổi mode của Leader).

---

### 4.3. Logic Setpoint Trực tiếp (`SetpointController` — `setpoints.py`)

`SetpointController` cho phép điều khiển độc lập từng drone (kể cả **Leader** khi `Coordinator` đang cho Followers bám theo) hoặc cả đội qua `SetpointJob` chạy trên vòng 20 Hz:

| Lệnh / API | Cơ chế hoạt động | Điều kiện đặc biệt |
|---|---|---|
| `setpoint takeoff TARGET [height_m] [time=SEC] [yaw=RAD]` | `priming` (1,2 s giữ tại chỗ) → `switching` (gửi `OFFBOARD`) → `arming` (nếu chưa arm thì tự gửi `MAV_CMD_COMPONENT_ARM_DISARM 400`) → `active` (nội suy nâng độ cao lên `anchor.z - height` trong `effective_time`, mặc định `0.4 m/s` và tối thiểu `2 s`). | Không cần GPS, `HOME_POSITION` hay RC (bay trong nhà với Optical Flow + Rangefinder). Nếu chỉ cất cánh **1 drone** khi chưa hiệu chuẩn `origin`/`frame_confirmed`, tự chạy ở `local_frame = True`. |
| `setpoint goto TARGET N E D [time=SEC] [thrust=0..1] [yaw=RAD]` | Bay tới tọa độ NED chung `(N, E, D)`. Nếu truyền `time=SEC`, tính nội suy tuyến tính + vận tốc feedforward (chặn nếu vượt `max_speed`); không truyền thì giới hạn theo `max_speed * dt`. | Nếu drone đã `active` trong `OFFBOARD`, chuyển thẳng sang mục tiêu mới (nối tiếp từ `last_position`) mà không phải priming lại. |
| `setpoint move TARGET F L D [time=SEC] [yaw=RAD]` (`App.move_relative`) | Tính điểm đích từ vị trí hiện tại (hoặc `last_position` nếu đang `OFFBOARD`) cộng vector dịch thân FLD đã xoay theo yaw hiện tại của chính drone đó: `goal = base_pos + fld_to_ned(delta_fld, common_yaw)`. | Đòi hỏi `attitude_at` còn mới và `frame_confirmed == True`. |
| `setpoint spin TARGET ANGLE_DEG [time=SEC]` | Giữ nguyên vị trí treo tại chỗ (`velocity = [0, 0, 0]`) và nội suy góc yaw mượt: `wrap_angle(start_yaw + yaw_delta * frac)`. | Tốc độ quay giới hạn `<= 60 deg/s` (mặc định `12 deg/s`, tối thiểu `2 s`). |
| `setpoint fleet N E D [time=SEC] [thrust=0..1] [yaw=RAD]` | Đặt tọa độ `(N, E, D)` cho Leader và `pos + offset` cho mọi Follower. Nếu `coordinator.offset_frame == "body"`, tự đổi `offset` sang NED theo `yaw` của Leader (ưu tiên `yaw` truyền vào lệnh nếu có). | Gửi tách biệt đến từng `system_id` qua `send_setpoints`. |
| `setpoint thrust TARGET VALUE [yaw=RAD]` | Gửi trực tiếp `SET_ATTITUDE_TARGET` với `thrust ∈ [0.0, 1.0]` và góc `yaw` phẳng. | Trên PX4 thật, nên tách riêng với lệnh `position` để tránh xung đột hai tầng điều khiển. |

**Quy tắc nhường quyền giữa `Coordinator` và `SetpointController`**:
- Khi gọi `formation start`, `Coordinator` gọi callback `on_start = setpoints.release(follower_ids)` để thu hồi job trực tiếp trên các follower, **nhưng giữ nguyên** job trực tiếp trên Leader nếu có (vì thế có thể vừa `formation start` vừa điều khiển Leader bằng `setpoint goto`/`move`/`spin`).
- Ngược lại, nếu gọi `setpoint ...` hoặc lệnh thủ công (`arm`, `hold`, `land`...) nhắm vào bất kỳ follower nào đang bám đội hình, `App` tự dừng `Coordinator` trước để tránh hai nguồn cùng phát setpoint xuống một drone.

---

### 4.4. Logic An toàn & Failsafe (`Safety` — `safety.py`)

Mọi chu kỳ 20 Hz của `Coordinator` và `SetpointController` đều phải đi qua các cổng kiểm tra của `Safety`:

| Kiểm tra | Hàm | Ngưỡng / Điều kiện mặc định | Phản ứng khi vi phạm |
|---|---|---|---|
| **Kết nối & Autopilot** | `connected()` | Có `heartbeat_at`, tuổi `<= 3.0 s`, `autopilot == 12` (PX4). | Từ chối lệnh / dừng vòng điều khiển. |
| **Độ mới trạng thái** | `ready()` | Khi cần vị trí: `position_at <= 0.6 s`; khi cần đang bay: `landed == 2` và `landed_at <= 3.0 s`; khi cần `body`/`spin`: `attitude_at <= 0.6 s`. | Dừng `Coordinator`/`SetpointController`, gửi `failsafe`. |
| **Sức khỏe Estimator** | `ready()`, `targets()` | `goodAttitudeEsimate == True`, `goodHorizPosRelEstimate == True` (khi dùng vị trí), `accelError != True`; thêm `goodHorizVelEstimate` + `goodVertVelEstimate` khi gửi velocity target (`<= 3.0 s`). | Không cho khởi động hoặc ngắt bám ngay lập tức. |
| **Pin** | `ready()` | `battery.percentRemaining >= min_battery` (20%) và `chargeState` không thuộc `{3, 4, 5, 6}` (low/critical/emergency/failed). | Dừng bám / yêu cầu hạ cánh hoặc failsafe. |
| **Vùng bay & Động học** | `bounds()`, `targets()` | `min_altitude (0.5) <= -z <= max_altitude (30)`, bán kính ngang $\sqrt{x^2+y^2} \le \text{max\_radius (100 m)}$, sai số target–thực tế $\le \text{max\_tracking\_error (10 m)}$, tốc độ $\le \text{max\_speed (2 m/s)}$. | Ngắt điều phối, không phát setpoint vi phạm xuống PX4. |
| **Tách khoảng cách** | `separation()` | Khoảng cách 3D giữa mọi cặp UAV (cả vị trí thực hoặc đích đặt trong hệ common) $\ge \text{min\_separation (1.0 m)}$. | Chặn lệnh `setpoint` mới hoặc dừng ngay vòng bám hiện tại. |
| **Pilot Takeover** | `tick()` | Trong pha `arming`/`active`, nếu `state.mode != "OFFBOARD"`. | Dừng điều phối ngay; **không gửi lệnh failsafe đè lên mode pilot vừa chọn**. |

---

### 4.5. Đồ thị Realtime, Tần số Telemetry & Log/CSV

- **Luồng dữ liệu đồ thị (`Telemetry` → `PlotService` → `PlotHistory`)**:
  - Mỗi packet có thay đổi trường sẽ đẩy `(sample_sequence, now, system_id, changes)` vào `Telemetry.sample_batches` (`deque(maxlen=20000)`).
  - Thread `plot-snapshots` chạy `10 Hz` lấy `snapshot_frame` kèm các batch chưa gửi theo `sample_cursor`. Nếu GUI queue (`maxsize=2`) bị đầy, giữ nguyên `sample_cursor` để batch sau gửi bù (không mất mẫu trừ khi tràn quá `20.000` batch).
  - `PlotHistory` giữ tối đa `120 s` / `12.002 điểm/trường` với từng mẫu thực nhận (hỗ trợ đến 100 Hz); khi mất dữ liệu quá `state_timeout`/`health_timeout` hoặc bị `missed_batches`, tự chèn `(t, NaN)` để ngắt đường vẽ thay vì nối thẳng hay vẽ 0.
- **Tần số Telemetry (`TelemetryRates`)**:
  - Do MAVLink `COMMAND_ACK` của `MAV_CMD_SET_MESSAGE_INTERVAL` (511) chỉ báo lại số lệnh `511` chứ không ghi rõ message ID nào, `TelemetryRates` gửi **tuần tự từng message một** mỗi drone (mặc định `vehicle` & `localPosition` 20 Hz, nhóm khác 5 Hz; giữ độc lập trong phiên và reset khi kết nối lại).
- **Log & Xuất CSV (`EventLog`, `exporter.py`)**:
  - Control/RX threads chỉ gọi `put_nowait` vào hàng đợi `1.024` phần tử; luồng `event-log` tự xoay vòng `4 × 8 MiB`.
  - Khi xuất CSV (`log export`, `--csv`, `run_cli.py export`), `export_csv` tự động đọc lần lượt các đoạn `.3 → .2 → .1 → chính`, chạy lại qua `Telemetry.ingest` để tái tạo đúng trạng thái và áp dụng `FrameTransform` (từ bản ghi `session` / `frame_calibrated`) để tính cột `common.x/y/z/vx/vy/vz/yaw_deg`.

---

## 5. Luồng vận hành mẫu chuẩn (End-to-End Mental Model)

Quy trình đầy đủ kết hợp **hiệu chuẩn theo thân**, **cất cánh Offboard không GPS**, **đội hình bám hướng mũi Leader** và **xuất CSV phân tích**:

```text
1. Khởi chạy & nối link:
   run_cli.py --config config/px4_2drones.json --connect udpin:0.0.0.0:14550 --plots --csv

2. Kiểm tra dữ liệu & hiệu chuẩn trước cất cánh (khi drone đứng yên trên mặt đất, disarmed):
   list
   calibrate body 1.5 3:right:2        # Đặt follower 3 bên phải leader 2 m; mặc định 2 hệ NED cùng trục
   calibrate status                    # Kiểm tra origin, verification_error_m <= 0.25 m, frame_confirmed=true

3. Cấu hình đội hình theo thân Leader (FLD):
   formation setup 1 3
   formation frame body                # Offset tính theo hướng thân Leader (Forward-Left-Down)
   formation offset 3 right 2          # Follower 3 giữ bên phải mũi Leader 2 m
   formation yaw on                    # Mũi Follower xoay bám theo yaw Leader

4. Cất cánh Offboard (không cần GPS/RC) và chạy đội hình:
   setpoint takeoff all 0.8 time=3
   setpoint wait 8
   formation start
   formation wait 5

5. Điều khiển Leader khi Followers đang bám theo:
   setpoint move 1 1.0 0 0 time=3      # Leader tiến 1 m về phía mũi nó -> Follower tự bám theo
   setpoint spin 1 90 time=8           # Leader xoay phải 90 độ -> Follower quay quanh Leader giữ đúng vị trí bên phải
   setpoint wait 10
   formation status                    # Xem sai số bám tracking_error

6. Kết thúc an toàn & thu thập dữ liệu:
   formation stop
   land all
   log export                          # Xuất telemetry_drone_1.csv, telemetry_drone_3.csv, setpoints.csv, tracking.csv
   quit
```
