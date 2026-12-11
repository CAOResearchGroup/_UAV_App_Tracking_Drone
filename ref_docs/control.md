# Danh sách câu lệnh Python Multi-Drone CLI

## Quy ước chung

- `TARGET`: `ID` (`1`), nhiều ID cách nhau dấu phẩy (`2,3`), hoặc `leader`, `followers`, `all`.
- Hệ tọa độ **NED**: `N` (North), `E` (East), `D` (Down; bay lên là `D < 0`), đơn vị mét (`m`).
- Hệ thân **FLU** (`body`): `F` (Forward), `L` (Left), `U` (Up; bay lên là `U > 0`); hướng tắt `DIR`: `left`, `right`, `front`/`forward`, `back`/`behind`, `up`, `down`.
- Tùy chọn `setpoint`: `time=SEC` (hoặc `t=SEC`), `thrust=0..1`, `yaw=RAD`. Dấu `<>` là bắt buộc, `[]` là tùy chọn.

---

## 1. Khởi chạy CLI & Công cụ dòng lệnh (Terminal)

*(Nếu đã cài package bằng `pip install -e .`, có thể thay `python3 run_cli.py` bằng `fleet`.)*

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Chạy CLI mô phỏng hoặc kết nối PX4 (`--execute` có thể lặp) | `python3 run_cli.py [--sim \| --connect <URI>] [--config <FILE>] [--script <FILE>] [--execute "<CMD>"] [--log-dir <DIR>] [--plots] [--csv]` | `python3 run_cli.py --sim --plots`<br>`python3 run_cli.py --config config/px4.json --connect udpin:0.0.0.0:14550 --plots` |
| Phát lại log JSONL (chỉ đọc) | `python3 run_cli.py replay <PATH.jsonl> [--speed <FACTOR>] [--kind <EVENT>]` | `python3 run_cli.py replay logs/session.jsonl --kind vehicle_state --speed 2` |
| Xuất log JSONL sang file CSV | `python3 run_cli.py export <PATH.jsonl> [-o <OUT_DIR>] [--drone <ID>] [--sparse] [--no-rotated]` | `python3 run_cli.py export logs/session.jsonl -o logs/csv_out --drone 1` |

---

## 2. Kết nối, cấu hình & hệ thống (`fleet>`)

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Kết nối lại simulator hoặc URI MAVLink (`udpin:`, `udpout:`, `tcp:`, `tcpin:`) | `connect <sim\|URI>` | `connect udpin:0.0.0.0:14550` |
| Dừng điều phối/setpoint và ngắt kết nối | `disconnect` | `disconnect` |
| Yêu cầu drone phát lại các luồng MAVLink mặc định | `streams <TARGET>` | `streams all` |
| Xem cấu hình drone, origin, offset và giới hạn an toàn | `config` | `config` |
| Xem danh sách lệnh hỗ trợ | `help` | `help` |
| Dừng đội hình/setpoint và thoát CLI | `quit` / `exit` | `quit` |

---

## 3. Giám sát, thông báo & đồ thị

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Danh sách drone, mode, armed, landed, vị trí NED, pin, trạng thái `stale` | `list` | `list` |
| Tổng quan hệ thống hoặc đủ 52 trường telemetry của drone `ID` | `status [ID]` | `status 1` |
| In lại `list` mỗi giây (mặc định `10`s, `Ctrl-C` để dừng) | `watch [seconds]` | `watch 15` |
| Lịch sử thông báo PX4/lỗi lệnh (`limit` `1..100`, mặc định `50`) | `messages [TARGET] [limit]` | `messages all 20` |
| Theo dõi thông báo mới realtime (`0..3600`s, mặc định `30`s) | `messages watch <TARGET> [seconds]` | `messages watch 2 30` |
| Mở, đóng hoặc xem trạng thái cửa sổ đồ thị realtime | `plot <open\|close\|status>` | `plot open` |

---

## 4. Điều khiển bay cơ bản & khẩn cấp

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Arm động cơ | `arm <TARGET>` | `arm all` |
| Disarm động cơ (chỉ khi `ON_GROUND`) | `disarm <TARGET>` | `disarm all` |
| Cất cánh (mặc định `3` m; nếu chưa arm/chưa có home sẽ chuyển mode `TAKEOFF`) | `takeoff <TARGET> [height_m]` | `takeoff all 3` |
| Chuyển mode giữ vị trí thủ công (`POSCTL`) | `position <TARGET>` | `position 1` |
| Chuyển mode treo giữ vị trí (`AUTO.LOITER`) | `hold <TARGET>` | `hold all` |
| Hạ cánh thẳng đứng tại chỗ (`AUTO.LAND`) | `land <TARGET>` | `land all` |
| Bay về home và hạ cánh (`AUTO.RTL`) | `rtl <TARGET>` | `rtl followers` |
| Ngắt động cơ khẩn cấp ngay lập tức (Force Disarm `400 param2=21196`) | `kill <TARGET>` | `kill 3` |
| Khởi động lại autopilot PX4 (`246 param1=1`; chỉ khi disarmed trên mặt đất) | `reboot <TARGET>` | `reboot 2` |

---

## 5. Đọc & ghi Parameter PX4

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Liệt kê toàn bộ parameter, lọc theo tên nếu có `FILTER` | `params list <ID> [FILTER]` | `params list 2 MPC` |
| Đọc giá trị một parameter | `params get <ID> <NAME>` | `params get 2 MPC_XY_VEL_MAX` |
| Ghi parameter và đọc lại xác minh (chỉ khi disarmed & `ON_GROUND`) | `params set <ID> <NAME> <VALUE>` | `params set 2 MPC_XY_VEL_MAX 4` |

---

## 6. Hiệu chuẩn hệ tọa độ & góc yaw (`calibrate`)

*(Yêu cầu các drone disarmed, đứng yên `ON_GROUND`; thời gian lấy mẫu `0.5..10`s, mặc định `1.5`s.)*

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Hiệu chuẩn dùng `offset` trong config làm `d_init` | `calibrate offset [seconds]` | `calibrate offset 1.5` |
| Hiệu chuẩn tính `d_init` tự động từ tọa độ GPS | `calibrate gps [seconds]` | `calibrate gps 1.5` |
| Chỉ hiệu chuẩn độ lệch `yaw_offset`, giữ nguyên `origin` | `calibrate yaw [seconds]` | `calibrate yaw 1.5` |
| Hiệu chuẩn dùng `d_init` nhập tay theo NED | `calibrate manual [seconds] <ID:N,E,D> [...]` | `calibrate manual 1.5 2:-3,-2,0 3:-3,2,0` |
| Hiệu chuẩn theo thân Leader (FLU); thêm `--parallel` để bù lệch la bàn khi mũi song song | `calibrate body [seconds] [--parallel] <ID:F,L,U\|ID:DIR:DIST[:DZ]> [...]` | `calibrate body 1.5 --parallel 3:right:2` |
| Xem kết quả hiệu chuẩn gần nhất | `calibrate status` | `calibrate status` |

---

## 7. Điều khiển Setpoint Offboard trực tiếp (`setpoint`)

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Cất cánh bằng `OFFBOARD` (mặc định `1.0` m; không cần GPS/HOME/RC) | `setpoint takeoff <TARGET> [height_m] [time=SEC] [yaw=RAD]` | `setpoint takeoff 3 1.0 time=3` |
| Bay tới tọa độ NED chung (kèm thời gian đến, thrust, yaw tùy chọn) | `setpoint goto <TARGET> <N> <E> <D> [time=SEC] [thrust=0..1] [yaw=RAD]` | `setpoint goto 1 5 0 -3 time=4` |
| Dịch chuyển tương đối theo thân FLU từ vị trí hiện tại | `setpoint move <TARGET> <F> <L> <U> [time=SEC] [yaw=RAD]` | `setpoint move 1 0.5 0 0 time=3` |
| Đứng yên tại chỗ, xoay yaw `-3600..3600` độ (mặc định `12°/s`, tối đa `60°/s`) | `setpoint spin <TARGET> <ANGLE_DEG> [time=SEC]` | `setpoint spin 1 360 time=30` |
| Bay quỹ đạo cong từ file CSV ở `20 Hz` | `setpoint path <TARGET> <FILE.csv> [frame=ned\|body] [relative=on\|off]` | `setpoint path 1 trajectories/circle_flu.csv` |
| Gửi tọa độ cho leader và tự cộng `offset` cho mọi follower | `setpoint fleet <N> <E> <D> [time=SEC] [thrust=0..1] [yaw=RAD]` | `setpoint fleet 4 0 -3 time=3 yaw=0` |
| Gửi thrust chuẩn hóa `0..1` trực tiếp | `setpoint thrust <TARGET> <VALUE> [yaw=RAD]` | `setpoint thrust all 0.55 yaw=0` |
| Chờ hoàn tất quỹ đạo đến đích (mặc định `30`s) | `setpoint wait [seconds]` / `setpoint wait <TARGET> <seconds>` | `setpoint wait 1 10` |
| Xem trạng thái và tiến độ setpoint trực tiếp | `setpoint status [TARGET]` | `setpoint status` |
| Dừng phát setpoint trực tiếp | `setpoint stop [TARGET]` | `setpoint stop` |

---

## 8. Điều phối đội hình (`formation`) & Thuật toán (`algorithm`)

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Chọn vai trò leader và các follower (khi `idle`) | `formation setup <LEADER> <F1> [F2 ...]` | `formation setup 1 2 3` |
| Chọn hệ offset cố định `ned` hoặc xoay theo thân leader `body` (FLU, khi `idle`) | `formation frame <ned\|body>` | `formation frame body` |
| Đặt offset 3D theo `frame` hiện tại (`N E D` hoặc `F L U`, khi `idle`) | `formation offset <ID> <X> <Y> <Z>` | `formation offset 2 -3 -2 0` |
| Đặt offset theo hướng `left\|right\|front\|back\|up\|down` (cần `frame body`, khi `idle`) | `formation offset <ID> <DIR> <DIST> [DZ]` | `formation offset 3 right 2` |
| Đặt thời gian đến đích (giây) hoặc tắt nội suy (`off`/`none`/`auto`/`0`, khi `idle`) | `formation time <SECONDS\|off>` | `formation time 4` |
| Bật/tắt follower xoay mũi bám góc yaw của leader (khi `idle`) | `formation yaw <on\|off>` | `formation yaw on` |
| Bắt đầu luồng Offboard leader–follower | `formation start` | `formation start` |
| Chờ xác nhận đội hình `active` (`0..60`s, mặc định `5`s) | `formation wait [seconds]` | `formation wait 5` |
| Xem trạng thái và sai số bám đội hình | `formation status` | `formation status` |
| Dừng đội hình và chuyển follower về mode failsafe | `formation stop` | `formation stop` |
| Nạp file Python chứa hàm `step(context)` (khi `idle`) | `algorithm load <PATH.py>` | `algorithm load algorithms/python/offset_follow.py` |
| Dùng lại thuật toán offset mặc định (khi `idle`) | `algorithm builtin` | `algorithm builtin` |
| Xem thuật toán đang nạp | `algorithm status` | `algorithm status` |

---

## 9. Log, Script & Mô phỏng (`--sim`)

| Chức năng | Form câu lệnh | Ví dụ |
| --- | --- | --- |
| Xem đường dẫn file log `.jsonl` phiên hiện tại | `log` | `log` |
| Xuất log phiên hiện tại ra các file `.csv` | `log export [OUT_DIR] [--sparse]` | `log export logs/flight_1` |
| Tạm dừng script (`0..3600`s) trong khi vòng điều khiển nền vẫn chạy | `wait <SECONDS>` | `wait 2.5` |
| Chặn chạy script nếu không dùng mô phỏng `--sim` | `require-sim` | `require-sim` |
| Di chuyển drone mô phỏng đang armed & trên không | `sim move <ID> <N> <E> <D>` | `sim move 1 3 0 -3` |
| Giả lập lệch la bàn (độ) và gốc local NED | `sim bias <ID> <YAW_DEG> [OX OY OZ]` | `sim bias 2 25 10 -5 0` |
| Đặt góc mũi yaw (độ) cho drone mô phỏng | `sim yaw <ID> <YAW_DEG>` | `sim yaw 1 45` |
| Giả lập mất link (`drop`), đứng pose (`freeze`) hoặc từ chối lệnh (`reject`) | `sim <drop\|freeze\|reject> <ID> <on\|off>` | `sim freeze 1 on` |
