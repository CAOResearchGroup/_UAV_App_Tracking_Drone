# Quy trình thiết lập và vận hành Python Multi-Drone CLI

Tài liệu hướng dẫn từng bước từ lúc mở ứng dụng, kết nối drone PX4, hiệu chỉnh độ lệch góc yaw & hệ tọa độ NED trước cất cánh, đặt khoảng cách đội hình, đến lúc gửi lệnh setpoint (tọa độ, thời gian đến đích, `thrust`) và hạ cánh an toàn.

Mỗi lệnh được trình bày theo đúng cấu trúc:
**Tên lệnh → Tác dụng lệnh → Cấu trúc lệnh → Ví dụ lệnh**

---

## Quy ước chung

* **Hệ tọa độ NED (North–East–Down), đơn vị mét (`m`), góc `radian` (riêng một số lệnh mô phỏng dùng độ `deg`):**
  * `N` (`x`): Bắc (`+` đi về Bắc, `-` đi về Nam)
  * `E` (`y`): Đông (`+` đi về Đông, `-` đi về Tây)
  * `D` (`z`): Xuống (`-` là **bay lên cao**, `+` là đi xuống; ví dụ cao 3 m so với gốc là `D = -3`)
* **Tham số `TARGET` (chọn drone nhận lệnh):**
  * Một ID cụ thể: `1`, `2`, `3`
  * Nhiều ID cách nhau dấu phẩy: `2,3`
  * Theo vai trò: `leader`, `followers`, `all`

---

## Bước 1: Mở ứng dụng & Kết nối drone

### 1.1. Mở app kết nối drone thật (qua UDP/TCP)
* **Tên lệnh:** Khởi chạy CLI kết nối phần cứng (`run_cli.py --connect`)
* **Tác dụng lệnh:** Mở giao diện dòng lệnh `fleet>`, nạp cấu hình drone từ `config/px4.json`, lắng nghe gói tin MAVLink 2 từ các drone PX4 (qua Wi-Fi/router hoặc cầu nối Serial → UDP như LR900-P), tự gửi yêu cầu luồng telemetry và mở thêm cửa sổ đồ thị realtime nếu có `--plots`.
* **Cấu trúc lệnh:**
  ```sh
  .venv/bin/python run_cli.py --config <FILE_CONFIG> --connect <URI> [--plots] [--log-dir <DIR>]
  ```
* **Ví dụ lệnh:**
  ```sh
  cd "/Users/vungocson0503/Desktop/CAO Research Group/Python_Multi_Drone"
  .venv/bin/python run_cli.py --config config/px4.json --connect udpin:0.0.0.0:14550 --plots
  ```

### 1.2. Mở app chế độ mô phỏng tích hợp
* **Tên lệnh:** Khởi chạy CLI mô phỏng (`run_cli.py --sim`)
* **Tác dụng lệnh:** Mở CLI với bộ mô phỏng động học nội bộ (3 drone mặc định: leader ID `1`, follower ID `2, 3`), không cần kết nối phần cứng thật; có thể chạy kèm file kịch bản `--script` hoặc chuỗi lệnh `--execute`.
* **Cấu trúc lệnh:**
  ```sh
  .venv/bin/python run_cli.py --sim [--config <FILE_CONFIG>] [--plots] [--script <FILE>] [--execute "<CMD>"]
  ```
* **Ví dụ lệnh:**
  ```sh
  .venv/bin/python run_cli.py --sim --plots
  ```

### 1.3. Kiểm tra danh sách drone đã kết nối
* **Tên lệnh:** `list`
* **Tác dụng lệnh:** Liệt kê các drone đã nhận được heartbeat kèm `id`, `mode`, `armed`, `landed_state`, vị trí `position_local_ned`, phần trăm pin, tuổi dữ liệu và cờ `stale`.
* **Cấu trúc lệnh:**
  ```text
  list
  ```
* **Ví dụ lệnh:**
  ```text
  list
  ```

### 1.4. Xem trạng thái chi tiết hệ thống hoặc một drone
* **Tên lệnh:** `status`
* **Tác dụng lệnh:** Nếu không truyền `ID`, in tổng quan endpoint, trạng thái đội hình, setpoint trực tiếp, kết quả hiệu chuẩn gần nhất và toàn bộ drone. Nếu truyền `ID`, in đầy đủ 52 trường telemetry chuẩn hóa của drone đó (trường chưa có sẽ là `null`).
* **Cấu trúc lệnh:**
  ```text
  status [ID]
  ```
* **Ví dụ lệnh:**
  ```text
  status
  status 1
  ```

### 1.5. Theo dõi trạng thái liên tục theo thời gian
* **Tên lệnh:** `watch`
* **Tác dụng lệnh:** Tự động in lại bảng `list` mỗi giây trong khoảng thời gian chỉ định (nhấn `Ctrl-C` để dừng sớm).
* **Cấu trúc lệnh:**
  ```text
  watch [seconds]
  ```
* **Ví dụ lệnh:**
  ```text
  watch 10
  ```

### 1.6. Yêu cầu lại luồng dữ liệu telemetry từ PX4
* **Tên lệnh:** `streams`
* **Tác dụng lệnh:** Gửi lệnh `MAV_CMD_SET_MESSAGE_INTERVAL` (command `511`) yêu cầu drone phát lại các bản tin telemetry theo tần số mặc định (hữu ích khi mới nối hoặc thấy thiếu trường dữ liệu).
* **Cấu trúc lệnh:**
  ```text
  streams <TARGET>
  ```
* **Ví dụ lệnh:**
  ```text
  streams all
  ```

### 1.7. Xem lịch sử thông báo & lỗi từ PX4
* **Tên lệnh:** `messages`
* **Tác dụng lệnh:** Xem lịch sử thông báo `STATUSTEXT` từ PX4 và lỗi thực thi lệnh của ứng dụng, hoặc theo dõi thông báo mới theo thời gian thực (`messages watch`).
* **Cấu trúc lệnh:**
  ```text
  messages [TARGET] [limit]
  messages watch <TARGET> [seconds]
  ```
* **Ví dụ lệnh:**
  ```text
  messages all 20
  messages watch 2 30
  ```

### 1.8. Mở / Đóng / Xem trạng thái cửa sổ đồ thị
* **Tên lệnh:** `plot`
* **Tác dụng lệnh:** Mở, đóng hoặc kiểm tra trạng thái cửa sổ đồ thị realtime trong phiên CLI đang chạy.
* **Cấu trúc lệnh:**
  ```text
  plot <open|close|status>
  ```
* **Ví dụ lệnh:**
  ```text
  plot open
  plot status
  plot close
  ```

### 1.9. Xem cấu hình giới hạn hiện tại
* **Tên lệnh:** `config`
* **Tác dụng lệnh:** In toàn bộ cấu hình hiện hành (`drones`, `origin`, `offset`, `yaw_offset`, `frame_confirmed`, `rate_hz`, `max_speed`, `min_separation`, `failsafe`...).
* **Cấu trúc lệnh:**
  ```text
  config
  ```
* **Ví dụ lệnh:**
  ```text
  config
  ```

### 1.10. Ngắt kết nối & Kết nối lại endpoint
* **Tên lệnh:** `disconnect` / `connect`
* **Tác dụng lệnh:** `disconnect` dừng đội hình/setpoint và đóng cổng kết nối hiện tại; `connect` mở kết nối tới `sim` hoặc URI UDP/TCP mới.
* **Cấu trúc lệnh:**
  ```text
  disconnect
  connect <sim|URI>
  ```
* **Ví dụ lệnh:**
  ```text
  disconnect
  connect udpin:0.0.0.0:14550
  ```

---

## Bước 2: Hiệu chỉnh góc lệch yaw & gốc hệ tọa độ NED trước cất cánh

> **Điều kiện bắt buộc trước khi chạy lệnh `calibrate`:** Tất cả drone phải đang **disarmed**, nằm yên trên mặt đất (`ON_GROUND`), và **đặt mũi các drone song song nhau theo cùng một hướng** trong suốt thời gian lấy mẫu (khoảng `1–2` giây).

### 2.1. Hiệu chuẩn dùng khoảng cách ban đầu đo tay (`manual`)
* **Tên lệnh:** `calibrate manual`
* **Tác dụng lệnh:** Thu mẫu góc yaw, vị trí local NED trong `seconds` giây (mặc định `1.5s`), kết hợp khoảng cách ban đầu `d_init` đo tay theo trục Bắc–Đông–Xuống của leader để tính `yaw_offset`, vector tịnh tiến `origin` cho từng follower và đặt `frame_confirmed = true`. Dùng tốt cho cả trường hợp **có hoặc không có GPS**.
* **Cấu trúc lệnh:**
  ```text
  calibrate manual [seconds] <ID1:N,E,D> [ID2:N,E,D ...]
  ```
* **Ví dụ lệnh:**
  ```text
  calibrate manual 1.5 2:-3,-2,0 3:-3,2,0
  ```

### 2.2. Hiệu chuẩn dùng sẵn `offset` trong cấu hình (`offset`)
* **Tên lệnh:** `calibrate offset`
* **Tác dụng lệnh:** Giống `calibrate manual`, nhưng lấy trực tiếp giá trị `offset` đang cấu hình của từng follower làm khoảng cách ban đầu `d_init` (phù hợp khi đặt sẵn các drone trên sân đúng theo vị trí đội hình mong muốn). Không cần GPS.
* **Cấu trúc lệnh:**
  ```text
  calibrate offset [seconds]
  ```
* **Ví dụ lệnh:**
  ```text
  calibrate offset 1.5
  ```

### 2.3. Hiệu chuẩn tự động khoảng cách bằng GPS (`gps`)
* **Tên lệnh:** `calibrate gps`
* **Tác dụng lệnh:** Thu mẫu yaw, vị trí local NED và tọa độ `GLOBAL_POSITION_INT` trong `seconds` giây, tự động tính khoảng cách ban đầu `d_init` từ độ lệch GPS giữa leader và từng follower, rồi cập nhật `yaw_offset`, `origin` và `frame_confirmed = true`.
* **Cấu trúc lệnh:**
  ```text
  calibrate gps [seconds]
  ```
* **Ví dụ lệnh:**
  ```text
  calibrate gps 1.5
  ```

### 2.4. Chỉ hiệu chuẩn độ lệch góc yaw (`yaw`)
* **Tên lệnh:** `calibrate yaw`
* **Tác dụng lệnh:** Chỉ đo và cập nhật độ lệch góc mũi `yaw_offset` giữa leader và từng follower; giữ nguyên `origin` và `frame_confirmed` hiện có.
* **Cấu trúc lệnh:**
  ```text
  calibrate yaw [seconds]
  ```
* **Ví dụ lệnh:**
  ```text
  calibrate yaw 1.5
  ```

### 2.5. Xem kết quả hiệu chuẩn gần nhất
* **Tên lệnh:** `calibrate status`
* **Tác dụng lệnh:** Hiển thị báo cáo lần hiệu chuẩn gần nhất (`yaw_offset_deg`, `origin`, `d_init`, độ lệch chuẩn yaw, độ lệch vị trí trong lúc đứng yên).
* **Cấu trúc lệnh:**
  ```text
  calibrate status
  ```
* **Ví dụ lệnh:**
  ```text
  calibrate status
  ```

### 2.6. Lệnh hỗ trợ thử sai lệch trong mô phỏng (`sim`)
* **Tên lệnh:** `sim bias` / `sim yaw` / `sim move` / `sim drop|freeze|reject`
* **Tác dụng lệnh:** Chỉ dùng khi chạy `--sim`: `sim bias` giả lập sai lệch la bàn (độ) và gốc local NED riêng của drone; `sim yaw` xoay hướng mũi yaw (độ) của drone mô phỏng; `sim move` dịch chuyển drone leader mô phỏng; `sim drop|freeze|reject` giả lập mất link, treo vị trí hoặc từ chối lệnh.
* **Cấu trúc lệnh:**
  ```text
  sim bias <ID> <YAW_DEG> [OX OY OZ]
  sim yaw <ID> <YAW_DEG>
  sim move <ID> <N> <E> <D>
  sim <drop|freeze|reject> <ID> <on|off>
  ```
* **Ví dụ lệnh:**
  ```text
  sim bias 2 25 10 -5 0
  sim bias 3 -18 -7 4 0
  sim yaw 1 40
  sim move 1 3 0 -3
  ```

---

## Bước 3: Đặt khoảng cách đội hình & Tham số trước khi bay

### 3.1. Chọn vai trò Leader và các Follower
* **Tên lệnh:** `formation setup`
* **Tác dụng lệnh:** Chỉ định ID nào làm leader và các ID nào làm follower (trong danh sách ID đã khai báo trong config), chỉ chạy khi đội hình đang `idle`.
* **Cấu trúc lệnh:**
  ```text
  formation setup <LEADER_ID> <FOLLOWER_ID_1> [FOLLOWER_ID_2 ...]
  ```
* **Ví dụ lệnh:**
  ```text
  formation setup 1 2 3
  ```

### 3.2. Đặt khoảng cách (offset) giữa từng Follower với Leader
* **Tên lệnh:** `formation offset`
* **Tác dụng lệnh:** Đặt vector độ lệch mong muốn `[N, E, D]` (mét) của follower `ID` so với leader trong hệ NED chung, chỉ chạy khi đội hình đang `idle`.
* **Cấu trúc lệnh:**
  ```text
  formation offset <ID> <N> <E> <D>
  ```
* **Ví dụ lệnh:**
  ```text
  formation offset 2 -3 -2 0
  formation offset 3 -3 2 0
  ```

### 3.3. Đặt thời gian đến đích mặc định cho đội hình
* **Tên lệnh:** `formation time`
* **Tác dụng lệnh:** Bật nội suy quỹ đạo theo thời gian (giây) để follower di chuyển tới vị trí đích trong đúng `SECONDS` giây khi chạy đội hình, hoặc tắt (`off`) để dùng giới hạn tốc độ `max_speed`. Chỉ đổi khi `idle`.
* **Cấu trúc lệnh:**
  ```text
  formation time <SECONDS|off>
  ```
* **Ví dụ lệnh:**
  ```text
  formation time 3
  formation time off
  ```

### 3.4. Bật/tắt chế độ follower quay mũi bám theo góc yaw của leader
* **Tên lệnh:** `formation yaw`
* **Tác dụng lệnh:** Khi bật `on`, mỗi follower sẽ tự động nhận góc yaw mục tiêu bằng góc yaw của leader đã bù `yaw_offset`, giúp mũi các drone song song khi leader xoay mũi. Chỉ đổi khi `idle`.
* **Cấu trúc lệnh:**
  ```text
  formation yaw <on|off>
  ```
* **Ví dụ lệnh:**
  ```text
  formation yaw on
  ```

### 3.5. Đọc và ghi parameter trên PX4
* **Tên lệnh:** `params`
* **Tác dụng lệnh:** Đọc toàn bộ danh sách parameter (`list`, có thể lọc theo từ khóa), đọc 1 parameter (`get`), hoặc ghi parameter (`set`, chỉ cho phép khi drone đang disarmed và `ON_GROUND`, có đọc lại để xác minh).
* **Cấu trúc lệnh:**
  ```text
  params list <ID> [FILTER]
  params get <ID> <NAME>
  params set <ID> <NAME> <VALUE>
  ```
* **Ví dụ lệnh:**
  ```text
  params list 2 MPC
  params get 2 MPC_XY_VEL_MAX
  params set 2 MPC_XY_VEL_MAX 4
  ```

---

## Bước 4: Arm, Cất cánh & Chế độ bay cơ bản

### 4.1. Arm động cơ
* **Tên lệnh:** `arm`
* **Tác dụng lệnh:** Gửi lệnh `MAV_CMD_COMPONENT_ARM_DISARM` (`400`) để arm các drone chỉ định và chờ cả ACK lẫn heartbeat xác nhận đã arm.
* **Cấu trúc lệnh:**
  ```text
  arm <TARGET>
  ```
* **Ví dụ lệnh:**
  ```text
  arm all
  ```

### 4.2. Cất cánh lên độ cao mong muốn
* **Tên lệnh:** `takeoff`
* **Tác dụng lệnh:** Gửi lệnh `MAV_CMD_NAV_TAKEOFF` (`22`) cho drone cất cánh lên độ cao `height_m` (mặc định `3` m) so với `HOME_POSITION`. *(Lưu ý: Nếu bay trong nhà không có GPS / không có `HOME_POSITION`, hãy cất cánh bằng tay cầm RC rồi mới gửi setpoint hoặc bật `formation start`.)*
* **Cấu trúc lệnh:**
  ```text
  takeoff <TARGET> [height_m]
  ```
* **Ví dụ lệnh:**
  ```text
  takeoff all 3
  ```

### 4.3. Tạm dừng trong script để chờ drone ổn định
* **Tên lệnh:** `wait`
* **Tác dụng lệnh:** Tạm dừng luồng nhận lệnh CLI trong `SECONDS` giây trong khi các vòng điều khiển và nhận telemetry nền vẫn chạy bình thường.
* **Cấu trúc lệnh:**
  ```text
  wait <SECONDS>
  ```
* **Ví dụ lệnh:**
  ```text
  wait 2.5
  ```

### 4.4. Chuyển chế độ giữ vị trí thủ công / treo tại chỗ
* **Tên lệnh:** `position` / `hold`
* **Tác dụng lệnh:** `position` chuyển drone sang mode `POSCTL`; `hold` chuyển sang `AUTO.LOITER` (treo giữ vị trí). Nếu drone đang nhận setpoint hoặc bám đội hình, lệnh này sẽ dừng luồng điều phối của drone đó để tránh xung đột.
* **Cấu trúc lệnh:**
  ```text
  position <TARGET>
  hold <TARGET>
  ```
* **Ví dụ lệnh:**
  ```text
  hold all
  position 1
  ```

---

## Bước 5: Gửi Setpoint & Điều phối đội hình

> **Lưu ý khi dùng `thrust` trên PX4 thật:** PX4 xử lý `SET_POSITION_TARGET_LOCAL_NED` (vị trí/vận tốc) và `SET_ATTITUDE_TARGET` (`thrust`) ở hai tầng điều khiển khác nhau. Trên mô phỏng có thể thử kết hợp cả `position` và `thrust`, còn trên PX4 thật nên gửi riêng `setpoint goto ... time=...` (điều khiển tọa độ/thời gian) hoặc `setpoint thrust ...` (điều khiển thrust thuần túy).

### 5.1. Gửi setpoint tọa độ NED (+ thời gian đến đích + thrust + yaw) tới từng drone hoặc leader
* **Tên lệnh:** `setpoint goto`
* **Tác dụng lệnh:** Đưa các drone trong `TARGET` (có thể là `leader`, từng `follower` riêng lẻ hoặc nhóm) vào chế độ `OFFBOARD` (priming 1,2 giây), chuyển tọa độ từ hệ NED chung sang local NED riêng của từng con (đã bù `origin` và `yaw_offset`), rồi điều khiển tới đích `(N, E, D)` đúng thời gian `time=SEC` (nếu có) kèm `thrust` (`0.0..1.0`) và `yaw` (`rad`).
* **Cấu trúc lệnh:**
  ```text
  setpoint goto <TARGET> <N> <E> <D> [time=SEC] [thrust=0..1] [yaw=RAD]
  ```
* **Ví dụ lệnh:**
  ```text
  setpoint goto 1 5 0 -3 time=3
  setpoint goto 2 2 -2 -3 time=3 thrust=0.55 yaw=0
  ```

### 5.2. Gửi setpoint đồng thời tới leader và mọi follower theo đội hình offset
* **Tên lệnh:** `setpoint fleet`
* **Tác dụng lệnh:** Gửi tọa độ `(N, E, D)` cho leader và tự động cộng `offset` tương ứng của từng follower (`(N, E, D) + offset`), có thể kèm `time=SEC`, `thrust=0..1` và `yaw=RAD`. Mỗi con được chuyển đổi riêng về hệ local NED của chính nó.
* **Cấu trúc lệnh:**
  ```text
  setpoint fleet <N> <E> <D> [time=SEC] [thrust=0..1] [yaw=RAD]
  ```
* **Ví dụ lệnh:**
  ```text
  setpoint fleet 4 0 -3 time=3 thrust=0.55
  ```

### 5.3. Gửi lệnh thrust trực tiếp
* **Tên lệnh:** `setpoint thrust`
* **Tác dụng lệnh:** Gửi trực tiếp bản tin `SET_ATTITUDE_TARGET` với lực đẩy chuẩn hóa `VALUE` (`0.0..1.0`) và góc `yaw` tùy chọn tới từng drone trong `TARGET`.
* **Cấu trúc lệnh:**
  ```text
  setpoint thrust <TARGET> <VALUE> [yaw=RAD]
  ```
* **Ví dụ lệnh:**
  ```text
  setpoint thrust all 0.55 yaw=0
  ```

### 5.4. Chờ hoàn tất quỹ đạo setpoint
* **Tên lệnh:** `setpoint wait`
* **Tác dụng lệnh:** Chờ cho đến khi các drone đang chạy setpoint trực tiếp vào `OFFBOARD` và hoàn thành quỹ đạo đến đích (`arrived = true`), tối đa `seconds` giây (mặc định `30` giây).
* **Cấu trúc lệnh:**
  ```text
  setpoint wait [TARGET] [seconds]
  ```
* **Ví dụ lệnh:**
  ```text
  setpoint wait 10
  setpoint wait 1 8
  ```

### 5.5. Xem trạng thái hoặc dừng phát setpoint trực tiếp
* **Tên lệnh:** `setpoint status` / `setpoint stop`
* **Tác dụng lệnh:** `setpoint status` xem tiến độ (`phase`, `elapsed`, `remaining_time`, `progress`, `arrived`, `tracking_error`). `setpoint stop` dừng phát setpoint trực tiếp và đưa các drone đang ở `OFFBOARD` về mode `failsafe` (`hold`/`land`/`rtl`).
* **Cấu trúc lệnh:**
  ```text
  setpoint status [TARGET]
  setpoint stop [TARGET]
  ```
* **Ví dụ lệnh:**
  ```text
  setpoint status
  setpoint stop
  ```

### 5.6. Chạy đội hình Leader–Follower tự động
* **Tên lệnh:** `formation start` / `formation wait` / `formation status` / `formation stop`
* **Tác dụng lệnh:**
  * `formation start`: Cho các follower priming 1,2s → vào `OFFBOARD` và liên tục bám theo vị trí leader + `offset` (leader vẫn giữ nguyên mode riêng; có thể kết hợp lái leader bằng `setpoint goto 1 ...`).
  * `formation wait`: Chờ cho đến khi các follower xác nhận vào `active`.
  * `formation status`: Xem phase, thuật toán, sai số bám của từng follower.
  * `formation stop`: Dừng bám và chuyển các follower còn ở `OFFBOARD` sang mode `failsafe`.
* **Cấu trúc lệnh:**
  ```text
  formation start
  formation wait [seconds]
  formation status
  formation stop
  ```
* **Ví dụ lệnh:**
  ```text
  formation start
  formation wait 5
  formation status
  formation stop
  ```

### 5.7. Nạp thuật toán Python tùy chỉnh cho đội hình
* **Tên lệnh:** `algorithm`
* **Tác dụng lệnh:** Nạp file Python định nghĩa hàm `step(context)` (`load`), quay về thuật toán offset mặc định (`builtin`), hoặc xem thuật toán đang nạp (`status`). Chỉ đổi khi đội hình đang `idle`.
* **Cấu trúc lệnh:**
  ```text
  algorithm load <PATH.py>
  algorithm builtin
  algorithm status
  ```
* **Ví dụ lệnh:**
  ```text
  algorithm load algorithms/python/offset_follow.py
  algorithm status
  algorithm builtin
  ```

---

## Bước 6: Hạ cánh, Disarm, Xem log & Thoát

### 6.1. Hạ cánh / Bay về điểm xuất phát
* **Tên lệnh:** `land` / `rtl`
* **Tác dụng lệnh:** `land` chuyển drone sang `AUTO.LAND` để hạ cánh thẳng đứng tại chỗ; `rtl` chuyển sang `AUTO.RTL` để bay về home và hạ cánh.
* **Cấu trúc lệnh:**
  ```text
  land <TARGET>
  rtl <TARGET>
  ```
* **Ví dụ lệnh:**
  ```text
  land all
  ```

### 6.2. Disarm động cơ sau khi đã chạm đất
* **Tên lệnh:** `disarm`
* **Tác dụng lệnh:** Gửi lệnh tắt động cơ (`400`, tham số `0.0`); chỉ cho phép khi drone đang xác nhận `ON_GROUND`.
* **Cấu trúc lệnh:**
  ```text
  disarm <TARGET>
  ```
* **Ví dụ lệnh:**
  ```text
  disarm all
  ```

### 6.3. Xem đường dẫn log & Phát lại log sau chuyến bay
* **Tên lệnh:** `log` / `replay`
* **Tác dụng lệnh:** `log` in đường dẫn file `.jsonl` của phiên hiện tại. `run_cli.py replay` đọc lại dữ liệu log chỉ đọc mà không cần kết nối drone.
* **Cấu trúc lệnh:**
  ```text
  log
  ```
  ```sh
  .venv/bin/python run_cli.py replay <PATH.jsonl> [--kind <EVENT>] [--speed <FACTOR>]
  ```
* **Ví dụ lệnh:**
  ```text
  log
  ```
  ```sh
  .venv/bin/python run_cli.py replay logs/SESSION.jsonl --kind frame_calibrated --kind formation_state
  ```

### 6.4. Thoát chương trình
* **Tên lệnh:** `quit` (hoặc `exit`)
* **Tác dụng lệnh:** Dừng an toàn vòng điều khiển đội hình/setpoint, đóng kết nối, xả hết log ra đĩa và thoát ứng dụng.
* **Cấu trúc lệnh:**
  ```text
  quit
  ```
* **Ví dụ lệnh:**
  ```text
  quit
  ```

---

## Kịch bản mẫu hoàn chỉnh

### A. Chạy thử toàn bộ quy trình trên mô phỏng (`--sim`)

Mở app:
```sh
cd "/Users/vungocson0503/Desktop/CAO Research Group/Python_Multi_Drone"
.venv/bin/python run_cli.py --sim --plots
```

Nhập tuần tự trong `fleet>`:
```text
list
sim bias 2 25 10 -5 0
sim bias 3 -18 -7 4 0
calibrate manual 1.5 2:-3,-2,0 3:-3,2,0
calibrate status
formation setup 1 2 3
formation offset 2 -3 -2 0
formation offset 3 -3 2 0
formation yaw on
arm all
takeoff all 3
wait 2.5
setpoint fleet 4 0 -3 time=3 thrust=0.55
setpoint wait 10
setpoint status
setpoint stop
formation start
formation wait 5
setpoint goto 1 6 2 -3 time=2
setpoint wait 8
formation status
formation stop
setpoint stop
land all
wait 3
list
quit
```

### B. Quy trình chuẩn ngoài sân với drone PX4 thật

1. Đặt các drone **disarmed trên mặt đất**, hướng mũi song song nhau.
2. Mở app kết nối telemetry:
   ```sh
   cd "/Users/vungocson0503/Desktop/CAO Research Group/Python_Multi_Drone"
   .venv/bin/python run_cli.py --config config/px4.json --connect udpin:0.0.0.0:14550 --plots
   ```
3. Nhập trong `fleet>`:
   ```text
   list
   streams all
   calibrate gps 1.5
   calibrate status
   formation setup 1 2 3
   formation offset 2 -3 -2 0
   formation offset 3 -3 2 0
   formation yaw on
   arm all
   takeoff all 3
   wait 4
   setpoint fleet 5 0 -3 time=4
   setpoint wait 12
   setpoint stop
   land all
   quit
   ```
*(Nếu bay trong nhà không GPS: thay `calibrate gps 1.5` bằng `calibrate manual 1.5 2:-3,-2,0 3:-3,2,0` và cất cánh bằng tay cầm RC trước khi chạy `setpoint` hoặc `formation start`.)*
