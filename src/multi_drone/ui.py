from __future__ import annotations

import argparse
import json
import math
import shlex
import sys
import time
import threading
from pathlib import Path

from .app import App
from .config import Config
from .exporter import export_csv
from .frames import parse_flu_spec
from .logger import json_safe, replay
from .models import Target, Vec3
from .simulator import SimTransport


HELP = """Commands (NED: x=North, y=East, z=Down; distances m):
  list                              Danh sách drone, mode, vị trí, tuổi dữ liệu
  status [ID]                       Trạng thái và đủ 52 trường (thiếu = null)
  watch [seconds]                   In trạng thái mỗi giây; Ctrl-C để dừng xem
  messages [TARGET] [limit]          Lịch sử thông báo PX4/lỗi lệnh (tối đa 100)
  messages watch TARGET [seconds]    Theo dõi thông báo mới, mặc định 30 giây
  plot open|close|status            Đồ thị realtime, kéo thả/gộp theo từng drone
  arm|disarm TARGET                 TARGET = ID, 1,2,3, all, leader, followers
  kill TARGET                       Ngắt khẩn cấp (Force Disarm 400 param2=21196), tắt động cơ ngay lập tức
  reboot TARGET                     Khởi động lại autopilot PX4 (246 param1=1); chỉ khi disarmed
  takeoff TARGET [height_m]         Cất cánh (hoặc đổi sang mode TAKEOFF nếu chưa arm)
  position|hold|land|rtl TARGET     Chuyển mode; position = PX4 POSCTL
  params list ID [filter]           Đọc toàn bộ parameter, lọc theo tên
  params get ID NAME                Đọc một parameter
  params set ID NAME VALUE          Ghi và đọc lại; chỉ khi disarmed/on-ground
  formation setup LEADER F1 [F2]    Chọn vai trò từ các ID có trong config
  formation frame ned|body          Chọn hệ tọa độ offset: NED cố định hoặc FLU theo thân leader
  formation offset ID N E D|DIR R   Đặt offset (NED/FLU hoặc left|right|front|back|up|down R khi frame=body)
  formation time SECONDS|off        Đặt thời gian đến đích (giây) cho đội hình, khi idle
  formation yaw on|off              Bật/tắt bám hướng mũi yaw của leader (đã bù lệch)
  formation start|stop|status       Bắt đầu/dừng/xem luồng Offboard leader-follower
  formation wait [seconds]          Chờ xác nhận active; lỗi nếu vào Offboard thất bại
  calibrate offset|gps|yaw [sec]    Hiệu chuẩn lệch góc yaw & gốc NED trước cất cánh (1-2s)
  calibrate manual [sec] ID:N,E,D   Hiệu chuẩn dùng khoảng cách ban đầu d_init theo NED
  calibrate body [sec] [--parallel] ID:F,L,U|DIR:R
                                    Hiệu chuẩn dùng vị trí ban đầu theo thân Leader (FLU)
  calibrate status                  Xem kết quả hiệu chuẩn gần nhất
  setpoint takeoff TARGET [height_m] [time=SEC] [yaw=RAD]
                                    Cất cánh bằng OFFBOARD (không cần GPS/HOME/RC)
  setpoint goto TARGET N E D [time=SEC] [thrust=0..1] [yaw=RAD]
                                    Gửi tọa độ NED (+ thời gian đến, thrust) tới leader/follower
  setpoint move TARGET F L U [time=SEC] [yaw=RAD]
                                    Bay dịch tương đối theo thân (Forward-Left-Up) từ vị trí hiện tại
  setpoint spin TARGET ANGLE_DEG [time=SEC]
                                    Đứng yên tại chỗ, xoay yaw mượt quanh trục Z (độ) trong time giây
  setpoint path TARGET FILE.csv [frame=ned|body] [relative=on|off]
                                    Chạy quỹ đạo cong từ file CSV (cột t,x,y,z hoặc t,f,l,u,yaw) ở 20 Hz
  setpoint fleet N E D [time=SEC] [thrust=0..1] [yaw=RAD]
                                    Gửi tọa độ (+ offset) tới leader và mọi follower
  setpoint thrust TARGET VALUE [yaw=RAD]
                                    Gửi thrust (0..1) trực tiếp tới từng drone
  setpoint wait [TARGET] [seconds]  Chờ tới khi hoàn tất quỹ đạo đến đích
  setpoint status|stop [TARGET]     Xem trạng thái / dừng phát setpoint trực tiếp
  algorithm load PATH.py            Nạp hàm step(context), chạy trong worker riêng
  algorithm builtin|status          Dùng thuật toán offset mặc định / xem plugin
  streams TARGET                    Yêu cầu các luồng MAVLink đã chọn
  connect sim|URI                   Kết nối lại; URI: udpin:0.0.0.0:14550
  disconnect                        Dừng điều phối, ngắt kết nối
  config                            Xem origin, offset và các giới hạn
  log                               Xem đường dẫn session JSONL
  log export [OUT_DIR] [--sparse]   Xuất log phiên hiện tại ra các file .csv
  sim move ID N E D                 Di chuyển drone mô phỏng (leader)
  sim bias ID YAW_DEG [OX OY OZ]    Giả lập lệch la bàn (độ) & gốc local NED
  sim yaw ID YAW_DEG                Đặt góc mũi yaw (độ) cho drone mô phỏng
  sim drop|freeze|reject ID on|off   Thử mất link / stale state / command rejection
  wait SECONDS                      Chờ trong script trong khi vòng điều khiển chạy
  require-sim                       Chặn chạy script demo nhầm trên drone thật
  help                              Xem lệnh
  quit                              Dừng đội hình và thoát
"""


def print_json(value):
    print(json.dumps(json_safe(value), ensure_ascii=False, allow_nan=False), flush=True)


def _parse_setpoint_options(tokens):
    arrival_time = thrust = yaw = None
    seen = set()
    for token in tokens:
        if "=" not in token:
            raise ValueError(f"Expected key=value option, got {token!r}")
        key, raw = token.split("=", 1)
        key = key.lower()
        if key == "t":
            key = "time"
        if key not in ("time", "thrust", "yaw"):
            raise ValueError(f"Unknown setpoint option {key!r}; use time=, thrust=, yaw=")
        if key in seen:
            raise ValueError(f"Duplicate setpoint option {key!r}")
        seen.add(key)
        val = float(raw)
        if key == "time":
            arrival_time = val
        elif key == "thrust":
            thrust = val
        else:
            yaw = val
    return arrival_time, thrust, yaw


class Shell:
    def __init__(self, app):
        self.app = app

    def execute(self, line):
        words = shlex.split(line, comments=True)
        if not words:
            return True
        command, *args = words
        app = self.app
        if command in ("quit", "exit"):
            return False
        if command == "help":
            print(HELP)
        elif command == "list":
            self.list_vehicles()
        elif command == "status":
            states = app.registry.snapshot()
            if args:
                print_json(states[int(args[0])].as_dict(time.monotonic()))
            else:
                print_json({"endpoint": app.endpoint, "connected": app.transport is not None,
                            "last_error": app.last_error, "logging": app.logger.status(),
                            "formation": app.coordinator.status() if app.coordinator else None,
                            "setpoints": app.setpoints.status() if app.setpoints else None,
                            "calibration": app.calibrator.last_result if app.calibrator else None,
                            "vehicles": {str(n): s.as_dict(time.monotonic()) for n, s in states.items()}})
        elif command == "plot":
            operation = args[0] if len(args) == 1 else ""
            if operation == "open":
                print_json(app.plots.open())
            elif operation == "close":
                app.plots.close()
                print_json(app.plots.status())
            elif operation == "status":
                print_json(app.plots.status())
            else:
                raise ValueError("Usage: plot open|close|status")
        elif command == "messages":
            if args and args[0] == "watch":
                if not 2 <= len(args) <= 3:
                    raise ValueError("Usage: messages watch TARGET [seconds]")
                ids = app.targets(args[1])
                duration = float(args[2]) if len(args) == 3 else 30.
                if not math.isfinite(duration) or not 0 < duration <= 3600:
                    raise ValueError("Watch duration must be 0..3600 seconds")
                started = time.monotonic()
                seen = {}
                try:
                    while time.monotonic()-started < duration:
                        for message in app.messages(ids, 100):
                            n, seq = message["system_id"], message["sequence"]
                            if message["received_at"] >= started and seq > seen.get(n, 0):
                                print_json({"notification": message})
                                seen[n] = seq
                        time.sleep(.1)
                except KeyboardInterrupt:
                    pass
            else:
                if len(args) > 2:
                    raise ValueError("Usage: messages [TARGET] [limit]")
                ids = app.targets(args[0]) if args else None
                print_json({"messages": app.messages(ids, int(args[1]) if len(args) == 2 else 50)})
        elif command == "watch":
            duration = float(args[0]) if args else 10.
            if not math.isfinite(duration) or duration < 0:
                raise ValueError("watch duration must be finite and nonnegative")
            deadline = time.monotonic()+duration
            try:
                while time.monotonic() < deadline:
                    self.list_vehicles()
                    time.sleep(min(1, max(0, deadline-time.monotonic())))
            except KeyboardInterrupt:
                pass
        elif command in ("arm", "disarm", "kill", "reboot", "takeoff", "position", "hold", "land", "rtl"):
            if not args:
                raise ValueError(f"Usage: {command} TARGET" + (" [height_m]" if command == "takeoff" else ""))
            result = app.command(command, app.targets(args[0]), float(args[1]) if len(args) > 1 else 3.)
            print_json(result)
            if result["status"] != "accepted":
                raise RuntimeError(f"{command}: {result['status']}; inspect per-drone results")
        elif command == "params":
            operation, raw_id, *rest = args
            n = int(raw_id)
            if operation == "list":
                entries = app.parameter("list", n)
                if rest:
                    entries = {k: v for k, v in entries.items() if rest[0].upper() in k.upper()}
                print_json(entries)
            elif operation == "get" and len(rest) == 1:
                print_json(app.parameter("get", n, rest[0]))
            elif operation == "set" and len(rest) == 2:
                print_json(app.parameter("set", n, rest[0], float(rest[1])))
            else:
                raise ValueError("Usage: params list|get|set ID [NAME] [VALUE]")
        elif command == "formation":
            if app.transport is None:
                raise RuntimeError("Not connected")
            operation, *rest = args
            coordinator = app.coordinator
            if operation == "setup":
                coordinator.configure(int(rest[0]), [int(n) for n in rest[1:]])
            elif operation == "offset":
                with coordinator.lock:
                    coordinator.require_idle()
                    target_id = int(rest[0])
                    if len(rest) in (3, 4) and rest[1].lower() in ("left", "right", "front", "forward", "back", "behind", "up", "down"):
                        if coordinator.offset_frame != "body":
                            raise ValueError("Directional offsets require 'formation frame body' first")
                        app.config.drone(target_id).offset = parse_flu_spec(":".join(rest[1:]))
                    else:
                        app.config.drone(target_id).offset = Vec3.parse([float(v) for v in rest[1:]])
            elif operation == "frame":
                if len(rest) != 1 or rest[0].lower() not in ("ned", "body"):
                    raise ValueError("Usage: formation frame ned|body")
                coordinator.set_offset_frame(rest[0].lower())
            elif operation == "time":
                if len(rest) != 1:
                    raise ValueError("Usage: formation time SECONDS|off")
                value = None if rest[0].lower() in ("off", "none", "auto", "0") else float(rest[0])
                coordinator.set_arrival_time(value)
            elif operation == "yaw":
                if len(rest) != 1 or rest[0].lower() not in ("on", "off"):
                    raise ValueError("Usage: formation yaw on|off")
                coordinator.set_match_leader_yaw(rest[0].lower() == "on")
            elif operation == "start":
                coordinator.start()
            elif operation == "stop":
                coordinator.stop()
            elif operation == "wait":
                timeout = float(rest[0]) if rest else 5.
                if not math.isfinite(timeout) or not 0 < timeout <= 60:
                    raise ValueError("Formation wait timeout must be 0..60 seconds")
                deadline = time.monotonic()+timeout
                while coordinator.phase not in ("active", "idle") and time.monotonic() < deadline:
                    time.sleep(.02)
                if coordinator.phase != "active":
                    raise RuntimeError(coordinator.reason or "Formation did not become active")
            elif operation != "status":
                raise ValueError("formation setup|frame|offset|time|yaw|start|stop|status")
            print_json(coordinator.status())
        elif command == "setpoint":
            if app.transport is None or app.setpoints is None:
                raise RuntimeError("Not connected")
            if not args:
                raise ValueError("Usage: setpoint takeoff|goto|move|spin|path|fleet|thrust|wait|status|stop ...")
            operation, *rest = args
            if operation == "takeoff":
                if not rest:
                    raise ValueError("Usage: setpoint takeoff TARGET [height_m] [time=SEC] [yaw=RAD]")
                ids = app.targets(rest[0])
                if len(rest) >= 2 and "=" not in rest[1]:
                    height = float(rest[1])
                    opt_tokens = rest[2:]
                else:
                    height = 1.0
                    opt_tokens = rest[1:]
                arrival_time, opt_thrust, yaw = _parse_setpoint_options(opt_tokens)
                if opt_thrust is not None:
                    raise ValueError("setpoint takeoff only accepts optional time= and yaw=")
                print_json(app.takeoff_offboard(ids, height=height, arrival_time=arrival_time, yaw=yaw))
            elif operation == "goto":
                if len(rest) < 4:
                    raise ValueError("Usage: setpoint goto TARGET N E D [time=SEC] [thrust=0..1] [yaw=RAD]")
                ids = app.targets(rest[0])
                pos = Vec3.parse([float(v) for v in rest[1:4]])
                arrival_time, thrust, yaw = _parse_setpoint_options(rest[4:])
                targets = {n: Target(n, position=pos, yaw=yaw, thrust=thrust, arrival_time=arrival_time) for n in ids}
                print_json(app.send_setpoints(targets))
            elif operation == "move":
                if len(rest) < 4:
                    raise ValueError("Usage: setpoint move TARGET F L U [time=SEC] [yaw=RAD]")
                ids = app.targets(rest[0])
                delta_flu = Vec3.parse([float(v) for v in rest[1:4]])
                arrival_time, opt_thrust, yaw = _parse_setpoint_options(rest[4:])
                if opt_thrust is not None:
                    raise ValueError("setpoint move only accepts optional time= and yaw=")
                print_json(app.move_relative(ids, delta_flu, arrival_time=arrival_time, yaw=yaw))
            elif operation == "spin":
                if len(rest) < 2:
                    raise ValueError("Usage: setpoint spin TARGET ANGLE_DEG [time=SEC]")
                ids = app.targets(rest[0])
                angle_deg = float(rest[1])
                arrival_time, opt_thrust, opt_yaw = _parse_setpoint_options(rest[2:])
                if opt_thrust is not None or opt_yaw is not None:
                    raise ValueError("setpoint spin only accepts optional time=")
                print_json(app.spin(ids, angle_deg, arrival_time=arrival_time))
            elif operation == "path":
                if len(rest) < 2:
                    raise ValueError("Usage: setpoint path TARGET FILE.csv [frame=ned|body] [relative=on|off]")
                ids = app.targets(rest[0])
                csv_path = rest[1]
                frame_opt = None
                rel_opt = None
                seen_opts = set()
                for token in rest[2:]:
                    if "=" not in token:
                        raise ValueError(f"Expected key=value option, got {token!r}")
                    key, raw = token.split("=", 1)
                    key = key.lower()
                    if key in seen_opts:
                        raise ValueError(f"Duplicate setpoint path option {key!r}")
                    seen_opts.add(key)
                    if key == "frame":
                        frame_opt = raw.lower()
                    elif key == "relative":
                        val_l = raw.lower()
                        if val_l in ("on", "true", "1"):
                            rel_opt = True
                        elif val_l in ("off", "false", "0"):
                            rel_opt = False
                        else:
                            raise ValueError(f"Expected relative=on|off, got {raw!r}")
                    else:
                        raise ValueError(f"Unknown setpoint path option {key!r}; use frame=, relative=")
                print_json(app.follow_path(ids, csv_path, frame=frame_opt, relative=rel_opt))
            elif operation == "fleet":
                if len(rest) < 3:
                    raise ValueError("Usage: setpoint fleet N E D [time=SEC] [thrust=0..1] [yaw=RAD]")
                pos = Vec3.parse([float(v) for v in rest[0:3]])
                arrival_time, thrust, yaw = _parse_setpoint_options(rest[3:])
                print_json(app.send_fleet_setpoint(pos, arrival_time=arrival_time, thrust=thrust, yaw=yaw))
            elif operation == "thrust":
                if len(rest) < 2:
                    raise ValueError("Usage: setpoint thrust TARGET VALUE [yaw=RAD]")
                ids = app.targets(rest[0])
                thrust = float(rest[1])
                arrival_time, opt_thrust, yaw = _parse_setpoint_options(rest[2:])
                if arrival_time is not None or opt_thrust is not None:
                    raise ValueError("setpoint thrust only accepts optional yaw=")
                targets = {n: Target(n, yaw=yaw, thrust=thrust) for n in ids}
                print_json(app.send_setpoints(targets))
            elif operation == "wait":
                if len(rest) == 0:
                    print_json(app.setpoints.wait(None, 30.0))
                elif len(rest) == 1:
                    print_json(app.setpoints.wait(None, float(rest[0])))
                elif len(rest) == 2:
                    print_json(app.setpoints.wait(app.targets(rest[0]), float(rest[1])))
                else:
                    raise ValueError("Usage: setpoint wait [TARGET] [seconds]")
            elif operation == "status":
                if len(rest) > 1:
                    raise ValueError("Usage: setpoint status [TARGET]")
                ids = app.targets(rest[0]) if rest else None
                print_json(app.setpoints.status(ids))
            elif operation == "stop":
                if len(rest) > 1:
                    raise ValueError("Usage: setpoint stop [TARGET]")
                ids = app.targets(rest[0]) if rest else None
                app.setpoints.stop(ids)
                print_json(app.setpoints.status(ids))
            else:
                raise ValueError("Usage: setpoint takeoff|goto|move|spin|path|fleet|thrust|wait|status|stop ...")
        elif command == "calibrate":
            if app.transport is None or app.calibrator is None:
                raise RuntimeError("Not connected")
            if not args:
                raise ValueError("Usage: calibrate offset|gps|yaw [seconds] | manual [seconds] ID:N,E,D ... | body [seconds] [--parallel] ID:F,L,U|DIR:R ... | status")
            operation, *rest = args
            if operation == "status":
                print_json({"calibration": app.calibrator.last_result})
            elif operation in ("offset", "gps", "yaw"):
                if len(rest) > 1:
                    raise ValueError(f"Usage: calibrate {operation} [seconds]")
                dur = float(rest[0]) if rest else 1.5
                print_json(app.calibrate(mode=operation, duration=dur))
            elif operation == "manual":
                if not rest:
                    raise ValueError("Usage: calibrate manual [seconds] ID:N,E,D ...")
                dur = 1.5
                items = rest
                if ":" not in rest[0]:
                    dur = float(rest[0])
                    items = rest[1:]
                if not items:
                    raise ValueError("Usage: calibrate manual [seconds] ID:N,E,D ...")
                d_init = {}
                for item in items:
                    if ":" not in item:
                        raise ValueError(f"Expected ID:N,E,D, got {item!r}")
                    raw_id, coords = item.split(":", 1)
                    d_init[int(raw_id)] = Vec3.parse([float(v) for v in coords.split(",")])
                print_json(app.calibrate(mode="manual", duration=dur, d_init=d_init))
            elif operation == "body":
                if not rest:
                    raise ValueError("Usage: calibrate body [seconds] [--parallel] ID:F,L,U|ID:DIR:DIST ...")
                dur = 1.5
                parallel = None
                dur_set = False
                d_init = {}
                for token in rest:
                    if token == "--parallel":
                        parallel = True
                    elif ":" not in token:
                        if dur_set:
                            raise ValueError(f"Unexpected token {token!r}; expected ID:F,L,U or ID:DIR:DIST")
                        dur = float(token)
                        dur_set = True
                    else:
                        raw_id, spec = token.split(":", 1)
                        d_init[int(raw_id)] = parse_flu_spec(spec)
                if not d_init:
                    raise ValueError("Usage: calibrate body [seconds] [--parallel] ID:F,L,U|ID:DIR:DIST ...")
                print_json(app.calibrate(mode="body", duration=dur, d_init=d_init, align_yaw=parallel))
            else:
                raise ValueError("Usage: calibrate offset|gps|yaw [seconds] | manual [seconds] ID:N,E,D ... | body [seconds] [--parallel] ID:F,L,U|DIR:R ... | status")
        elif command == "algorithm":
            operation, *rest = args
            lock = app.coordinator.lock if app.coordinator else threading.RLock()
            with lock:
                if app.coordinator and operation != "status":
                    app.coordinator.require_idle()
                if operation == "load":
                    app.runner.load(rest[0])
                elif operation == "builtin":
                    app.runner.use_builtin()
                elif operation != "status":
                    raise ValueError("algorithm load PATH.py | builtin | status")
            print_json({"algorithm": app.runner.path or "builtin-offset"})
        elif command == "streams":
            if app.transport is None:
                raise RuntimeError("Not connected")
            for n in app.targets(args[0]):
                app.request_streams(n)
            print_json({"stream_requests": "queued"})
        elif command == "connect":
            if args[0] != "sim" and app.config.frame_confirmed and app.endpoint == "sim":
                raise ValueError("Restart with --config config/px4.json --connect URI for real PX4; do not reuse simulator origins")
            app.connect(args[0])
            print_json({"endpoint": app.endpoint})
        elif command == "disconnect":
            app.disconnect()
            print_json({"connected": False})
        elif command == "config":
            print_json(app.config.as_dict())
        elif command == "log":
            if not args:
                print_json({"log": str(app.logger.path.resolve()), "logging": app.logger.status()})
            elif args[0] == "export":
                out_dir = None
                sparse = False
                for token in args[1:]:
                    if token == "--sparse":
                        sparse = True
                    elif token.startswith("-"):
                        raise ValueError(f"Unknown flag {token!r}; use --sparse")
                    elif out_dir is None:
                        out_dir = token
                    else:
                        raise ValueError("Usage: log export [OUT_DIR] [--sparse]")
                print_json(app.export_csv(out_dir, sparse=sparse))
            else:
                raise ValueError("Usage: log | log export [OUT_DIR] [--sparse]")
        elif command == "sim":
            if not isinstance(app.transport, SimTransport):
                raise ValueError("sim commands require simulation transport")
            operation, raw_id, *values = args
            app.transport.control(operation, int(raw_id), [float(v) for v in values] if operation in ("move", "bias", "yaw") else values)
            print_json({"sim": operation, "target": int(raw_id)})
        elif command == "wait":
            duration = float(args[0])
            if not math.isfinite(duration) or not 0 <= duration <= 3600:
                raise ValueError("wait duration must be 0..3600 seconds")
            time.sleep(duration)
        elif command == "require-sim":
            if not isinstance(app.transport, SimTransport):
                raise ValueError("This script is simulation-only")
        else:
            raise ValueError(f"Unknown command {command}; type help")
        return True

    def list_vehicles(self):
        states, now = self.app.registry.snapshot(), time.monotonic()
        vehicles = []
        for n, state in sorted(states.items()):
            heartbeat_age, position_age = state.age(state.heartbeat_at, now), state.age(state.position_at, now)
            vehicles.append({"id": n, "mode": state.mode, "armed": state.armed, "landed_state": state.landed,
                             "position_local_ned": list(state.position) if state.position is not None else None,
                             "battery_pct": state.value("battery.percentRemaining"), "heartbeat_age": heartbeat_age,
                             "position_age": position_age, "stale": heartbeat_age is None or position_age is None or
                             heartbeat_age > self.app.config.heartbeat_timeout or position_age > self.app.config.state_timeout})
        print_json({"vehicles": vehicles})


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "replay":
        parser = argparse.ArgumentParser(description="Read JSONL logs without connecting to vehicles")
        parser.add_argument("path")
        parser.add_argument("--speed", type=float, default=0)
        parser.add_argument("--kind", action="append", help="Filter events by kind, repeatable")
        options = parser.parse_args(argv[1:])
        try:
            for event in replay(options.path, options.speed):
                if not options.kind or event["kind"] in options.kind:
                    print_json(event)
            return 0
        except (OSError, ValueError) as exc:
            print_json({"error": str(exc)})
            return 1
    if argv and argv[0] == "export":
        parser = argparse.ArgumentParser(description="Export JSONL session logs to CSV files")
        parser.add_argument("path", help="Path to session .jsonl log file")
        parser.add_argument("-o", "--out-dir", help="Output directory for CSV files")
        parser.add_argument("--drone", type=int, action="append", help="Filter by drone system ID, repeatable")
        parser.add_argument("--sparse", action="store_true", help="Write only fields updated by each packet")
        parser.add_argument("--no-rotated", action="store_true", help="Export only the given file without rotated segments")
        options = parser.parse_args(argv[1:])
        try:
            summary = export_csv(
                options.path,
                options.out_dir,
                drones=options.drone,
                include_rotated=not options.no_rotated,
                sparse=options.sparse,
            )
            print_json(summary)
            return 0
        except (OSError, ValueError) as exc:
            print_json({"error": str(exc)})
            return 1
    parser = argparse.ArgumentParser(description="PX4 centralized leader-follower CLI (default: simulation)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true", help="Use built-in kinematic simulator")
    mode.add_argument("--connect", metavar="URI", help="MAVLink UDP/TCP endpoint")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--script", type=Path, help="Run commands from file; stop on first error")
    parser.add_argument("--execute", action="append", default=[], help="Execute command, repeatable")
    parser.add_argument("--log-dir", default="logs")
    parser.add_argument("--plots", action="store_true", help="Open the optional live telemetry plot window")
    parser.add_argument("--csv", action="store_true", help="Automatically export session logs to CSV on exit")
    args = parser.parse_args(argv)
    app = None
    try:
        config = Config.load(args.config) if args.config else Config.default(simulation=not bool(args.connect))
        app = App(config, args.log_dir)
        app.connect(args.connect or "sim")
        if not args.connect:
            app.wait_for_vehicles(len(config.drones))
            time.sleep(0.1)
        print_json({"endpoint": app.endpoint, "log": str(app.logger.path.resolve())})
        shell = Shell(app)
        if args.plots:
            print_json({"plots": app.plots.open()})
        if args.script:
            commands = args.script.read_text(encoding="utf-8").splitlines()
        else:
            commands = args.execute
        if args.script or args.execute:
            for line in commands:
                if not shell.execute(line):
                    break
            return 0
        print("Python Multi-Drone CLI — help để xem lệnh, quit để thoát.")
        while True:
            try:
                line = input("fleet> ")
            except (EOFError, KeyboardInterrupt):
                break
            try:
                if not shell.execute(line):
                    break
            except KeyboardInterrupt:
                print_json({"interrupted": True})
                if app.coordinator:
                    app.coordinator.stop("Operator interrupt")
            except Exception as exc:
                print_json({"error": str(exc)})
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print_json({"error": str(exc)})
        return 1
    finally:
        if app:
            app.close()
            if args.csv:
                try:
                    print_json({"csv_export": export_csv(app.logger.path)})
                except Exception as exc:
                    print_json({"csv_export_error": str(exc)})
