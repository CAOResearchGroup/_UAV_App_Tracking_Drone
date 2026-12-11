from __future__ import annotations

import contextlib
import csv
import math
import re
from pathlib import Path
from typing import Iterable

from .frames import FrameTransform
from .logger import replay
from .models import FACT_NAMES, Packet, Registry, Vec3, VehicleState
from .telemetry import Telemetry

TELEMETRY_BASE_COLUMNS = (
    "t_sec",
    "utc",
    "monotonic",
    "system_id",
    "message",
    "mode",
    "armed",
    "landed_state",
    "common.x",
    "common.y",
    "common.z",
    "common.vx",
    "common.vy",
    "common.vz",
    "common.yaw_deg",
)
TELEMETRY_COLUMNS = (*TELEMETRY_BASE_COLUMNS, *FACT_NAMES)

SETPOINT_COLUMNS = (
    "t_sec",
    "utc",
    "monotonic",
    "system_id",
    "common.x",
    "common.y",
    "common.z",
    "common.vx",
    "common.vy",
    "common.vz",
    "common.yaw",
    "local.x",
    "local.y",
    "local.z",
    "local.vx",
    "local.vy",
    "local.vz",
    "local.yaw",
    "thrust",
    "arrival_time",
)

TRACKING_COLUMNS = (
    "t_sec",
    "utc",
    "monotonic",
    "phase",
    "leader_id",
    "follower_id",
    "err_x",
    "err_y",
    "err_z",
    "err_norm",
    "state_age",
)


def session_log_files(path: str | Path, include_rotated: bool = True) -> list[Path]:
    """Return session JSONL file(s) ordered oldest-to-newest."""
    main_path = Path(path)
    if not main_path.exists():
        raise FileNotFoundError(f"Log file not found: {main_path}")
    if not include_rotated or main_path.suffix != ".jsonl" or re.fullmatch(r".+\.\d+", main_path.stem):
        return [main_path]
    prefix = main_path.stem + "."
    rotated: list[tuple[int, Path]] = []
    for candidate in main_path.parent.glob(f"{main_path.stem}.*.jsonl"):
        suffix_num = candidate.stem[len(prefix):]
        if suffix_num.isdigit():
            rotated.append((int(suffix_num), candidate))
    rotated.sort(key=lambda item: item[0], reverse=True)
    return [item[1] for item in rotated] + [main_path]


def _csv_cell(value):
    if value is None:
        return ""
    if isinstance(value, bool):
        return 1 if value else 0
    if isinstance(value, float) and not math.isfinite(value):
        return ""
    return value


def _vec3_xyz(value) -> tuple:
    if isinstance(value, dict):
        return value.get("x"), value.get("y"), value.get("z")
    if isinstance(value, (list, tuple)) and len(value) == 3:
        return value[0], value[1], value[2]
    return None, None, None


def export_csv(
    log_path: str | Path,
    out_dir: str | Path | None = None,
    *,
    drones: Iterable[int] | None = None,
    include_rotated: bool = True,
    sparse: bool = False,
) -> dict:
    """Export JSONL session logs to per-drone telemetry, setpoint, and tracking CSV files."""
    files = session_log_files(log_path, include_rotated=include_rotated)
    target_dir = Path(log_path).parent / f"{Path(log_path).stem}_csv" if out_dir is None else Path(out_dir)
    target_dir.mkdir(parents=True, exist_ok=True)
    drone_filter = set(drones) if drones is not None else None

    registry = Registry()
    telemetry = Telemetry(registry, battery_id=0)
    transforms: dict[int, FrameTransform] = {}
    t0: float | None = None
    writers: dict[str, csv.DictWriter] = {}
    exported_files: dict[str, str] = {}
    rows: dict[str, int] = {}

    with contextlib.ExitStack() as stack:
        def get_writer(key: str, filename: str, columns: tuple[str, ...]) -> csv.DictWriter:
            writer = writers.get(key)
            if writer is None:
                csv_path = target_dir / filename
                handle = stack.enter_context(csv_path.open("w", encoding="utf-8", newline=""))
                writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
                writer.writeheader()
                writers[key] = writer
                exported_files[key] = str(csv_path.resolve())
                rows[key] = 0
            return writer

        for file_path in files:
            for record in replay(file_path, speed=0):
                mono = record.get("monotonic")
                if t0 is None and isinstance(mono, (int, float)) and not isinstance(mono, bool) and math.isfinite(mono):
                    t0 = float(mono)
                t_sec = round(float(mono) - t0, 6) if (t0 is not None and isinstance(mono, (int, float))) else ""
                utc = record.get("utc", "")
                kind = record.get("kind")

                if kind == "session":
                    cfg = record.get("config") or {}
                    telemetry.battery_id = int(cfg.get("battery_id", 0))
                    for d in cfg.get("drones") or []:
                        if d.get("origin") is not None:
                            transforms[int(d["system_id"])] = FrameTransform(
                                Vec3.parse(d["origin"]),
                                float(d.get("yaw_offset", 0.0)),
                            )
                elif kind == "frame_calibrated":
                    for k, info in (record.get("drones") or {}).items():
                        if info.get("origin") is not None:
                            transforms[int(k)] = FrameTransform(
                                Vec3.parse(info["origin"]),
                                float(info.get("yaw_offset_rad", 0.0)),
                            )
                elif kind == "telemetry":
                    sysid = int(record["system_id"])
                    compid = int(record.get("component_id", 1))
                    msg_kind = record.get("message", "")
                    if msg_kind == "STATUSTEXT":
                        continue
                    if sysid not in registry.vehicles and msg_kind != "HEARTBEAT":
                        registry.vehicles[sysid] = VehicleState(sysid, compid, 12)
                    packet = Packet(sysid, compid, msg_kind, record.get("data") or {}, int(record.get("sequence", 0)))
                    prev_seq = telemetry.sample_sequence
                    try:
                        stamp = float(mono) if isinstance(mono, (int, float)) else 0.0
                        accepted = telemetry.ingest(packet, stamp)
                    except (ValueError, KeyError, TypeError, OverflowError):
                        continue
                    if not accepted or (drone_filter is not None and sysid not in drone_filter):
                        continue

                    state = registry.vehicles[sysid]
                    updated_facts = (
                        {name for name, _ in telemetry.sample_batches[-1][3]}
                        if telemetry.sample_sequence > prev_seq
                        else set()
                    )
                    tf = transforms.get(sysid)
                    c_pos = tf.to_common_position(state.position) if (tf is not None and state.position is not None) else None
                    c_vel = tf.to_common_velocity(state.velocity) if (tf is not None and state.velocity is not None) else None
                    c_yaw_deg = math.degrees(tf.to_common_yaw(state.yaw)) if (tf is not None and state.yaw is not None) else None

                    row: dict[str, object] = {
                        "t_sec": _csv_cell(t_sec),
                        "utc": _csv_cell(utc),
                        "monotonic": _csv_cell(mono),
                        "system_id": sysid,
                        "message": msg_kind,
                    }
                    if not sparse:
                        row["mode"] = _csv_cell(state.mode)
                        row["armed"] = _csv_cell(state.armed)
                        row["landed_state"] = _csv_cell(state.landed)
                        if c_pos is not None:
                            row["common.x"], row["common.y"], row["common.z"] = _csv_cell(c_pos.x), _csv_cell(c_pos.y), _csv_cell(c_pos.z)
                        if c_vel is not None:
                            row["common.vx"], row["common.vy"], row["common.vz"] = _csv_cell(c_vel.x), _csv_cell(c_vel.y), _csv_cell(c_vel.z)
                        row["common.yaw_deg"] = _csv_cell(c_yaw_deg)
                        for name in FACT_NAMES:
                            row[name] = _csv_cell(state.facts[name].value)
                    else:
                        if msg_kind == "HEARTBEAT":
                            row["mode"] = _csv_cell(state.mode)
                            row["armed"] = _csv_cell(state.armed)
                        elif msg_kind == "EXTENDED_SYS_STATE":
                            row["landed_state"] = _csv_cell(state.landed)
                        elif msg_kind == "LOCAL_POSITION_NED":
                            if c_pos is not None:
                                row["common.x"], row["common.y"], row["common.z"] = _csv_cell(c_pos.x), _csv_cell(c_pos.y), _csv_cell(c_pos.z)
                            if c_vel is not None:
                                row["common.vx"], row["common.vy"], row["common.vz"] = _csv_cell(c_vel.x), _csv_cell(c_vel.y), _csv_cell(c_vel.z)
                        elif msg_kind in ("ATTITUDE", "ATTITUDE_QUATERNION"):
                            row["common.yaw_deg"] = _csv_cell(c_yaw_deg)
                        for name in updated_facts:
                            row[name] = _csv_cell(state.facts[name].value)

                    key = f"telemetry_{sysid}"
                    writer = get_writer(key, f"telemetry_drone_{sysid}.csv", TELEMETRY_COLUMNS)
                    writer.writerow(row)
                    rows[key] += 1

                elif kind == "setpoint":
                    sysid = int(record["target"])
                    if drone_filter is not None and sysid not in drone_filter:
                        continue
                    common = record.get("common") or {}
                    local = record.get("local") or {}
                    cx, cy, cz = _vec3_xyz(common.get("position"))
                    cvx, cvy, cvz = _vec3_xyz(common.get("velocity"))
                    lx, ly, lz = _vec3_xyz(local.get("position"))
                    lvx, lvy, lvz = _vec3_xyz(local.get("velocity"))
                    writer = get_writer("setpoints", "setpoints.csv", SETPOINT_COLUMNS)
                    writer.writerow({
                        "t_sec": _csv_cell(t_sec),
                        "utc": _csv_cell(utc),
                        "monotonic": _csv_cell(mono),
                        "system_id": sysid,
                        "common.x": _csv_cell(cx),
                        "common.y": _csv_cell(cy),
                        "common.z": _csv_cell(cz),
                        "common.vx": _csv_cell(cvx),
                        "common.vy": _csv_cell(cvy),
                        "common.vz": _csv_cell(cvz),
                        "common.yaw": _csv_cell(common.get("yaw")),
                        "local.x": _csv_cell(lx),
                        "local.y": _csv_cell(ly),
                        "local.z": _csv_cell(lz),
                        "local.vx": _csv_cell(lvx),
                        "local.vy": _csv_cell(lvy),
                        "local.vz": _csv_cell(lvz),
                        "local.yaw": _csv_cell(local.get("yaw")),
                        "thrust": _csv_cell(common.get("thrust")),
                        "arrival_time": _csv_cell(common.get("arrival_time")),
                    })
                    rows["setpoints"] += 1

                elif kind == "formation_state":
                    for fid_str, err in (record.get("tracking_error") or {}).items():
                        fid = int(fid_str)
                        if drone_filter is not None and fid not in drone_filter:
                            continue
                        ex, ey, ez = _vec3_xyz(err.get("xyz"))
                        writer = get_writer("tracking", "tracking.csv", TRACKING_COLUMNS)
                        writer.writerow({
                            "t_sec": _csv_cell(t_sec),
                            "utc": _csv_cell(utc),
                            "monotonic": _csv_cell(mono),
                            "phase": _csv_cell(record.get("phase")),
                            "leader_id": _csv_cell(record.get("leader")),
                            "follower_id": fid,
                            "err_x": _csv_cell(ex),
                            "err_y": _csv_cell(ey),
                            "err_z": _csv_cell(ez),
                            "err_norm": _csv_cell(err.get("norm")),
                            "state_age": _csv_cell(err.get("state_age")),
                        })
                        rows["tracking"] += 1

    return {
        "source": str(Path(log_path).resolve()),
        "source_files": [str(p.resolve()) for p in files],
        "output_dir": str(target_dir.resolve()),
        "files": exported_files,
        "rows": rows,
    }
