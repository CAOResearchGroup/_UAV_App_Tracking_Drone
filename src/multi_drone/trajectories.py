from __future__ import annotations

import csv
import math
from bisect import bisect_right
from dataclasses import dataclass
from pathlib import Path

from .frames import flu_to_ned, wrap_angle
from .models import Vec3
from .safety import SafetyError


@dataclass(frozen=True)
class TrajectorySample:
    t: float
    position: Vec3
    velocity: Vec3 | None = None
    yaw: float | None = None


@dataclass(frozen=True)
class ResolvedTrajectory:
    name: str
    samples: tuple[TrajectorySample, ...]
    times: tuple[float, ...]
    duration: float

    def evaluate(self, elapsed: float, max_speed: float) -> tuple[Vec3, Vec3, float | None, bool]:
        if len(self.samples) == 1 or elapsed >= self.duration:
            last = self.samples[-1]
            return last.position, Vec3(0.0, 0.0, 0.0), last.yaw, True

        t = max(0.0, float(elapsed))
        idx = bisect_right(self.times, t) - 1
        idx = max(0, min(len(self.samples) - 2, idx))
        s0, s1 = self.samples[idx], self.samples[idx + 1]
        dt = s1.t - s0.t
        frac = max(0.0, min(1.0, (t - s0.t) / dt))
        pos = s0.position + (s1.position - s0.position).scale(frac)
        if s0.velocity is not None and s1.velocity is not None:
            vel = s0.velocity + (s1.velocity - s0.velocity).scale(frac)
        else:
            vel = (s1.position - s0.position).scale(1.0 / dt)
        speed = vel.norm()
        if max_speed > 0 and speed > max_speed:
            vel = vel.scale(max_speed / speed)
        if s0.yaw is not None and s1.yaw is not None:
            yaw = wrap_angle(s0.yaw + wrap_angle(s1.yaw - s0.yaw) * frac)
        else:
            yaw = s1.yaw if s1.yaw is not None else s0.yaw
        return pos, vel, yaw, False

    def validate(self, safety, max_speed: float, start_position: Vec3, max_start_jump: float = 1.0):
        start_jump = (self.samples[0].position - start_position).norm()
        if start_jump > max_start_jump + 1e-6:
            raise SafetyError(
                f"Path {self.name}: start point {list(self.samples[0].position)} is "
                f"{start_jump:.2f} m from current position (max {max_start_jump:.2f} m; "
                f"start near current position, use relative=on, or set t[0] > 0)"
            )
        for sample in self.samples:
            safety.bounds(sample.position)
            if sample.velocity is not None and sample.velocity.norm() > max_speed + 1e-6:
                raise SafetyError(
                    f"Path {self.name} at t={sample.t:.2f}s: velocity {sample.velocity.norm():.2f} m/s "
                    f"> max_speed {max_speed:.2f} m/s"
                )
        for s0, s1 in zip(self.samples, self.samples[1:]):
            dt = s1.t - s0.t
            seg_speed = (s1.position - s0.position).norm() / dt
            if seg_speed > max_speed + 1e-6:
                raise SafetyError(
                    f"Path {self.name} segment t={s0.t:.2f}..{s1.t:.2f}s requires "
                    f"{seg_speed:.2f} m/s > max_speed {max_speed:.2f} m/s"
                )


@dataclass(frozen=True)
class TrajectoryPath:
    name: str
    frame: str
    relative: bool
    samples: tuple[TrajectorySample, ...]

    @property
    def duration(self) -> float:
        return self.samples[-1].t

    def resolve(self, start_position: Vec3, start_yaw: float | None = None) -> ResolvedTrajectory:
        if self.frame == "body" and start_yaw is None:
            raise SafetyError(f"Path {self.name}: body-frame trajectory requires valid drone yaw")
        resolved: list[TrajectorySample] = []
        for sample in self.samples:
            if self.frame == "body":
                pos = start_position + flu_to_ned(sample.position, start_yaw)
                vel = flu_to_ned(sample.velocity, start_yaw) if sample.velocity is not None else None
                yaw = wrap_angle(start_yaw + sample.yaw) if sample.yaw is not None else None
            elif self.relative:
                pos = start_position + sample.position
                vel = sample.velocity
                if sample.yaw is not None:
                    yaw = wrap_angle(start_yaw + sample.yaw) if start_yaw is not None else wrap_angle(sample.yaw)
                else:
                    yaw = None
            else:
                pos = sample.position
                vel = sample.velocity
                yaw = wrap_angle(sample.yaw) if sample.yaw is not None else None
            resolved.append(TrajectorySample(sample.t, pos, vel, yaw))

        if resolved[0].t > 0.0:
            any_yaw = any(s.yaw is not None for s in resolved)
            initial_yaw = (start_yaw if start_yaw is not None else resolved[0].yaw) if any_yaw else None
            resolved.insert(0, TrajectorySample(0.0, start_position, None, initial_yaw))

        times = tuple(s.t for s in resolved)
        return ResolvedTrajectory(self.name, tuple(resolved), times, times[-1])


def _finite_float(raw: str, label: str, line_no: int) -> float:
    try:
        val = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Line {line_no}: invalid float for {label}: {raw!r}") from exc
    if not math.isfinite(val):
        raise ValueError(f"Line {line_no}: non-finite value for {label}: {raw!r}")
    return val


def load_csv_trajectories(
    path: str | Path,
    *,
    ids: list[int] | None = None,
    frame: str | None = None,
    relative: bool | None = None,
) -> dict[int | None, TrajectoryPath]:
    csv_path = Path(path)
    if not csv_path.is_file():
        raise ValueError(f"CSV trajectory file not found: {path}")

    with csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
        filtered = [line for line in handle if line.strip() and not line.lstrip().startswith("#")]
    if not filtered:
        raise ValueError(f"CSV trajectory file is empty: {csv_path.name}")

    reader = csv.DictReader(filtered)
    if not reader.fieldnames:
        raise ValueError(f"CSV trajectory file missing header row: {csv_path.name}")
    headers = [h.strip().lower() for h in reader.fieldnames]
    if len(headers) != len(set(headers)):
        raise ValueError(f"Duplicate CSV column names in {csv_path.name}")
    header_set = set(headers)

    time_cols = [c for c in ("t", "time", "t_sec") if c in header_set]
    if len(time_cols) != 1:
        raise ValueError("CSV must contain exactly one time column: 't', 'time', or 't_sec'")
    time_col = time_cols[0]

    flu_candidates = [cols for cols in (("f", "l", "u"), ("forward", "left", "up")) if all(c in header_set for c in cols)]
    ned_candidates = [
        cols
        for cols in (("x", "y", "z"), ("n", "e", "d"), ("north", "east", "down"))
        if all(c in header_set for c in cols)
    ]
    if len(flu_candidates) + len(ned_candidates) != 1:
        raise ValueError("CSV must contain exactly one position column set: (x,y,z), (n,e,d), or (f,l,u)")
    if flu_candidates:
        pos_cols = flu_candidates[0]
        inferred_frame = "body"
    else:
        pos_cols = ned_candidates[0]
        inferred_frame = "ned"

    effective_frame = inferred_frame if frame is None else frame.lower()
    if effective_frame not in ("ned", "body"):
        raise ValueError(f"Trajectory frame must be 'ned' or 'body', got {frame!r}")
    effective_relative = (effective_frame == "body") if relative is None else relative
    if type(effective_relative) is not bool:
        raise ValueError("Trajectory relative option must be a bool")
    if effective_frame == "body" and not effective_relative:
        raise ValueError("Body-frame (FLU) CSV trajectory requires relative=on")

    vel_candidates = [
        cols
        for cols in (("vx", "vy", "vz"), ("vn", "ve", "vd"), ("vf", "vl", "vu"))
        if all(c in header_set for c in cols)
    ]
    partial_vel = any(
        any(c in header_set for c in cols) and not all(c in header_set for c in cols)
        for cols in (("vx", "vy", "vz"), ("vn", "ve", "vd"), ("vf", "vl", "vu"))
    )
    if len(vel_candidates) > 1 or (partial_vel and not vel_candidates):
        raise ValueError("CSV velocity columns must be complete: (vx,vy,vz), (vn,ve,vd), or (vf,vl,vu)")
    vel_cols = vel_candidates[0] if vel_candidates else None

    if "yaw" in header_set and "yaw_deg" in header_set:
        raise ValueError("CSV cannot contain both 'yaw' and 'yaw_deg' columns")
    yaw_col = "yaw" if "yaw" in header_set else ("yaw_deg" if "yaw_deg" in header_set else None)
    yaw_in_deg = yaw_col == "yaw_deg"

    id_cols = [c for c in ("id", "drone_id", "system_id") if c in header_set]
    if len(id_cols) > 1:
        raise ValueError("CSV must contain at most one ID column: 'id', 'drone_id', or 'system_id'")
    id_col = id_cols[0] if id_cols else None

    grouped: dict[int | None, list[TrajectorySample]] = {}
    for row_idx, raw_row in enumerate(reader, start=2):
        if None in raw_row:
            raise ValueError(f"Line {row_idx}: extra columns beyond header")
        row = {k.strip().lower(): (v.strip() if v is not None else "") for k, v in raw_row.items()}
        if id_col is not None:
            try:
                key: int | None = int(row[id_col])
            except ValueError as exc:
                raise ValueError(f"Line {row_idx}: invalid integer ID {row[id_col]!r}") from exc
        else:
            key = None

        t = _finite_float(row[time_col], time_col, row_idx)
        if t < 0.0:
            raise ValueError(f"Line {row_idx}: timestamp {t} must be >= 0")

        pos = Vec3(
            _finite_float(row[pos_cols[0]], pos_cols[0], row_idx),
            _finite_float(row[pos_cols[1]], pos_cols[1], row_idx),
            _finite_float(row[pos_cols[2]], pos_cols[2], row_idx),
        )
        vel = None
        if vel_cols is not None:
            vel = Vec3(
                _finite_float(row[vel_cols[0]], vel_cols[0], row_idx),
                _finite_float(row[vel_cols[1]], vel_cols[1], row_idx),
                _finite_float(row[vel_cols[2]], vel_cols[2], row_idx),
            )
        yaw = None
        if yaw_col is not None and row[yaw_col] != "":
            raw_yaw = _finite_float(row[yaw_col], yaw_col, row_idx)
            yaw = math.radians(raw_yaw) if yaw_in_deg else raw_yaw

        samples = grouped.setdefault(key, [])
        if samples and t <= samples[-1].t:
            raise ValueError(f"Line {row_idx}: timestamps must strictly increase (got {t} <= {samples[-1].t})")
        samples.append(TrajectorySample(t, pos, vel, yaw))

    if not grouped:
        raise ValueError(f"CSV trajectory file contains no data rows: {csv_path.name}")

    if id_col is not None and ids is not None:
        missing = [n for n in ids if n not in grouped]
        if missing:
            raise ValueError(f"CSV trajectory {csv_path.name} missing rows for drone(s): {missing}")

    return {
        key: TrajectoryPath(csv_path.name, effective_frame, effective_relative, tuple(samples))
        for key, samples in grouped.items()
    }
