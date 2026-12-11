from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Sequence

from .models import Target, Vec3
from .safety import SafetyError

EARTH_RADIUS_M = 6378137.0


def wrap_angle(rad: float) -> float:
    """Wrap angle in radians into (-pi, pi]."""
    wrapped = math.atan2(math.sin(rad), math.cos(rad))
    return math.pi if math.isclose(wrapped, -math.pi, abs_tol=1e-12) else wrapped


def circular_mean(angles: Sequence[float]) -> float:
    """Compute circular mean of angles in radians."""
    if not angles:
        raise ValueError("At least one angle is required")
    sin_sum = sum(math.sin(a) for a in angles)
    cos_sum = sum(math.cos(a) for a in angles)
    if math.hypot(sin_sum, cos_sum) < 1e-9:
        raise ValueError("Circular mean undefined for cancelling angles")
    return wrap_angle(math.atan2(sin_sum, cos_sum))


def circular_std(angles: Sequence[float]) -> float:
    """Compute circular standard deviation in radians."""
    if not angles:
        raise ValueError("At least one angle is required")
    sin_sum = sum(math.sin(a) for a in angles) / len(angles)
    cos_sum = sum(math.cos(a) for a in angles) / len(angles)
    resultant = min(1.0, max(1e-12, math.hypot(sin_sum, cos_sum)))
    return math.sqrt(max(0.0, -2.0 * math.log(resultant)))


def rotate_z(vec: Vec3, angle: float) -> Vec3:
    """Rotate a NED vector around the Down (+z) axis by angle (radians)."""
    if angle == 0.0:
        return vec
    c, s = math.cos(angle), math.sin(angle)
    return Vec3(c * vec.x - s * vec.y, s * vec.x + c * vec.y, vec.z)


def flu_to_frd(vec: Vec3) -> Vec3:
    """Convert Forward-Left-Up (FLU) body offset to PX4 Forward-Right-Down (FRD)."""
    return Vec3(vec.x, -vec.y, -vec.z)


def flu_to_ned(vec: Vec3, yaw_rad: float) -> Vec3:
    """Rotate Leader FLU body offset to Leader NED using Leader yaw (radians)."""
    return rotate_z(flu_to_frd(vec), yaw_rad)


def parse_flu_spec(spec: str) -> Vec3:
    """Parse 'F,L,U', 'left|right|front|forward|back|behind:DIST[:DZ]', or 'up|down:DIST' into FLU Vec3."""
    if ":" in spec:
        parts = spec.split(":")
        if len(parts) not in (2, 3):
            raise ValueError(f"Expected DIR:DIST[:DZ] or F,L,U, got {spec!r}")
        direction = parts[0].strip().lower()
        dist = float(parts[1])
        if not math.isfinite(dist) or dist <= 0:
            raise ValueError(f"Distance must be finite and > 0, got {parts[1]!r}")
        if direction in ("up", "down"):
            if len(parts) != 2:
                raise ValueError(f"Expected up|down:DIST without extra offset, got {spec!r}")
            return Vec3(0.0, 0.0, dist if direction == "up" else -dist)
        dz = float(parts[2]) if len(parts) == 3 else 0.0
        if not math.isfinite(dz):
            raise ValueError(f"Vertical offset DZ must be finite, got {parts[2]!r}")
        mapping = {
            "left": Vec3(0.0, dist, dz),
            "right": Vec3(0.0, -dist, dz),
            "front": Vec3(dist, 0.0, dz),
            "forward": Vec3(dist, 0.0, dz),
            "back": Vec3(-dist, 0.0, dz),
            "behind": Vec3(-dist, 0.0, dz),
        }
        if direction not in mapping:
            raise ValueError(f"Unknown direction {direction!r}; use left, right, front, back, up, or down")
        return mapping[direction]
    return Vec3.parse([float(v) for v in spec.split(",")])


def gps_relative_ned(leader_gps: dict, follower_gps: dict) -> Vec3:
    """Compute relative NED vector (follower - leader) in meters from lat/lon/alt."""
    lat_l = float(leader_gps["lat"])
    lon_l = float(leader_gps["lon"])
    alt_l = float(leader_gps["alt"])
    lat_f = float(follower_gps["lat"])
    lon_f = float(follower_gps["lon"])
    alt_f = float(follower_gps["alt"])
    d_north = math.radians(lat_f - lat_l) * EARTH_RADIUS_M
    d_east = math.radians(lon_f - lon_l) * EARTH_RADIUS_M * math.cos(math.radians((lat_l + lat_f) * 0.5))
    d_down = -(alt_f - alt_l)
    return Vec3(d_north, d_east, d_down)


@dataclass(frozen=True)
class FrameTransform:
    """2D rotation around NED Down axis + 3D translation between local {F} and common/leader {L}."""

    translation: Vec3 = field(default_factory=lambda: Vec3(0.0, 0.0, 0.0))
    yaw_offset: float = 0.0  # wrap(yaw_L(0) - yaw_F(0))

    def to_common_position(self, local_pos: Vec3) -> Vec3:
        return rotate_z(local_pos, self.yaw_offset) + self.translation

    def to_common_velocity(self, local_vel: Vec3) -> Vec3:
        return rotate_z(local_vel, self.yaw_offset)

    def to_common_yaw(self, local_yaw: float) -> float:
        return wrap_angle(local_yaw + self.yaw_offset)

    def to_local_position(self, common_pos: Vec3) -> Vec3:
        return rotate_z(common_pos - self.translation, -self.yaw_offset)

    def to_local_velocity(self, common_vel: Vec3) -> Vec3:
        return rotate_z(common_vel, -self.yaw_offset)

    def to_local_yaw(self, common_yaw: float) -> float:
        return wrap_angle(common_yaw - self.yaw_offset)

    def target_to_local(self, target: Target) -> Target:
        local_pos = self.to_local_position(target.position) if target.position is not None else None
        local_vel = self.to_local_velocity(target.velocity) if target.velocity is not None else None
        local_yaw = self.to_local_yaw(target.yaw) if target.yaw is not None else None
        return Target(
            target.system_id,
            position=local_pos,
            velocity=local_vel,
            yaw=local_yaw,
            thrust=target.thrust,
            arrival_time=target.arrival_time,
        )

    @classmethod
    def from_calibration(
        cls,
        p_leader_0: Vec3,
        p_follower_0: Vec3,
        d_init: Vec3,
        yaw_offset: float = 0.0,
    ) -> FrameTransform:
        """Compute t_{F->L}^L = p_L^L(0) + d_init^L - R_F^L * p_F^F(0)."""
        translation = p_leader_0 + d_init - rotate_z(p_follower_0, yaw_offset)
        return cls(translation=translation, yaw_offset=wrap_angle(yaw_offset))


class FrameCalibrator:
    """Pre-takeoff yaw and NED origin calibration over a stationary window."""

    MODES = ("offset", "gps", "manual", "body", "yaw")

    def __init__(self, config, registry, logger):
        self.config = config
        self.registry = registry
        self.logger = logger
        self.last_result: dict | None = None

    def calibrate(
        self,
        *,
        mode: str = "offset",
        duration: float = 1.5,
        d_init: dict[int, Vec3] | None = None,
        ids: list[int] | None = None,
        leader_id: int | None = None,
        align_yaw: bool | None = None,
        max_yaw_std_deg: float = 5.0,
        max_pos_dev_m: float = 0.25,
    ) -> dict:
        if mode not in self.MODES:
            raise ValueError(f"Unsupported calibration mode {mode!r}; use {', '.join(self.MODES)}")
        if isinstance(duration, bool) or not isinstance(duration, (int, float)) or not math.isfinite(duration) or not 0.5 <= duration <= 10.0:
            raise ValueError("Calibration duration must be between 0.5 and 10.0 seconds")
        if align_yaw is not None and type(align_yaw) is not bool:
            raise ValueError("align_yaw must be a bool or None")
        use_align_yaw = (mode != "body") if align_yaw is None else align_yaw

        leader_id = self.config.leader_id if leader_id is None else leader_id
        self.config.drone(leader_id)
        valid_followers = [d.system_id for d in self.config.drones if d.system_id != leader_id]
        if ids is None:
            if mode in ("manual", "body") and d_init:
                follower_ids = list(d_init.keys())
            else:
                follower_ids = [d.system_id for d in self.config.followers if d.system_id != leader_id]
        else:
            follower_ids = list(ids)
        if not follower_ids or len(follower_ids) != len(set(follower_ids)):
            raise ValueError("Calibration follower IDs must be non-empty and distinct")
        for n in follower_ids:
            if n == leader_id or n not in valid_followers:
                raise ValueError(f"Drone {n} is not a configured follower")

        if mode in ("manual", "body"):
            if not d_init or any(n not in d_init for n in follower_ids):
                missing = [n for n in follower_ids if not d_init or n not in d_init]
                raise ValueError(f"{mode.capitalize()} calibration requires d_init for follower(s): {missing}")

        all_ids = [leader_id, *follower_ids]
        yaw_samples: dict[int, list[float]] = {n: [] for n in all_ids}
        pos_samples: dict[int, list[Vec3]] = {n: [] for n in all_ids}
        gps_samples: dict[int, list[dict]] = {n: [] for n in all_ids}
        seen_att: dict[int, float] = {}
        seen_pos: dict[int, float] = {}
        seen_gps: dict[int, float] = {}

        deadline = time.monotonic() + float(duration)
        while True:
            states, now = self.registry.snapshot(), time.monotonic()
            self._check_ground_ready(states, now, all_ids, mode)
            for n in all_ids:
                state = states[n]
                if state.attitude_at != seen_att.get(n):
                    seen_att[n] = state.attitude_at
                    yaw_samples[n].append(state.yaw)
                if mode != "yaw" and state.position_at != seen_pos.get(n):
                    seen_pos[n] = state.position_at
                    pos_samples[n].append(state.position)
                if mode == "gps":
                    gps_at = state.global_position.get("received_at")
                    if gps_at != seen_gps.get(n):
                        seen_gps[n] = gps_at
                        gps_samples[n].append(dict(state.global_position))
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.03, remaining))

        mean_yaw: dict[int, float] = {}
        yaw_std_deg: dict[int, float] = {}
        mean_pos: dict[int, Vec3] = {}
        pos_dev_m: dict[int, float] = {}
        mean_gps: dict[int, dict] = {}

        for n in all_ids:
            if len(yaw_samples[n]) < 3:
                raise SafetyError(f"Drone {n}: insufficient yaw samples ({len(yaw_samples[n])}) during calibration")
            std_rad = circular_std(yaw_samples[n])
            std_deg = math.degrees(std_rad)
            if std_deg > max_yaw_std_deg:
                raise SafetyError(f"Drone {n}: yaw unstable during calibration ({std_deg:.2f} deg > {max_yaw_std_deg:.2f} deg)")
            mean_yaw[n] = circular_mean(yaw_samples[n])
            yaw_std_deg[n] = std_deg

            if mode != "yaw":
                if len(pos_samples[n]) < 3:
                    raise SafetyError(f"Drone {n}: insufficient position samples ({len(pos_samples[n])}) during calibration")
                count = len(pos_samples[n])
                avg_pos = Vec3(
                    sum(p.x for p in pos_samples[n]) / count,
                    sum(p.y for p in pos_samples[n]) / count,
                    sum(p.z for p in pos_samples[n]) / count,
                )
                max_dev = max((p - avg_pos).norm() for p in pos_samples[n])
                if max_dev > max_pos_dev_m:
                    raise SafetyError(f"Drone {n}: position moved during calibration ({max_dev:.2f} m > {max_pos_dev_m:.2f} m)")
                mean_pos[n] = avg_pos
                pos_dev_m[n] = max_dev

            if mode == "gps":
                if not gps_samples[n]:
                    raise SafetyError(f"Drone {n}: missing GPS samples during calibration")
                gcount = len(gps_samples[n])
                mean_gps[n] = {
                    "lat": sum(g["lat"] for g in gps_samples[n]) / gcount,
                    "lon": sum(g["lon"] for g in gps_samples[n]) / gcount,
                    "alt": sum(g["alt"] for g in gps_samples[n]) / gcount,
                }

        computed: dict[int, tuple[float, Vec3 | None, Vec3 | None, Vec3 | None, float | None]] = {}
        for n in follower_ids:
            delta_psi = wrap_angle(mean_yaw[leader_id] - mean_yaw[n]) if use_align_yaw else 0.0
            if mode == "yaw":
                computed[n] = (delta_psi, None, None, None, None)
            else:
                d_init_flu = None
                if mode == "body":
                    d_init_flu = d_init[n]
                    d_init_n = flu_to_ned(d_init_flu, mean_yaw[leader_id])
                elif mode == "manual":
                    d_init_n = d_init[n]
                elif mode == "gps":
                    d_init_n = gps_relative_ned(mean_gps[leader_id], mean_gps[n])
                else:
                    d_init_n = self.config.drone(n).offset
                tf = FrameTransform.from_calibration(mean_pos[leader_id], mean_pos[n], d_init_n, delta_psi)
                live_d = tf.to_common_position(states[n].position) - states[leader_id].position
                verify_err = (live_d - d_init_n).norm()
                if verify_err > max_pos_dev_m:
                    raise SafetyError(
                        f"Drone {n}: calibration verification error too high ({verify_err:.2f} m > {max_pos_dev_m:.2f} m)"
                    )
                computed[n] = (delta_psi, tf.translation, d_init_n, d_init_flu, verify_err)

        leader_drone = self.config.drone(leader_id)
        leader_drone.yaw_offset = 0.0
        if mode != "yaw":
            leader_drone.origin = Vec3(0.0, 0.0, 0.0)
        for n, (delta_psi, translation, _, _, _) in computed.items():
            drone = self.config.drone(n)
            drone.yaw_offset = delta_psi
            if mode != "yaw":
                drone.origin = translation
        if mode != "yaw" and all(self.config.drone(n).origin is not None for n in all_ids):
            self.config.frame_confirmed = True

        drone_report = {}
        for n in all_ids:
            drone = self.config.drone(n)
            d_init_val = computed[n][2] if n in computed else None
            d_init_flu_val = computed[n][3] if n in computed else None
            verify_err_val = computed[n][4] if n in computed else None
            drone_report[str(n)] = {
                "role": drone.role,
                "yaw_offset_rad": drone.yaw_offset,
                "yaw_offset_deg": math.degrees(drone.yaw_offset),
                "origin": list(drone.origin) if drone.origin is not None else None,
                "d_init": list(d_init_val) if d_init_val is not None else None,
                "d_init_flu": list(d_init_flu_val) if d_init_flu_val is not None else None,
                "verification_error_m": verify_err_val,
                "mean_local_pos": list(mean_pos[n]) if n in mean_pos else None,
                "mean_local_yaw_deg": math.degrees(mean_yaw[n]),
                "yaw_samples": len(yaw_samples[n]),
                "pos_samples": len(pos_samples[n]) if mode != "yaw" else 0,
                "yaw_std_deg": yaw_std_deg[n],
                "pos_max_dev_m": pos_dev_m.get(n),
            }

        report = {
            "mode": mode,
            "duration": float(duration),
            "leader_id": leader_id,
            "align_yaw": use_align_yaw,
            "frame_confirmed": self.config.frame_confirmed,
            "drones": drone_report,
        }
        self.last_result = report
        self.logger.write("frame_calibrated", **report)
        return report

    def _check_ground_ready(self, states, now: float, all_ids: list[int], mode: str):
        for n in all_ids:
            state = states.get(n)
            if state is None or state.heartbeat_at is None or now - state.heartbeat_at > self.config.heartbeat_timeout:
                raise SafetyError(f"Drone {n}: missing or heartbeat expired")
            if state.autopilot != 12:
                raise SafetyError("Only PX4 autopilots supported by this adapter")
            if state.armed is not False or state.landed != 1 or state.landed_at is None or now - state.landed_at > self.config.health_timeout:
                raise SafetyError(f"Drone {n}: calibration requires disarmed, ON_GROUND drone")
            if state.yaw is None or state.attitude_at is None or now - state.attitude_at > self.config.state_timeout:
                raise SafetyError(f"Drone {n}: stale/missing attitude yaw for calibration")
            if mode != "yaw":
                if state.position is None or state.position_at is None or now - state.position_at > self.config.state_timeout:
                    raise SafetyError(f"Drone {n}: stale/missing local position for calibration")
            if mode == "gps":
                gps_at = state.global_position.get("received_at")
                if gps_at is None or now - gps_at > self.config.health_timeout:
                    raise SafetyError(f"Drone {n}: stale/missing global GPS position for calibration")
