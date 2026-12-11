from __future__ import annotations

import math
import threading
import time
from concurrent.futures import Future
from dataclasses import asdict, dataclass

from .commands import MODE_PARAMS
from .frames import FrameTransform, wrap_angle
from .models import Target, Vec3
from .safety import SafetyError
from .trajectories import ResolvedTrajectory, TrajectoryPath


@dataclass
class SetpointJob:
    system_id: int
    phase: str
    start_position: Vec3 | None
    goal_position: Vec3 | None
    last_position: Vec3 | None
    yaw: float | None
    thrust: float | None
    arrival_time: float | None
    priming_started: float
    move_started: float | None
    switch_at: float | None
    last_tick: float
    mode_future: Future | None = None
    arrived: bool = False
    iterations: int = 0
    last_target: Target | None = None
    is_takeoff: bool = False
    takeoff_height: float | None = None
    local_frame: bool = False
    arm_future: Future | None = None
    arm_at: float | None = None
    start_yaw: float | None = None
    yaw_delta: float | None = None
    trajectory: TrajectoryPath | None = None
    resolved_trajectory: ResolvedTrajectory | None = None


class SetpointController:
    """Manage direct per-drone Offboard setpoints (position/thrust/arrival_time) for leader and followers."""

    def __init__(self, config, registry, safety, commands, transport, logger):
        self.config, self.registry, self.safety = config, registry, safety
        self.commands, self.transport, self.logger = commands, transport, logger
        self.lock = threading.RLock()
        self.jobs: dict[int, SetpointJob] = {}
        self.last_reasons: dict[int, str] = {}

    def send(self, targets: dict[int, Target]) -> dict:
        if not targets:
            raise ValueError("At least one target is required")
        for system_id in targets:
            self.config.drone(system_id)
        states, now = self.registry.snapshot(), time.monotonic()
        if any(t.position is not None for t in targets.values()) and not self.config.frame_confirmed:
            raise SafetyError("Set frame_confirmed only after validating the common NED frame and origins")
        with self.lock:
            start_positions: dict[int, Vec3 | None] = {}
            for system_id, target in targets.items():
                require_pos = target.position is not None
                state = states.get(system_id)
                self.safety.ready(state, now, airborne=True, require_position=require_pos)
                if target.position is not None:
                    self.safety.bounds(target.position)
                    existing = self.jobs.get(system_id)
                    if existing and existing.phase == "active" and existing.last_position is not None and not existing.local_frame and state.mode == "OFFBOARD":
                        start_pos = existing.last_position
                    else:
                        start_pos = self.safety.common_position(state)
                    if target.arrival_time is not None:
                        distance = (target.position - start_pos).norm()
                        required_speed = distance / target.arrival_time
                        if required_speed > self.config.max_speed + 1e-6:
                            raise SafetyError(
                                f"Drone {system_id}: arrival_time {target.arrival_time:.2f}s requires "
                                f"{required_speed:.2f} m/s > max_speed {self.config.max_speed:.2f} m/s "
                                f"(min {distance / self.config.max_speed:.2f}s)"
                            )
                    start_positions[system_id] = start_pos
                else:
                    start_positions[system_id] = None

            goal_positions: dict[int, Vec3] = {}
            for drone in self.config.drones:
                n = drone.system_id
                if n in targets and targets[n].position is not None:
                    goal_positions[n] = targets[n].position
                elif n in self.jobs and not self.jobs[n].local_frame and self.jobs[n].goal_position is not None:
                    goal_positions[n] = self.jobs[n].goal_position
                else:
                    state = states.get(n)
                    if state and state.position is not None and drone.origin is not None and self.safety.is_airborne(state, now):
                        goal_positions[n] = self.safety.common_position(state)
            self.safety.separation(goal_positions)

            for system_id, target in targets.items():
                existing = self.jobs.get(system_id)
                state = states[system_id]
                start_pos = start_positions[system_id]
                if existing and existing.phase == "active" and state.mode == "OFFBOARD":
                    self.jobs[system_id] = SetpointJob(
                        system_id=system_id,
                        phase="active",
                        start_position=start_pos,
                        goal_position=target.position,
                        last_position=start_pos,
                        yaw=target.yaw,
                        thrust=target.thrust,
                        arrival_time=target.arrival_time,
                        priming_started=existing.priming_started,
                        move_started=now,
                        switch_at=existing.switch_at,
                        last_tick=now,
                        mode_future=existing.mode_future,
                        arrived=(target.position is None),
                        iterations=existing.iterations,
                        last_target=existing.last_target,
                    )
                else:
                    self.jobs[system_id] = SetpointJob(
                        system_id=system_id,
                        phase="priming",
                        start_position=start_pos,
                        goal_position=target.position,
                        last_position=start_pos,
                        yaw=target.yaw,
                        thrust=target.thrust,
                        arrival_time=target.arrival_time,
                        priming_started=now,
                        move_started=None,
                        switch_at=None,
                        last_tick=now,
                        arrived=False,
                    )
                self.last_reasons.pop(system_id, None)
                self.logger.write(
                    "setpoint_direct_started",
                    target=system_id,
                    goal=list(target.position) if target.position is not None else None,
                    arrival_time=target.arrival_time,
                    thrust=target.thrust,
                    yaw=target.yaw,
                )
            return self.status(list(targets))

    def _current_position(self, job: SetpointJob, state) -> Vec3:
        if job.local_frame:
            if state.position is None:
                raise SafetyError(f"Drone {state.system_id}: stale/missing position")
            return state.position
        return self.safety.common_position(state)

    def _check_takeoff_bounds(self, job: SetpointJob, pos: Vec3):
        if not job.local_frame:
            if (pos.x**2 + pos.y**2)**0.5 > self.config.max_radius:
                raise SafetyError("Target exceeds common-frame horizontal radius")
            if -pos.z > self.config.max_altitude + 1e-6:
                raise SafetyError("Target exceeds common-frame altitude limits")
        if job.start_position is not None:
            if job.start_position.z - pos.z > self.config.max_altitude + 1e-6:
                raise SafetyError("Takeoff target exceeds max_altitude")
            if pos.z > job.start_position.z + 0.1:
                raise SafetyError("Takeoff target below ground start altitude")

    def _activate_job(self, job: SetpointJob, state, now: float):
        job.phase = "active"
        job.move_started = now
        if job.is_takeoff:
            anchor = self._current_position(job, state)
            job.start_position = anchor
            job.last_position = anchor
            job.goal_position = Vec3(anchor.x, anchor.y, anchor.z - job.takeoff_height)
            self._check_takeoff_bounds(job, job.goal_position)
        elif job.yaw_delta is not None:
            if state.yaw is None or state.attitude_at is None or now - state.attitude_at > self.config.state_timeout:
                raise SafetyError(f"Drone {job.system_id}: stale/missing attitude yaw for spin")
            anchor = self.safety.common_position(state)
            job.start_yaw = self.safety.common_yaw(state)
            job.yaw = wrap_angle(job.start_yaw + job.yaw_delta)
            job.start_position = anchor
            job.last_position = anchor
            job.goal_position = anchor
        elif job.trajectory is not None:
            anchor = self.safety.common_position(state)
            start_yaw = None
            if state.yaw is not None and state.attitude_at is not None and now - state.attitude_at <= self.config.state_timeout:
                start_yaw = self.safety.common_yaw(state)
            if job.trajectory.frame == "body" and start_yaw is None:
                raise SafetyError(f"Drone {job.system_id}: stale/missing attitude yaw for body-frame trajectory")
            resolved = job.trajectory.resolve(anchor, start_yaw)
            resolved.validate(
                self.safety,
                self.config.max_speed,
                anchor,
                max_start_jump=min(1.0, self.config.max_tracking_error),
            )
            job.resolved_trajectory = resolved
            job.start_position = anchor
            job.last_position = anchor
            job.goal_position = resolved.samples[-1].position
            job.arrival_time = resolved.duration
            job.yaw = resolved.samples[-1].yaw
        elif job.goal_position is not None:
            anchor = self.safety.common_position(state)
            if job.arrival_time is not None:
                distance = (job.goal_position - anchor).norm()
                if distance / job.arrival_time > self.config.max_speed + 1e-6:
                    raise SafetyError(
                        f"Drone {job.system_id}: arrival_time {job.arrival_time:.2f}s exceeds max_speed"
                    )
            job.start_position = anchor
            job.last_position = anchor
        else:
            job.arrived = True
        self.logger.write("setpoint_direct_active", target=job.system_id, takeoff=job.is_takeoff)

    def takeoff(
        self,
        ids: list[int],
        height: float = 1.0,
        *,
        arrival_time: float | None = None,
        yaw: float | None = None,
    ) -> dict:
        if not ids:
            raise ValueError("At least one target is required")
        for system_id in ids:
            self.config.drone(system_id)
        if isinstance(height, bool) or not isinstance(height, (int, float)) or not math.isfinite(height):
            raise ValueError("Takeoff height must be a finite number")
        height = float(height)
        if not self.config.min_altitude <= height <= self.config.max_altitude:
            raise ValueError("Takeoff altitude outside limits")
        if yaw is not None:
            if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw):
                raise ValueError("Takeoff yaw must be a finite number")
            yaw = float(yaw)
        if arrival_time is None:
            climb_speed = min(0.4, self.config.max_speed)
            effective_time = max(2.0, height / climb_speed)
        else:
            if (
                isinstance(arrival_time, bool)
                or not isinstance(arrival_time, (int, float))
                or not math.isfinite(arrival_time)
                or arrival_time <= 0
            ):
                raise ValueError("Takeoff time must be a finite positive number")
            effective_time = float(arrival_time)
            required_speed = height / effective_time
            if required_speed > self.config.max_speed + 1e-6:
                raise SafetyError(
                    f"Takeoff height {height:.2f}m in {effective_time:.2f}s requires "
                    f"{required_speed:.2f} m/s > max_speed {self.config.max_speed:.2f} m/s "
                    f"(min {height / self.config.max_speed:.2f}s)"
                )

        all_have_origin = all(self.config.drone(n).origin is not None for n in ids)
        use_local = (len(ids) == 1) and (not self.config.frame_confirmed or not all_have_origin)
        if not use_local and not self.config.frame_confirmed:
            raise SafetyError("Set frame_confirmed only after validating the common NED frame and origins")

        with self.lock:
            states, now = self.registry.snapshot(), time.monotonic()
            start_positions: dict[int, Vec3] = {}
            target_goals: dict[int, Vec3] = {}
            for system_id in ids:
                state = states.get(system_id)
                self.safety.ready(
                    state,
                    now,
                    airborne=False,
                    require_position=True,
                    require_armed=False,
                    require_common=not use_local,
                )
                if state.landed != 1 or state.landed_at is None or now - state.landed_at > self.config.health_timeout:
                    raise SafetyError(f"Drone {system_id}: Offboard takeoff requires fresh ON_GROUND state")
                start_pos = state.position if use_local else self.safety.common_position(state)
                goal_pos = Vec3(start_pos.x, start_pos.y, start_pos.z - height)
                if not use_local:
                    if (goal_pos.x**2 + goal_pos.y**2)**0.5 > self.config.max_radius:
                        raise SafetyError("Target exceeds common-frame horizontal radius")
                    if -goal_pos.z > self.config.max_altitude + 1e-6:
                        raise SafetyError("Target exceeds common-frame altitude limits")
                start_positions[system_id] = start_pos
                target_goals[system_id] = goal_pos

            if not use_local:
                goal_positions: dict[int, Vec3] = {}
                for drone in self.config.drones:
                    n = drone.system_id
                    if n in target_goals:
                        goal_positions[n] = target_goals[n]
                    elif n in self.jobs and not self.jobs[n].local_frame and self.jobs[n].goal_position is not None:
                        goal_positions[n] = self.jobs[n].goal_position
                    else:
                        state = states.get(n)
                        if state and state.position is not None and drone.origin is not None and self.safety.is_airborne(state, now):
                            goal_positions[n] = self.safety.common_position(state)
                self.safety.separation(goal_positions)

            for system_id in ids:
                start_pos = start_positions[system_id]
                goal_pos = target_goals[system_id]
                self.jobs[system_id] = SetpointJob(
                    system_id=system_id,
                    phase="priming",
                    start_position=start_pos,
                    goal_position=goal_pos,
                    last_position=start_pos,
                    yaw=yaw,
                    thrust=None,
                    arrival_time=effective_time,
                    priming_started=now,
                    move_started=None,
                    switch_at=None,
                    last_tick=now,
                    arrived=False,
                    is_takeoff=True,
                    takeoff_height=height,
                    local_frame=use_local,
                )
                self.last_reasons.pop(system_id, None)
                self.logger.write(
                    "setpoint_takeoff_started",
                    target=system_id,
                    height=height,
                    arrival_time=effective_time,
                    yaw=yaw,
                    local_frame=use_local,
                )
            return self.status(ids)

    def spin(self, ids: list[int], angle_deg: float, *, arrival_time: float | None = None) -> dict:
        if not ids:
            raise ValueError("At least one target is required")
        for system_id in ids:
            self.config.drone(system_id)
        if not self.config.frame_confirmed:
            raise SafetyError("Set frame_confirmed only after validating the common NED frame and origins")
        if (
            isinstance(angle_deg, bool)
            or not isinstance(angle_deg, (int, float))
            or not math.isfinite(angle_deg)
            or angle_deg == 0
            or abs(angle_deg) > 3600.0
        ):
            raise ValueError("Spin angle must be a finite non-zero number in -3600..3600 deg")
        angle_deg = float(angle_deg)
        if arrival_time is None:
            effective_time = max(2.0, abs(angle_deg) / 12.0)
        else:
            if (
                isinstance(arrival_time, bool)
                or not isinstance(arrival_time, (int, float))
                or not math.isfinite(arrival_time)
                or arrival_time <= 0
            ):
                raise ValueError("Spin time must be a finite positive number")
            effective_time = float(arrival_time)
            angular_speed = abs(angle_deg) / effective_time
            if angular_speed > 60.0 + 1e-6:
                raise SafetyError(
                    f"Spin {angle_deg:.1f} deg in {effective_time:.2f}s requires "
                    f"{angular_speed:.1f} deg/s > 60.0 deg/s (min {abs(angle_deg) / 60.0:.2f}s)"
                )
        angle_rad = math.radians(angle_deg)

        with self.lock:
            states, now = self.registry.snapshot(), time.monotonic()
            hold_positions: dict[int, Vec3] = {}
            start_yaws: dict[int, float] = {}
            for system_id in ids:
                state = states.get(system_id)
                self.safety.ready(state, now, airborne=True, require_position=True)
                if state.yaw is None or state.attitude_at is None or now - state.attitude_at > self.config.state_timeout:
                    raise SafetyError(f"Drone {system_id}: stale/missing attitude yaw for spin")
                existing = self.jobs.get(system_id)
                if (
                    existing
                    and existing.phase == "active"
                    and existing.last_position is not None
                    and not existing.local_frame
                    and state.mode == "OFFBOARD"
                ):
                    hold_pos = existing.last_position
                else:
                    hold_pos = self.safety.common_position(state)
                self.safety.bounds(hold_pos)
                hold_positions[system_id] = hold_pos
                start_yaws[system_id] = self.safety.common_yaw(state)

            goal_positions: dict[int, Vec3] = {}
            for drone in self.config.drones:
                n = drone.system_id
                if n in hold_positions:
                    goal_positions[n] = hold_positions[n]
                elif n in self.jobs and not self.jobs[n].local_frame and self.jobs[n].goal_position is not None:
                    goal_positions[n] = self.jobs[n].goal_position
                else:
                    state = states.get(n)
                    if state and state.position is not None and drone.origin is not None and self.safety.is_airborne(state, now):
                        goal_positions[n] = self.safety.common_position(state)
            self.safety.separation(goal_positions)

            for system_id in ids:
                existing = self.jobs.get(system_id)
                state = states[system_id]
                hold_pos = hold_positions[system_id]
                start_yaw = start_yaws[system_id]
                target_yaw = wrap_angle(start_yaw + angle_rad)
                if existing and existing.phase == "active" and not existing.local_frame and state.mode == "OFFBOARD":
                    self.jobs[system_id] = SetpointJob(
                        system_id=system_id,
                        phase="active",
                        start_position=hold_pos,
                        goal_position=hold_pos,
                        last_position=hold_pos,
                        yaw=target_yaw,
                        thrust=None,
                        arrival_time=effective_time,
                        priming_started=existing.priming_started,
                        move_started=now,
                        switch_at=existing.switch_at,
                        last_tick=now,
                        mode_future=existing.mode_future,
                        arrived=False,
                        iterations=existing.iterations,
                        last_target=existing.last_target,
                        start_yaw=start_yaw,
                        yaw_delta=angle_rad,
                    )
                else:
                    self.jobs[system_id] = SetpointJob(
                        system_id=system_id,
                        phase="priming",
                        start_position=hold_pos,
                        goal_position=hold_pos,
                        last_position=hold_pos,
                        yaw=start_yaw,
                        thrust=None,
                        arrival_time=effective_time,
                        priming_started=now,
                        move_started=None,
                        switch_at=None,
                        last_tick=now,
                        arrived=False,
                        start_yaw=start_yaw,
                        yaw_delta=angle_rad,
                    )
                self.last_reasons.pop(system_id, None)
                self.logger.write(
                    "setpoint_spin_started",
                    target=system_id,
                    angle_deg=angle_deg,
                    arrival_time=effective_time,
                )
            return self.status(ids)

    def follow_path(self, paths: dict[int, TrajectoryPath]) -> dict:
        if not paths:
            raise ValueError("At least one trajectory target is required")
        for system_id in paths:
            self.config.drone(system_id)
        if not self.config.frame_confirmed:
            raise SafetyError("Set frame_confirmed only after validating the common NED frame and origins")

        with self.lock:
            states, now = self.registry.snapshot(), time.monotonic()
            resolved_paths: dict[int, ResolvedTrajectory] = {}
            start_positions: dict[int, Vec3] = {}
            max_jump = min(1.0, self.config.max_tracking_error)

            for system_id, traj in paths.items():
                state = states.get(system_id)
                self.safety.ready(state, now, airborne=True, require_position=True)
                start_yaw = None
                if state.yaw is not None and state.attitude_at is not None and now - state.attitude_at <= self.config.state_timeout:
                    start_yaw = self.safety.common_yaw(state)
                if traj.frame == "body" and start_yaw is None:
                    raise SafetyError(f"Drone {system_id}: stale/missing attitude yaw for body-frame trajectory")
                existing = self.jobs.get(system_id)
                if (
                    existing
                    and existing.phase == "active"
                    and existing.last_position is not None
                    and not existing.local_frame
                    and state.mode == "OFFBOARD"
                ):
                    start_pos = existing.last_position
                else:
                    start_pos = self.safety.common_position(state)
                resolved = traj.resolve(start_pos, start_yaw)
                resolved.validate(self.safety, self.config.max_speed, start_pos, max_start_jump=max_jump)
                resolved_paths[system_id] = resolved
                start_positions[system_id] = start_pos

            max_dur = max((r.duration for r in resolved_paths.values()), default=0.0)
            sample_times = {0.0, max_dur}
            for r in resolved_paths.values():
                sample_times.update(r.times)
            steps = int(max_dur / 0.25)
            for k in range(1, steps + 1):
                sample_times.add(k * 0.25)

            for t_sample in sorted(sample_times):
                positions_at_t: dict[int, Vec3] = {}
                for drone in self.config.drones:
                    n = drone.system_id
                    if n in resolved_paths:
                        pos, _, _, _ = resolved_paths[n].evaluate(t_sample, self.config.max_speed)
                        positions_at_t[n] = pos
                    elif n in self.jobs and not self.jobs[n].local_frame:
                        job = self.jobs[n]
                        if job.resolved_trajectory is not None:
                            elapsed_n = (
                                max(0.0, now - job.move_started) + t_sample
                                if job.phase == "active" and job.move_started is not None
                                else 0.0
                            )
                            pos, _, _, _ = job.resolved_trajectory.evaluate(elapsed_n, self.config.max_speed)
                            positions_at_t[n] = pos
                        elif job.goal_position is not None:
                            positions_at_t[n] = job.goal_position
                    else:
                        state = states.get(n)
                        if state and state.position is not None and drone.origin is not None and self.safety.is_airborne(state, now):
                            positions_at_t[n] = self.safety.common_position(state)
                self.safety.separation(positions_at_t)

            for system_id, traj in paths.items():
                existing = self.jobs.get(system_id)
                state = states[system_id]
                resolved = resolved_paths[system_id]
                start_pos = start_positions[system_id]
                goal_pos = resolved.samples[-1].position
                end_yaw = resolved.samples[-1].yaw
                if existing and existing.phase == "active" and not existing.local_frame and state.mode == "OFFBOARD":
                    self.jobs[system_id] = SetpointJob(
                        system_id=system_id,
                        phase="active",
                        start_position=start_pos,
                        goal_position=goal_pos,
                        last_position=start_pos,
                        yaw=end_yaw,
                        thrust=None,
                        arrival_time=resolved.duration,
                        priming_started=existing.priming_started,
                        move_started=now,
                        switch_at=existing.switch_at,
                        last_tick=now,
                        mode_future=existing.mode_future,
                        arrived=False,
                        iterations=existing.iterations,
                        last_target=existing.last_target,
                        trajectory=traj,
                        resolved_trajectory=resolved,
                    )
                else:
                    self.jobs[system_id] = SetpointJob(
                        system_id=system_id,
                        phase="priming",
                        start_position=start_pos,
                        goal_position=goal_pos,
                        last_position=start_pos,
                        yaw=end_yaw,
                        thrust=None,
                        arrival_time=resolved.duration,
                        priming_started=now,
                        move_started=None,
                        switch_at=None,
                        last_tick=now,
                        arrived=False,
                        trajectory=traj,
                        resolved_trajectory=resolved,
                    )
                self.last_reasons.pop(system_id, None)
                self.logger.write(
                    "setpoint_path_started",
                    target=system_id,
                    path=traj.name,
                    frame=traj.frame,
                    relative=traj.relative,
                    duration=resolved.duration,
                    samples=len(resolved.samples),
                )
            return self.status(list(paths))

    def tick(self, now=None):
        with self.lock:
            if not self.jobs:
                return
            now = time.monotonic() if now is None else now
            states = self.registry.snapshot()
            candidates: dict[int, tuple[Target, Vec3 | None, bool]] = {}
            failed: list[tuple[int, str]] = []

            for system_id, job in list(self.jobs.items()):
                try:
                    if now - job.last_tick > 0.4:
                        raise SafetyError("Control loop missed its deadline")
                    dt = min(0.1, max(0.001, now - job.last_tick))
                    job.last_tick = now
                    state = states.get(system_id)
                    require_pos = job.goal_position is not None
                    self.safety.ready(
                        state,
                        now,
                        airborne=not job.is_takeoff,
                        require_position=require_pos,
                        require_armed=(job.phase == "active") if job.is_takeoff else True,
                        require_common=not job.local_frame,
                    )
                    if job.phase in ("arming", "active") and state.mode != "OFFBOARD":
                        raise SafetyError(f"Drone {system_id} left OFFBOARD; operator/autopilot takeover")

                    arrived_now = False
                    next_last_pos = job.last_position
                    if job.phase in ("priming", "switching", "arming"):
                        if job.yaw_delta is not None:
                            hold_yaw = job.start_yaw
                        elif job.resolved_trajectory is not None:
                            hold_yaw = job.resolved_trajectory.samples[0].yaw
                        else:
                            hold_yaw = job.yaw
                        if job.goal_position is not None:
                            hold_pos = self._current_position(job, state) if job.is_takeoff else job.start_position
                            target = Target(system_id, position=hold_pos, yaw=hold_yaw, thrust=job.thrust)
                            next_last_pos = hold_pos
                        else:
                            target = Target(system_id, yaw=hold_yaw, thrust=job.thrust)
                    else:
                        if job.yaw_delta is not None:
                            elapsed = max(0.0, now - job.move_started)
                            frac = min(1.0, elapsed / job.arrival_time)
                            cur_yaw = wrap_angle(job.start_yaw + job.yaw_delta * frac)
                            if frac >= 1.0 and not job.arrived:
                                arrived_now = True
                            pos = job.start_position
                            target = Target(
                                system_id,
                                position=pos,
                                velocity=Vec3(0.0, 0.0, 0.0),
                                yaw=cur_yaw,
                                thrust=job.thrust,
                            )
                            next_last_pos = pos
                        elif job.resolved_trajectory is not None:
                            elapsed = max(0.0, now - job.move_started)
                            pos, vel, cur_yaw, arrived_eval = job.resolved_trajectory.evaluate(elapsed, self.config.max_speed)
                            if arrived_eval and not job.arrived:
                                arrived_now = True
                            target = Target(system_id, position=pos, velocity=vel, yaw=cur_yaw, thrust=job.thrust)
                            next_last_pos = pos
                        elif job.goal_position is not None:
                            if job.arrival_time is not None:
                                elapsed = max(0.0, now - job.move_started)
                                frac = min(1.0, elapsed / job.arrival_time)
                                delta = job.goal_position - job.start_position
                                pos = job.start_position + delta.scale(frac)
                                vel = delta.scale(1.0 / job.arrival_time) if frac < 1.0 else Vec3(0.0, 0.0, 0.0)
                                if vel.norm() > self.config.max_speed:
                                    vel = vel.scale(self.config.max_speed / vel.norm())
                                if frac >= 1.0 and not job.arrived:
                                    arrived_now = True
                                target = Target(system_id, position=pos, velocity=vel, yaw=job.yaw, thrust=job.thrust)
                            else:
                                start = job.last_position if job.last_position is not None else self._current_position(job, state)
                                delta = job.goal_position - start
                                dist = delta.norm()
                                pos = start + delta.scale(min(1.0, self.config.max_speed * dt / dist)) if dist else start
                                if (job.goal_position - pos).norm() < 1e-4 and not job.arrived:
                                    arrived_now = True
                                target = Target(system_id, position=pos, yaw=job.yaw, thrust=job.thrust)
                            next_last_pos = pos
                        else:
                            if not job.arrived:
                                arrived_now = True
                            target = Target(system_id, yaw=job.yaw, thrust=job.thrust)

                    if target.position is not None:
                        current = self._current_position(job, state)
                        if job.is_takeoff:
                            self._check_takeoff_bounds(job, target.position)
                        else:
                            self.safety.bounds(target.position)
                        if (target.position - current).norm() > self.config.max_tracking_error:
                            raise SafetyError(f"Drone {system_id}: target too far from actual position")
                    candidates[system_id] = (target, next_last_pos, arrived_now)
                except Exception as exc:
                    failed.append((system_id, str(exc)))

            for system_id, reason in failed:
                self.stop([system_id], reason=reason)

            if not candidates:
                return

            positions: dict[int, Vec3] = {}
            for drone in self.config.drones:
                n = drone.system_id
                if n in candidates and candidates[n][0].position is not None and not self.jobs[n].local_frame:
                    positions[n] = candidates[n][0].position
                else:
                    state = states.get(n)
                    if state and state.position is not None and drone.origin is not None and self.safety.is_airborne(state, now):
                        positions[n] = self.safety.common_position(state)
            try:
                self.safety.separation(positions)
            except Exception as exc:
                self.stop(list(candidates), reason=str(exc))
                return

            for system_id, (target, next_last_pos, arrived_now) in candidates.items():
                job = self.jobs.get(system_id)
                if job is None:
                    continue
                state = states[system_id]
                try:
                    self._send(target, state, local_frame=job.local_frame)
                    job.last_position = next_last_pos
                    job.last_target = target
                    job.iterations += 1
                    if arrived_now and not job.arrived:
                        job.arrived = True
                        self.logger.write("setpoint_direct_arrived", target=system_id)

                    if job.phase == "priming" and now - job.priming_started >= 1.2:
                        job.mode_future = self.commands.send(system_id, state.component_id, 176, MODE_PARAMS["offboard"], "offboard")
                        job.phase, job.switch_at = "switching", now
                    elif job.phase == "switching":
                        if job.mode_future.done() and not job.mode_future.result()["acknowledged"]:
                            raise SafetyError("PX4 refused OFFBOARD")
                        if job.mode_future.done() and state.mode == "OFFBOARD":
                            if job.is_takeoff and not state.armed:
                                job.arm_future = self.commands.send(system_id, state.component_id, 400, [1.0], "arm")
                                job.phase, job.arm_at = "arming", now
                                self.logger.write("setpoint_takeoff_arming", target=system_id)
                            else:
                                self._activate_job(job, state, now)
                        elif now - job.switch_at > 4:
                            raise SafetyError("OFFBOARD not confirmed by ACK and heartbeat")
                    elif job.phase == "arming":
                        if job.arm_future.done() and not job.arm_future.result()["acknowledged"]:
                            arm_res = job.arm_future.result()
                            raise SafetyError(
                                f"PX4 refused arm during Offboard takeoff: "
                                f"{arm_res.get('error') or arm_res.get('result_name')}"
                            )
                        if job.arm_future.done() and state.armed:
                            self._activate_job(job, state, now)
                        elif now - job.arm_at > 4:
                            raise SafetyError("Arm not confirmed by ACK and heartbeat during Offboard takeoff")
                except Exception as exc:
                    self.stop([system_id], reason=str(exc))

    def _send(self, target: Target, state, local_frame: bool = False):
        drone = self.config.drone(target.system_id)
        if local_frame:
            local = target
            common_dict = None
        elif drone.origin is not None:
            local = FrameTransform(drone.origin, drone.yaw_offset).target_to_local(target)
            common_dict = asdict(target)
        else:
            local_yaw = wrap_angle(target.yaw - drone.yaw_offset) if target.yaw is not None else None
            local = Target(target.system_id, position=None, velocity=None, yaw=local_yaw, thrust=target.thrust)
            common_dict = asdict(target)
        self.transport.setpoint(local, state.component_id)
        self.logger.write("setpoint", target=target.system_id, common=common_dict, local=asdict(local))

    def stop(self, ids=None, reason="Operator stopped setpoint", skip_ids=()):
        with self.lock:
            stop_ids = list(self.jobs) if ids is None else [n for n in ids if n in self.jobs]
            if not stop_ids:
                return
            states, now = self.registry.snapshot(), time.monotonic()
            for n in stop_ids:
                self.jobs.pop(n, None)
                self.last_reasons[n] = reason
                self.logger.write("setpoint_direct_stopped", target=n, reason=reason)
                if n in skip_ids:
                    continue
                state = states.get(n)
                if state and state.mode == "OFFBOARD" and state.heartbeat_at is not None and now - state.heartbeat_at < self.config.heartbeat_timeout:
                    try:
                        self.commands.fallback(n, state.component_id, self.config.failsafe)
                    except Exception as exc:
                        self.logger.write("failsafe_send_failed", target=n, error=str(exc))

    def release(self, ids):
        with self.lock:
            for n in ids:
                self.jobs.pop(n, None)

    def wait(self, ids=None, timeout: float = 30.0) -> dict:
        if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not 0 < timeout <= 3600:
            raise ValueError("Setpoint wait timeout must be 0..3600 seconds")
        with self.lock:
            watch_ids = list(self.jobs) if ids is None else list(ids)
            if not watch_ids:
                raise RuntimeError("No active setpoint jobs")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                for n in watch_ids:
                    if n not in self.jobs:
                        raise RuntimeError(self.last_reasons.get(n, f"Drone {n} setpoint stopped"))
                if all(self.jobs[n].phase == "active" and self.jobs[n].arrived for n in watch_ids):
                    return self.status(watch_ids)
            time.sleep(0.02)
        raise RuntimeError("Timed out waiting for setpoint arrival")

    def status(self, ids=None) -> dict:
        with self.lock:
            states, now = self.registry.snapshot(), time.monotonic()
            id_set = set(ids) if ids is not None else None
            active = {}
            for n, job in sorted(self.jobs.items()):
                if id_set is not None and n not in id_set:
                    continue
                elapsed = None
                remaining_time = None
                progress = None
                if job.phase == "active" and job.move_started is not None:
                    elapsed = max(0.0, now - job.move_started)
                    if job.arrival_time is not None:
                        remaining_time = max(0.0, job.arrival_time - elapsed)
                        progress = min(1.0, elapsed / job.arrival_time)
                tracking_error = None
                state = states.get(n)
                if state is not None and state.position is not None and job.last_target is not None and job.last_target.position is not None:
                    error = job.last_target.position - self._current_position(job, state)
                    tracking_error = {"xyz": list(error), "norm": error.norm(), "state_age": state.age(state.position_at, now)}
                active[str(n)] = {
                    "mode": (
                        "path"
                        if job.resolved_trajectory is not None
                        else ("spin" if job.yaw_delta is not None else ("takeoff" if job.is_takeoff else "direct"))
                    ),
                    "path": job.resolved_trajectory.name if job.resolved_trajectory is not None else None,
                    "local_frame": job.local_frame,
                    "phase": job.phase,
                    "start_position": list(job.start_position) if job.start_position is not None else None,
                    "goal_position": list(job.goal_position) if job.goal_position is not None else None,
                    "current_target": list(job.last_target.position) if job.last_target and job.last_target.position is not None else None,
                    "thrust": job.thrust,
                    "yaw": job.yaw,
                    "yaw_delta_deg": math.degrees(job.yaw_delta) if job.yaw_delta is not None else None,
                    "current_yaw_deg": math.degrees(job.last_target.yaw) if job.last_target and job.last_target.yaw is not None else None,
                    "arrival_time": job.arrival_time,
                    "elapsed": elapsed,
                    "remaining_time": remaining_time,
                    "progress": progress,
                    "arrived": job.arrived,
                    "tracking_error": tracking_error,
                    "iterations": job.iterations,
                }
            reasons = {
                str(n): reason
                for n, reason in sorted(self.last_reasons.items())
                if id_set is None or n in id_set
            }
            return {"active": active, "last_reasons": reasons}
