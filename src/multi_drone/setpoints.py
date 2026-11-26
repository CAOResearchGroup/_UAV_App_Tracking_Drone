from __future__ import annotations

import threading
import time
from concurrent.futures import Future
from dataclasses import asdict, dataclass

from .commands import MODE_PARAMS
from .frames import FrameTransform, wrap_angle
from .models import Target, Vec3
from .safety import SafetyError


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
                    if existing and existing.phase == "active" and existing.last_position is not None and state.mode == "OFFBOARD":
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
                elif n in self.jobs and self.jobs[n].goal_position is not None:
                    goal_positions[n] = self.jobs[n].goal_position
                else:
                    state = states.get(n)
                    if state and state.position is not None and drone.origin is not None and state.landed == 2:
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
                    self.safety.ready(state, now, airborne=True, require_position=require_pos)
                    if job.phase == "active" and state.mode != "OFFBOARD":
                        raise SafetyError(f"Drone {system_id} left OFFBOARD; operator/autopilot takeover")

                    arrived_now = False
                    next_last_pos = job.last_position
                    if job.phase in ("priming", "switching"):
                        if job.goal_position is not None:
                            target = Target(system_id, position=job.start_position, yaw=job.yaw, thrust=job.thrust)
                        else:
                            target = Target(system_id, yaw=job.yaw, thrust=job.thrust)
                    else:
                        if job.goal_position is not None:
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
                                start = job.last_position if job.last_position is not None else self.safety.common_position(state)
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
                        current = self.safety.common_position(state)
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
                if n in candidates and candidates[n][0].position is not None:
                    positions[n] = candidates[n][0].position
                else:
                    state = states.get(n)
                    if state and state.position is not None and drone.origin is not None and state.landed == 2:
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
                    self._send(target, state)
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
                            job.phase = "active"
                            job.move_started = now
                            if job.goal_position is not None:
                                anchor = self.safety.common_position(state)
                                if job.arrival_time is not None:
                                    distance = (job.goal_position - anchor).norm()
                                    if distance / job.arrival_time > self.config.max_speed + 1e-6:
                                        raise SafetyError(
                                            f"Drone {system_id}: arrival_time {job.arrival_time:.2f}s exceeds max_speed"
                                        )
                                job.start_position = anchor
                                job.last_position = anchor
                            else:
                                job.arrived = True
                            self.logger.write("setpoint_direct_active", target=system_id)
                        elif now - job.switch_at > 4:
                            raise SafetyError("OFFBOARD not confirmed by ACK and heartbeat")
                except Exception as exc:
                    self.stop([system_id], reason=str(exc))

    def _send(self, target: Target, state):
        drone = self.config.drone(target.system_id)
        if drone.origin is not None:
            local = FrameTransform(drone.origin, drone.yaw_offset).target_to_local(target)
        else:
            local_yaw = wrap_angle(target.yaw - drone.yaw_offset) if target.yaw is not None else None
            local = Target(target.system_id, position=None, velocity=None, yaw=local_yaw, thrust=target.thrust)
        self.transport.setpoint(local, state.component_id)
        self.logger.write("setpoint", target=target.system_id, common=asdict(target), local=asdict(local))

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
                    error = job.last_target.position - self.safety.common_position(state)
                    tracking_error = {"xyz": list(error), "norm": error.norm(), "state_age": state.age(state.position_at, now)}
                active[str(n)] = {
                    "phase": job.phase,
                    "start_position": list(job.start_position) if job.start_position is not None else None,
                    "goal_position": list(job.goal_position) if job.goal_position is not None else None,
                    "current_target": list(job.last_target.position) if job.last_target and job.last_target.position is not None else None,
                    "thrust": job.thrust,
                    "yaw": job.yaw,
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
