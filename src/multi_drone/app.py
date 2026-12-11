from __future__ import annotations

import threading
import time
import math

from .algorithm_runtime import AlgorithmRunner
from .commands import CommandService, MODE_PARAMS
from .connection import MavlinkTransport
from .exporter import export_csv
from .formation import Coordinator
from .frames import FrameCalibrator, flu_to_ned
from .logger import EventLog
from .models import Registry, Target, Vec3
from .notifications import add_notification
from .parameters import ParameterService, decode_parameter, encode_parameter
from .plotting import PlotService
from .safety import Safety, SafetyError
from .setpoints import SetpointController
from .simulator import SimTransport
from .telemetry import Telemetry
from .telemetry_rates import TelemetryRates
from .trajectories import load_csv_trajectories


class App:
    def __init__(self, config, log_dir="logs"):
        self.config = config
        self.logger = EventLog(log_dir)
        self.runner = AlgorithmRunner()
        self.safety = Safety(config)
        self.transport = self.coordinator = self.setpoints = self.calibrator = self.commands = self.parameters = None
        self.registry = Registry()
        self.telemetry_rates = TelemetryRates()
        self.stop_event = threading.Event()
        self.threads = []
        self.last_error = None
        self.endpoint = None
        self.plots = PlotService(self)
        self.logger.write("session", config=config.as_dict())

    def connect(self, endpoint="sim"):
        new_transport = SimTransport(self.config) if endpoint == "sim" else MavlinkTransport(endpoint, self.config.source_system)
        self.disconnect()
        self.endpoint, self.transport = endpoint, new_transport
        self.registry = Registry()
        self.telemetry = Telemetry(self.registry, self.config.battery_id)
        self.telemetry_rates = TelemetryRates()
        self.commands = CommandService(new_transport, self.logger, self.config.source_system)
        self.parameters = ParameterService(new_transport, self.logger)
        self.calibrator = FrameCalibrator(self.config, self.registry, self.logger)
        self.setpoints = SetpointController(self.config, self.registry, self.safety, self.commands, new_transport, self.logger)
        self.coordinator = Coordinator(self.config, self.registry, self.safety, self.commands, new_transport, self.runner, self.logger, on_start=self.setpoints.release)
        self.stop_event = threading.Event()
        self.last_error = None
        self._discovered = set()
        self._reboot_at = {}
        self.threads = [threading.Thread(target=self._receive_loop, name="mavlink-io", daemon=True),
                        threading.Thread(target=self._control_loop, name="formation-control", daemon=True)]
        for thread in self.threads:
            thread.start()
        self.logger.write("connected", endpoint=endpoint)

    def _receive_loop(self):
        last_heartbeat = 0
        while not self.stop_event.is_set():
            try:
                packet = self.transport.receive(0.01)
                now = time.monotonic()
                self.telemetry.tick(now)
                if packet:
                    prev_state = self.registry.vehicles.get(packet.system_id)
                    prev_hb = prev_state.heartbeat_at if prev_state else None
                    accepted = self.telemetry.ingest(packet, now)
                    if accepted:
                        self.commands.handle(packet)
                        self.parameters.handle(packet)
                        self.logger.write("telemetry", system_id=packet.system_id, component_id=packet.component_id,
                                          message=packet.kind, sequence=packet.sequence, data=self._clean(packet.data))
                        if packet.kind == "HEARTBEAT":
                            if packet.system_id not in self._discovered:
                                self._discovered.add(packet.system_id)
                                self.request_streams(packet.system_id)
                            elif prev_hb is None or (
                                packet.system_id in self._reboot_at and now - prev_hb > self.config.heartbeat_timeout
                            ):
                                self.request_streams(packet.system_id)
                                self._reboot_at.pop(packet.system_id, None)
                if now-last_heartbeat >= 1:
                    self.transport.heartbeat()
                    last_heartbeat = now
                    for state in self.registry.snapshot().values():
                        self.logger.write("vehicle_state", **state.as_dict(now))
                self.commands.tick(now)
                self.parameters.tick(now)
                # This RX thread owns discovery; rate requests only need component IDs.
                self.telemetry_rates.tick(self.commands, self.registry.vehicles)
            except (ValueError, KeyError, TypeError, OverflowError) as exc:
                self.logger.write("packet_rejected", error=str(exc))
            except Exception as exc:
                if self.stop_event.is_set():
                    break
                self.last_error = str(exc)
                self.logger.write("connection_error", error=str(exc))
                # Coordinator is stopped on its own thread; RX thread must not wait on plugin lock.
                self.stop_event.wait(0.05)

    def _control_loop(self):
        period = 1/self.config.rate_hz
        while not self.stop_event.is_set():
            start = time.monotonic()
            if self.coordinator:
                self.coordinator.tick(start)
            if self.setpoints:
                self.setpoints.tick(start)
            self.stop_event.wait(max(0, period-(time.monotonic()-start)))

    @staticmethod
    def _clean(value):
        import math
        if isinstance(value, dict):
            return {str(k): App._clean(v) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            return [App._clean(v) for v in value]
        if isinstance(value, bytes):
            return value.decode("utf-8", errors="replace")
        if isinstance(value, float) and not math.isfinite(value):
            return None
        return value

    def wait_for_vehicles(self, count=1, timeout=5):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            if len(self.registry.snapshot()) >= count:
                return
            time.sleep(0.02)
        raise TimeoutError(f"Discovered fewer than {count} PX4 vehicles")

    def request_streams(self, system_id):
        self.telemetry_rates.discover(system_id)

    def set_telemetry_rate(self, system_id, group, hz, epoch):
        if self.transport is None or epoch != id(self.registry):
            raise ValueError("Kết nối đã thay đổi; chọn lại drone")
        self.telemetry_rates.set_group(system_id, group, hz)

    def request_reboot(self, system_id, epoch):
        if self.transport is None or epoch != id(self.registry):
            raise ValueError("Kết nối đã thay đổi; chọn lại drone")
        if isinstance(system_id, bool) or not isinstance(system_id, int) or not 1 <= system_id <= 255:
            raise ValueError("Invalid drone ID")
        return self.command("reboot", [system_id])

    def targets(self, token):
        if self.coordinator is None:
            raise RuntimeError("Not connected")
        if token == "all":
            return [d.system_id for d in self.config.drones]
        if token == "followers":
            return list(self.coordinator.follower_ids)
        if token == "leader":
            return [self.coordinator.leader_id]
        ids = [int(n) for n in token.split(",")]
        if len(ids) != len(set(ids)) or not ids:
            raise ValueError("Targets must be distinct")
        return ids

    def send_setpoints(self, targets: dict[int, Target]) -> dict:
        if self.transport is None or self.setpoints is None:
            raise RuntimeError("Not connected")
        if self.coordinator and self.coordinator.phase != "idle" and (set(targets) & set(self.coordinator.follower_ids)):
            self.coordinator.stop("Direct setpoint command overrides formation", skip_ids=list(targets))
        return self.setpoints.send(targets)

    def send_fleet_setpoint(self, position: Vec3, *, arrival_time: float | None = None, thrust: float | None = None, yaw: float | None = None) -> dict:
        if self.transport is None:
            raise RuntimeError("Not connected")
        body_mode = bool(self.coordinator and self.coordinator.offset_frame == "body")
        leader_id = self.coordinator.leader_id if self.coordinator else self.config.leader_id
        leader_yaw = None
        if body_mode:
            if yaw is not None:
                leader_yaw = float(yaw)
            else:
                states, now = self.registry.snapshot(), time.monotonic()
                leader_state = states.get(leader_id)
                if (
                    leader_state is None
                    or leader_state.yaw is None
                    or leader_state.attitude_at is None
                    or now - leader_state.attitude_at > self.config.state_timeout
                ):
                    raise SafetyError(f"Drone {leader_id}: stale/missing attitude yaw for body-frame fleet setpoint")
                leader_yaw = self.safety.common_yaw(leader_state)
        targets = {}
        for drone in self.config.drones:
            if drone.system_id == leader_id or drone.role == "leader":
                pos = position
            else:
                offset = flu_to_ned(drone.offset, leader_yaw) if body_mode else drone.offset
                pos = position + offset
            targets[drone.system_id] = Target(
                drone.system_id,
                position=pos,
                yaw=yaw,
                thrust=thrust,
                arrival_time=arrival_time,
            )
        return self.send_setpoints(targets)

    def move_relative(
        self,
        ids,
        delta_flu: Vec3,
        *,
        arrival_time: float | None = None,
        yaw: float | None = None,
    ) -> dict:
        if self.transport is None or self.setpoints is None:
            raise RuntimeError("Not connected")
        if not ids:
            raise ValueError("At least one target is required")
        if not self.config.frame_confirmed:
            raise SafetyError("Set frame_confirmed only after validating the common NED frame and origins")
        states, now = self.registry.snapshot(), time.monotonic()
        targets = {}
        for n in ids:
            self.config.drone(n)
            state = states.get(n)
            self.safety.ready(state, now, airborne=True, require_position=True)
            if state.yaw is None or state.attitude_at is None or now - state.attitude_at > self.config.state_timeout:
                raise SafetyError(f"Drone {n}: stale/missing attitude yaw for relative move")
            with self.setpoints.lock:
                existing = self.setpoints.jobs.get(n)
                if (
                    existing
                    and existing.phase == "active"
                    and existing.last_position is not None
                    and not existing.local_frame
                    and state.mode == "OFFBOARD"
                ):
                    base_pos = existing.last_position
                else:
                    base_pos = self.safety.common_position(state)
            goal = base_pos + flu_to_ned(delta_flu, self.safety.common_yaw(state))
            targets[n] = Target(n, position=goal, yaw=yaw, arrival_time=arrival_time)
        return self.send_setpoints(targets)

    def takeoff_offboard(
        self,
        ids,
        height: float = 1.0,
        *,
        arrival_time: float | None = None,
        yaw: float | None = None,
    ) -> dict:
        if self.transport is None or self.setpoints is None:
            raise RuntimeError("Not connected")
        if self.coordinator and self.coordinator.phase != "idle" and (set(ids) & set(self.coordinator.follower_ids)):
            self.coordinator.stop("Direct setpoint command overrides formation", skip_ids=list(ids))
        return self.setpoints.takeoff(list(ids), height=height, arrival_time=arrival_time, yaw=yaw)

    def spin(
        self,
        ids,
        angle_deg: float,
        *,
        arrival_time: float | None = None,
    ) -> dict:
        if self.transport is None or self.setpoints is None:
            raise RuntimeError("Not connected")
        if self.coordinator and self.coordinator.phase != "idle" and (set(ids) & set(self.coordinator.follower_ids)):
            self.coordinator.stop("Direct setpoint command overrides formation", skip_ids=list(ids))
        return self.setpoints.spin(list(ids), angle_deg, arrival_time=arrival_time)

    def follow_path(
        self,
        ids,
        csv_path,
        *,
        frame: str | None = None,
        relative: bool | None = None,
    ) -> dict:
        if self.transport is None or self.setpoints is None:
            raise RuntimeError("Not connected")
        target_ids = list(ids)
        if not target_ids:
            raise ValueError("At least one target is required")
        if self.coordinator and self.coordinator.phase != "idle" and (set(target_ids) & set(self.coordinator.follower_ids)):
            self.coordinator.stop("Direct setpoint command overrides formation", skip_ids=target_ids)
        loaded = load_csv_trajectories(csv_path, ids=target_ids, frame=frame, relative=relative)
        if None in loaded:
            paths = {n: loaded[None] for n in target_ids}
        else:
            paths = {n: loaded[n] for n in target_ids}
        return self.setpoints.follow_path(paths)

    def calibrate(
        self,
        *,
        mode: str = "offset",
        duration: float = 1.5,
        d_init: dict[int, Vec3] | None = None,
        ids: list[int] | None = None,
        align_yaw: bool | None = None,
    ) -> dict:
        if self.transport is None or self.calibrator is None:
            raise RuntimeError("Not connected")
        if (self.coordinator and self.coordinator.phase != "idle") or (self.setpoints and self.setpoints.jobs):
            raise RuntimeError("Stop formation and direct setpoints before calibrating")
        leader_id = self.coordinator.leader_id if self.coordinator else None
        if ids is None and mode not in ("manual", "body") and self.coordinator:
            ids = list(self.coordinator.follower_ids)
        return self.calibrator.calibrate(
            mode=mode,
            duration=duration,
            d_init=d_init,
            ids=ids,
            leader_id=leader_id,
            align_yaw=align_yaw,
        )

    def export_csv(self, out_dir=None, *, drones=None, include_rotated: bool = True, sparse: bool = False) -> dict:
        self.logger.flush()
        return export_csv(self.logger.path, out_dir, drones=drones, include_rotated=include_rotated, sparse=sparse)

    def command(self, action, ids, altitude=3):
        if self.transport is None:
            raise RuntimeError("Not connected")
        if self.coordinator.phase != "idle" and set(ids) & set(self.coordinator.follower_ids):
            self.coordinator.stop("Operator command overrides formation", skip_ids=ids)
        if self.setpoints:
            self.setpoints.stop(ids=ids, reason="Operator command overrides setpoint", skip_ids=ids)
        states, now = self.registry.snapshot(), time.monotonic()
        futures, results, sent_at = {}, [], {}
        takeoff_mode_targets: set[int] = set()
        for n in ids:
            try:
                state = states.get(n)
                if action == "kill":
                    if state is None or state.autopilot != 12:
                        raise SafetyError("Drone missing or unsupported autopilot")
                    cmd, params = 400, [0., 21196.]
                else:
                    self.safety.connected(state, now)
                    if action == "arm":
                        cmd, params = 400, [1.]
                    elif action == "disarm":
                        if state.landed != 1 or state.landed_at is None or now-state.landed_at > self.config.health_timeout:
                            raise SafetyError("Disarm requires fresh ON_GROUND state")
                        cmd, params = 400, [0.]
                    elif action == "reboot":
                        if state.armed is not False:
                            raise SafetyError("Reboot requires disarmed drone")
                        if state.landed in (2, 3, 4) and state.landed_at is not None and now-state.landed_at <= self.config.health_timeout:
                            raise SafetyError("Reboot requires drone on ground")
                        cmd, params = 246, [1.]
                    elif action == "takeoff":
                        if state.landed != 1:
                            raise SafetyError("Takeoff requires ON_GROUND drone")
                        if not self.config.min_altitude <= altitude <= self.config.max_altitude:
                            raise ValueError("Takeoff altitude outside limits")
                        if not state.armed or state.home_amsl is None:
                            cmd, params = 176, MODE_PARAMS["takeoff"]
                            takeoff_mode_targets.add(n)
                        else:
                            cmd, params = 22, [0., 0., 0., float("nan"), float("nan"), float("nan"), state.home_amsl+altitude]
                    elif action in ("position", "hold", "land", "rtl"):
                        cmd, params = 176, MODE_PARAMS[action]
                    else:
                        raise ValueError("Use arm, disarm, kill, reboot, takeoff, position, hold, land, rtl")
                sent_at[n] = time.monotonic()
                futures[n] = self.commands.send(n, state.component_id, cmd, params, action, replace=(action == "kill"))
            except Exception as exc:
                results.append({"target": n, "error": str(exc), "acknowledged": False})
        for n, future in futures.items():
            try:
                result = future.result(timeout=35)
                if result["acknowledged"] and (action == "position" or n in takeoff_mode_targets):
                    expected_mode = "POSCTL" if action == "position" else "TAKEOFF"
                    deadline = time.monotonic()+3
                    while time.monotonic() < deadline:
                        latest = self.registry.snapshot().get(n)
                        if (latest and latest.mode == expected_mode and latest.heartbeat_at is not None
                                and latest.heartbeat_at >= sent_at[n]):
                            result["state_confirmed"] = True
                            if expected_mode == "TAKEOFF" and not latest.armed:
                                result["mode_only"] = True
                                result["note"] = "Đã chuyển sang mode TAKEOFF (dùng MIS_TAKEOFF_ALT); chạy arm để cất cánh"
                            break
                        time.sleep(.01)
                    else:
                        result["state_confirmed"] = False
                        result["error"] = f"ACK received but {expected_mode} not confirmed by a new heartbeat"
                # ACK may arrive before the next heartbeat. Do not let an immediate
                # takeoff observe the old disarmed state after a successful arm.
                if result["acknowledged"] and action in ("arm", "disarm", "kill"):
                    expected = action == "arm"
                    deadline = time.monotonic()+3
                    while time.monotonic() < deadline:
                        latest = self.registry.snapshot().get(n)
                        if latest and latest.armed is expected:
                            result["state_confirmed"] = True
                            break
                        time.sleep(.01)
                    else:
                        result["state_confirmed"] = False
                        result["error"] = "ACK received but armed state not confirmed by heartbeat"
                results.append(result)
            except Exception as exc:
                results.append({"target": n, "error": str(exc), "acknowledged": False})
        failures = [r for r in results if not r["acknowledged"] or not r.get("state_confirmed", True)]
        if failures and sent_at:
            # STATUSTEXT may follow the ACK; allow a short receive window off the RX thread.
            time.sleep(.2)
        with self.registry.lock:
            for result in failures:
                state = self.registry.vehicles.get(result["target"])
                if state is None:
                    continue
                since = sent_at.get(result["target"], now)
                result["recent_messages"] = [dict(m) for m in state.status_messages
                                              if m["source"] == "STATUSTEXT" and m["received_at"] >= since][-20:]
                add_notification(state, 3, f"{action}: {result.get('result_name', 'ERROR')} — {result.get('error', '')}",
                                 time.monotonic(), source="APP_COMMAND")
        if action == "reboot":
            for result in results:
                if result["acknowledged"] and result.get("state_confirmed", True):
                    self._reboot_at[result["target"]] = time.monotonic()
                    with self.registry.lock:
                        state = self.registry.vehicles.get(result["target"])
                        if state is not None:
                            add_notification(state, 6, "reboot: ACCEPTED — Đã gửi lệnh khởi động lại autopilot PX4",
                                             time.monotonic(), source="APP_COMMAND")
                elif result.get("error", "").startswith("No final ACK"):
                    self._reboot_at[result["target"]] = time.monotonic()
        successful = sum(r["acknowledged"] and r.get("state_confirmed", True) for r in results)
        return {"status": "accepted" if successful == len(ids) else "partial" if successful else "failed", "results": results}

    def messages(self, ids=None, limit=50):
        if not 1 <= limit <= 100:
            raise ValueError("Message limit must be 1..100")
        with self.registry.lock:
            messages = [dict(m) for n, state in self.registry.vehicles.items()
                        if ids is None or n in ids for m in state.status_messages]
        return sorted(messages, key=lambda m: m["received_at"])[-limit:]

    def parameter(self, operation, system_id, name="", value=None):
        state = self.registry.snapshot().get(system_id)
        self.safety.connected(state, time.monotonic())
        now = time.monotonic()
        if operation == "set" and (state.armed is not False or state.landed != 1 or state.landed_at is None or now-state.landed_at > self.config.health_timeout):
            raise SafetyError("Parameter writes require disarmed, ON_GROUND drone")
        if operation == "set":
            old = self.parameters.request(system_id, state.component_id, "get", name).result(timeout=6)
            latest = self.registry.snapshot()[system_id]
            self.safety.connected(latest, time.monotonic())
            if latest.armed is not False or latest.landed != 1 or latest.landed_at is None or time.monotonic()-latest.landed_at > self.config.health_timeout:
                raise SafetyError("Drone state changed; parameter write cancelled")
            self.parameters.request(system_id, state.component_id, "set", name, value, old["type"]).result(timeout=6)
            verified = self.parameters.request(system_id, state.component_id, "get", name).result(timeout=6)
            expected = decode_parameter(encode_parameter(value, old["type"]), old["type"])
            matches = verified["value"] == expected if old["type"] != 9 else math.isclose(verified["value"], expected, rel_tol=1e-6, abs_tol=1e-7)
            if not matches:
                raise ValueError("Parameter changed during final readback verification")
            self.logger.write("parameter_verified", target=system_id, old=old, new=verified)
            return verified
        return self.parameters.request(system_id, state.component_id, operation, name).result(timeout=6)

    def disconnect(self):
        if self.coordinator:
            self.coordinator.stop("Disconnect/shutdown")
        if self.setpoints:
            self.setpoints.stop(reason="Disconnect/shutdown")
        self.stop_event.set()
        for thread in self.threads:
            thread.join(timeout=2)
            if thread.is_alive():
                raise RuntimeError("Background loop did not stop")
        self.threads = []
        if self.transport:
            self.commands.cancel_all()
            self.parameters.close()
            self.transport.close()
            self.logger.write("disconnected", endpoint=self.endpoint)
            with self.registry.lock:
                for state in self.registry.vehicles.values():
                    state.heartbeat_at = state.position_at = None
        self.transport = None
        self.logger.flush()

    def close(self):
        try:
            self.disconnect()
        finally:
            try:
                self.plots.close()
            finally:
                self.runner.close()
                self.logger.close()
