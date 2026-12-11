import math
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from support import ROOT, Vec3, wait_until, Packet
from multi_drone.algorithm_runtime import AlgorithmRunner
from multi_drone.app import App
from multi_drone.config import Config
from multi_drone.logger import replay
from multi_drone.models import Target
from multi_drone.safety import SafetyError


class AlgorithmTests(unittest.TestCase):
    def setUp(self):
        self.runner = AlgorithmRunner()
        self.addCleanup(self.runner.close)
        self.context = {"leader": {"position": [1, 2, -3]}, "followers": [{"id": 2, "offset": [-3, 0, 0]}]}

    def test_builtin_and_loaded_algorithm_agree(self):
        expected = self.runner.step(self.context, .2)
        self.runner.load(ROOT / "algorithms/python/offset_follow.py")
        self.assertEqual(self.runner.step(self.context, .2), expected)

    def test_wrong_member_ids_rejected(self):
        self.runner.load(ROOT / "tests/fixtures/bad_algorithm.py")
        with self.assertRaises(ValueError):
            self.runner.step(self.context, .2)

    def test_nan_output_rejected(self):
        self.runner.load(ROOT / "tests/fixtures/nan_algorithm.py")
        with self.assertRaises(ValueError):
            self.runner.step(self.context, .2)

    def test_hanging_algorithm_is_terminated(self):
        self.runner.load(ROOT / "tests/fixtures/hang_algorithm.py")
        start = time.monotonic()
        with self.assertRaises(TimeoutError):
            self.runner.step(self.context, .05)
        self.assertLess(time.monotonic()-start, 1)
        self.assertIsNone(self.runner.process)
        with self.assertRaises(RuntimeError):
            self.runner.step(self.context, .05)

    def test_m_file_is_not_silently_accepted(self):
        with self.assertRaises(ValueError):
            self.runner.load(ROOT / "README.md")

    def test_algorithm_supports_thrust_and_arrival_time(self):
        with tempfile.NamedTemporaryFile("w", suffix=".py", delete=False) as f:
            f.write('def step(context):\n    return {"2": {"position": [1, 0, -3], "thrust": 0.6, "arrival_time": 2.5, "yaw": 0.5}}\n')
            path = f.name
        try:
            self.runner.load(path)
            targets = self.runner.step(self.context, .2)
            self.assertEqual(targets[2].position, Vec3(1, 0, -3))
            self.assertEqual(targets[2].thrust, 0.6)
            self.assertEqual(targets[2].arrival_time, 2.5)
            self.assertEqual(targets[2].yaw, 0.5)
        finally:
            import os
            os.unlink(path)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.app = App(Config.default(), self.directory.name)
        self.addCleanup(self.app.close)
        self.app.connect("sim")
        self.app.wait_for_vehicles(3)
        wait_until(lambda: all(s.position is not None and s.landed is not None for s in self.app.registry.snapshot().values()))

    def airborne(self):
        with self.app.transport.lock:
            for drone in self.app.transport.drones.values():
                drone.armed, drone.landed = True, 2
                drone.position = Vec3(drone.position.x, drone.position.y, -3)
            self.app.transport.last_slow = -float("inf")
        wait_until(lambda: all(s.armed and s.landed == 2 and s.position.z == -3 for s in self.app.registry.snapshot().values()))

    def active(self):
        self.airborne()
        self.app.coordinator.start()
        self.assertEqual(self.app.coordinator.phase, "priming")
        wait_until(lambda: self.app.coordinator.phase == "active")

    def test_single_vehicle_commands_and_parameter_readback(self):
        self.assertEqual(self.app.parameter("get", 2, "MAV_SYS_ID")["value"], 2)
        self.assertEqual(self.app.parameter("set", 2, "MPC_XY_VEL_MAX", 4)["value"], 4.)
        self.assertEqual(self.app.command("arm", [2])["status"], "accepted")
        wait_until(lambda: self.app.registry.snapshot()[2].armed)
        with self.assertRaises(RuntimeError):
            self.app.parameter("set", 2, "MPC_XY_VEL_MAX", 5)
        self.assertEqual(self.app.command("takeoff", [2], 2)["status"], "accepted")
        wait_until(lambda: self.app.registry.snapshot()[2].landed == 2)
        self.assertEqual(self.app.command("disarm", [2])["status"], "failed")

    def test_position_mode_group_is_confirmed_without_arming(self):
        result = self.app.command("position", [2, 3])
        self.assertEqual(result["status"], "accepted")
        self.assertTrue(all(r["state_confirmed"] for r in result["results"]))
        states = self.app.registry.snapshot()
        self.assertEqual(states[2].mode, "POSCTL")
        self.assertEqual(states[3].mode, "POSCTL")
        self.assertFalse(states[2].armed)
        self.assertEqual(states[1].mode, "HOLD")

    def test_position_denial_has_recent_px4_text_without_other_drone_or_old_errors(self):
        self.app.telemetry.ingest(Packet(2, 1, "STATUSTEXT", {"severity": 3, "text": "old error"}), time.monotonic()-10)
        self.app.telemetry.ingest(Packet(1, 1, "STATUSTEXT", {"severity": 3, "text": "other drone"}), time.monotonic())
        self.app.transport.control("reject", 2, ["on"])
        result = self.app.command("position", [2, 3])
        self.assertEqual(result["status"], "partial")
        failure = next(r for r in result["results"] if r["target"] == 2)
        self.assertEqual(failure["result_name"], "DENIED")
        self.assertEqual([m["text"] for m in failure["recent_messages"]], ["Simulator: command rejected"])
        self.assertEqual(self.app.messages([2])[-1]["source"], "APP_COMMAND")
        self.assertEqual(self.app.registry.snapshot()[2].last_status, "Simulator: command rejected")

    def test_position_ack_without_new_mode_heartbeat_is_not_confirmed(self):
        original = self.app.transport.command

        def ack_only(system_id, component_id, command, params):
            if command == 176:
                self.app.transport.incoming.put(Packet(system_id, 1, "COMMAND_ACK", {"command": 176, "result": 0}))
            else:
                original(system_id, component_id, command, params)

        with patch.object(self.app.transport, "command", side_effect=ack_only):
            result = self.app.command("position", [2])
        self.assertEqual(result["status"], "failed")
        self.assertTrue(result["results"][0]["acknowledged"])
        self.assertFalse(result["results"][0]["state_confirmed"])

    def test_position_override_stops_formation_and_keeps_selected_mode(self):
        self.active()
        result = self.app.command("position", [2])
        self.assertEqual(result["status"], "accepted")
        self.assertEqual(self.app.coordinator.phase, "idle")
        self.assertEqual(self.app.registry.snapshot()[2].mode, "POSCTL")
        wait_until(lambda: self.app.registry.snapshot()[3].mode == "HOLD")

    def test_partial_group_command(self):
        self.app.transport.control("reject", 3, ["on"])
        result = self.app.command("arm", [2, 3])
        self.assertEqual(result["status"], "partial")
        self.assertEqual({r["target"]: r["acknowledged"] for r in result["results"]}, {2: True, 3: False})

    def test_formation_follow_then_fresh_heartbeat_stale_pose_stops_followers(self):
        self.active()
        self.app.transport.control("move", 1, [1., 0., -3.])
        wait_until(lambda: self.app.registry.snapshot()[2].position.x > -2.5)
        self.app.transport.control("freeze", 1, ["on"])
        wait_until(lambda: self.app.coordinator.phase == "idle", 2)
        self.assertIn("position", self.app.coordinator.reason)
        wait_until(lambda: all(self.app.registry.snapshot()[n].mode == "HOLD" for n in (2, 3)))
        self.assertEqual(self.app.registry.snapshot()[1].mode, "HOLD")
        self.assertLess(time.monotonic()-self.app.registry.snapshot()[1].heartbeat_at, 1.)

    def test_operator_takeover_not_overwritten(self):
        self.active()
        self.app.transport.control("reject", 2, ["off"])
        with self.app.transport.lock:
            self.app.transport.drones[2].mode = "LAND"
            self.app.transport.last_slow = -float("inf")
        wait_until(lambda: self.app.coordinator.phase == "idle")
        self.assertNotEqual(self.app.transport.drones[2].mode, "HOLD")

    def test_log_is_read_only_replay_and_contains_real_events(self):
        self.app.command("arm", [2])
        self.app.disconnect()
        events = list(replay(self.app.logger.path))
        self.assertTrue(any(e["kind"] == "command_ack" for e in events))
        self.assertTrue(any(e["kind"] == "telemetry" for e in events))
        self.assertTrue(all("utc" in e and "monotonic" in e for e in events))

    def test_leader_link_loss_stops_only_followers(self):
        self.active()
        self.app.transport.control("drop", 1, ["on"])
        wait_until(lambda: self.app.coordinator.phase == "idle", 2)
        wait_until(lambda: all(self.app.registry.snapshot()[n].mode == "HOLD" for n in (2, 3)))
        self.assertEqual(self.app.transport.drones[1].mode, "HOLD")

    def test_worker_hang_stops_formation_without_stopping_receive_loop(self):
        self.airborne()
        self.app.runner.load(ROOT / "tests/fixtures/hang_algorithm.py")
        self.app.coordinator.start()
        wait_until(lambda: self.app.coordinator.phase == "idle", 4)
        self.assertIn("deadline", self.app.coordinator.reason)
        wait_until(lambda: self.app.registry.snapshot()[2].mode == "HOLD")
        self.assertLess(time.monotonic()-self.app.registry.snapshot()[1].heartbeat_at, 1.)

    def test_disk_full_does_not_prevent_failsafe_or_kill_control_threads(self):
        self.active()
        with patch.object(self.app.logger, "_write_line", side_effect=OSError("disk full")):
            self.app.logger.write("force_failure")
            wait_until(lambda: self.app.logger.last_error is not None)
            self.app.transport.control("freeze", 1, ["on"])
            wait_until(lambda: self.app.coordinator.phase == "idle", 2)
            wait_until(lambda: all(self.app.registry.snapshot()[n].mode == "HOLD" for n in (2, 3)))
            self.assertTrue(all(thread.is_alive() for thread in self.app.threads))

    def test_disconnect_marks_last_state_unavailable(self):
        self.app.disconnect()
        self.assertIsNone(self.app.registry.snapshot()[1].heartbeat_at)
        self.assertIsNone(self.app.registry.snapshot()[1].position_at)

    def test_timed_setpoint_arrival_and_speed_limit(self):
        self.airborne()
        with self.assertRaisesRegex(SafetyError, "max_speed"):
            self.app.send_setpoints({1: Target(1, Vec3(2.0, 0.0, -3.0), arrival_time=0.2)})
        self.app.send_setpoints({1: Target(1, Vec3(2.0, 0.0, -3.0), arrival_time=2.0)})
        wait_until(lambda: self.app.setpoints.status([1])["active"]["1"]["phase"] == "active", 6)
        self.assertFalse(self.app.setpoints.status([1])["active"]["1"]["arrived"])
        result = self.app.setpoints.wait([1], timeout=8)
        self.assertTrue(result["active"]["1"]["arrived"])
        self.assertGreaterEqual(result["active"]["1"]["elapsed"], 2.0)
        wait_until(lambda: (self.app.registry.snapshot()[1].position - Vec3(2.0, 0.0, -3.0)).norm() < 0.15, 4)

    def test_fleet_setpoint_with_coordinates_arrival_time_and_thrust(self):
        self.airborne()
        self.app.send_fleet_setpoint(Vec3(2.0, 0.0, -3.0), arrival_time=2.0, thrust=0.55)
        result = self.app.setpoints.wait(timeout=10)
        self.assertEqual(set(result["active"]), {"1", "2", "3"})
        self.assertTrue(all(info["arrived"] and info["thrust"] == 0.55 for info in result["active"].values()))
        wait_until(lambda: (
            (self.app.registry.snapshot()[1].position - Vec3(2.0, 0.0, -3.0)).norm() < 0.2
            and (self.app.registry.snapshot()[2].position - Vec3(-1.0, -2.0, -3.0)).norm() < 0.2
            and (self.app.registry.snapshot()[3].position - Vec3(-1.0, 2.0, -3.0)).norm() < 0.2
        ), 4)
        states = self.app.registry.snapshot()
        for n in (1, 2, 3):
            self.assertEqual(states[n].mode, "OFFBOARD")
            self.assertEqual(states[n].value("vehicle.throttlePct"), 55)

    def test_thrust_only_setpoint_on_leader_and_followers(self):
        self.airborne()
        self.app.send_setpoints({1: Target(1, thrust=0.6), 2: Target(2, thrust=0.6), 3: Target(3, thrust=0.6)})
        result = self.app.setpoints.wait(timeout=8)
        self.assertEqual(set(result["active"]), {"1", "2", "3"})
        wait_until(lambda: all(self.app.registry.snapshot()[n].value("vehicle.throttlePct") == 60 for n in (1, 2, 3)), 4)

    def test_leader_timed_setpoint_while_formation_active(self):
        self.active()
        self.app.send_setpoints({1: Target(1, Vec3(2.0, 0.0, -3.0), arrival_time=2.0)})
        self.app.setpoints.wait([1], timeout=10)
        self.assertEqual(self.app.coordinator.phase, "active")
        wait_until(lambda: self.app.registry.snapshot()[2].position.x > -1.3, 4)

    def test_formation_arrival_time_setting(self):
        self.airborne()
        self.app.coordinator.set_arrival_time(2.0)
        self.app.coordinator.start()
        wait_until(lambda: self.app.coordinator.phase == "active", 6)
        self.assertEqual(self.app.coordinator.status()["arrival_time"], 2.0)
        self.app.transport.control("move", 1, [2.0, 0.0, -3.0])
        wait_until(lambda: self.app.registry.snapshot()[2].position.x > -1.3, 6)

    def test_operator_command_overrides_active_setpoint(self):
        self.airborne()
        self.app.send_setpoints({1: Target(1, Vec3(2.0, 0.0, -3.0), arrival_time=2.0)})
        wait_until(lambda: self.app.setpoints.status([1])["active"]["1"]["phase"] == "active", 6)
        res = self.app.command("position", [1])
        self.assertEqual(res["status"], "accepted")
        self.assertEqual(self.app.setpoints.status([1])["active"], {})
        self.assertEqual(self.app.registry.snapshot()[1].mode, "POSCTL")

    def test_pre_takeoff_calibration_and_biased_formation_flight(self):
        self.app.transport.control("bias", 2, [25.0, 10.0, -5.0, 1.0])
        self.app.transport.control("bias", 3, [-18.0, -7.0, 4.0, -0.5])
        wait_until(lambda: (
            abs(self.app.registry.snapshot()[2].yaw - math.radians(-25.0)) < 0.02
            and abs(self.app.registry.snapshot()[3].yaw - math.radians(18.0)) < 0.02
            and self.app.registry.snapshot()[2].position.z < -0.5
        ), 4)
        self.app.config.frame_confirmed = False
        report = self.app.calibrate(mode="manual", duration=0.7, d_init={2: Vec3(-3.0, -2.0, 0.0), 3: Vec3(-3.0, 2.0, 0.0)})
        self.assertTrue(report["frame_confirmed"])
        self.assertAlmostEqual(report["drones"]["2"]["yaw_offset_deg"], 25.0, places=2)
        self.assertAlmostEqual(report["drones"]["3"]["yaw_offset_deg"], -18.0, places=2)
        states = self.app.registry.snapshot()
        self.assertLess((self.app.safety.common_position(states[2]) - Vec3(-3.0, -2.0, 0.0)).norm(), 1e-4)
        self.assertLess((self.app.safety.common_position(states[3]) - Vec3(-3.0, 2.0, 0.0)).norm(), 1e-4)

        self.assertEqual(self.app.command("arm", [1, 2, 3])["status"], "accepted")
        self.assertEqual(self.app.command("takeoff", [1, 2, 3], 3.0)["status"], "accepted")
        wait_until(lambda: all(s.landed == 2 for s in self.app.registry.snapshot().values()), 6)

        self.app.coordinator.set_match_leader_yaw(True)
        self.app.coordinator.start()
        wait_until(lambda: self.app.coordinator.phase == "active", 6)

        self.app.transport.control("move", 1, [3.0, 2.0, -3.0])
        self.app.transport.control("yaw", 1, [40.0])
        wait_until(lambda: (
            (self.app.transport.drones[2].position - Vec3(0.0, 0.0, -3.0)).norm() < 0.25
            and (self.app.transport.drones[3].position - Vec3(0.0, 4.0, -3.0)).norm() < 0.25
            and abs(self.app.transport.drones[2].yaw - math.radians(40.0)) < 0.05
            and abs(self.app.transport.drones[3].yaw - math.radians(40.0)) < 0.05
        ), 8)

    def test_pre_takeoff_gps_calibration_and_direct_fleet_setpoint(self):
        self.app.transport.control("bias", 2, [30.0, 5.0, 8.0, 0.0])
        self.app.transport.control("bias", 3, [-20.0, -4.0, 2.0, 0.0])
        wait_until(lambda: (
            abs(self.app.registry.snapshot()[2].yaw - math.radians(-30.0)) < 0.02
            and abs(self.app.registry.snapshot()[3].yaw - math.radians(20.0)) < 0.02
        ), 4)
        report = self.app.calibrate(mode="gps", duration=0.6)
        self.assertAlmostEqual(report["drones"]["2"]["yaw_offset_deg"], 30.0, places=2)
        self.assertAlmostEqual(report["drones"]["3"]["yaw_offset_deg"], -20.0, places=2)
        self.assertLess((self.app.safety.common_position(self.app.registry.snapshot()[2]) - Vec3(-3.0, -2.0, 0.0)).norm(), 0.05)

        self.assertEqual(self.app.command("arm", [1, 2, 3])["status"], "accepted")
        self.assertEqual(self.app.command("takeoff", [1, 2, 3], 3.0)["status"], "accepted")
        wait_until(lambda: all(s.landed == 2 for s in self.app.registry.snapshot().values()), 6)
        self.app.send_fleet_setpoint(Vec3(2.0, 1.0, -3.0), arrival_time=1.5)
        self.app.setpoints.wait(timeout=8)
        wait_until(lambda: (
            (self.app.transport.drones[1].position - Vec3(2.0, 1.0, -3.0)).norm() < 0.2
            and (self.app.transport.drones[2].position - Vec3(-1.0, -1.0, -3.0)).norm() < 0.2
            and (self.app.transport.drones[3].position - Vec3(-1.0, 3.0, -3.0)).norm() < 0.2
        ), 4)

    def test_calibration_rejects_airborne_and_moving_yaw(self):
        timer = threading.Timer(0.15, lambda: self.app.transport.control("yaw", 2, [45.0]))
        timer.start()
        try:
            with self.assertRaisesRegex(SafetyError, "unstable"):
                self.app.calibrate(mode="offset", duration=0.6)
        finally:
            timer.cancel()

        self.airborne()
        with self.assertRaisesRegex(SafetyError, "ON_GROUND"):
            self.app.calibrate(mode="offset", duration=0.6)

    def test_disarmed_takeoff_switches_mode_then_arm_takes_off(self):
        with self.app.registry.lock:
            self.app.registry.vehicles[3].home_amsl = None
        res = self.app.command("takeoff", [3])
        self.assertEqual(res["status"], "accepted")
        self.assertTrue(res["results"][0]["state_confirmed"])
        self.assertTrue(res["results"][0]["mode_only"])
        state = self.app.registry.snapshot()[3]
        self.assertEqual(state.mode, "TAKEOFF")
        self.assertFalse(state.armed)

        self.assertEqual(self.app.command("arm", [3])["status"], "accepted")
        wait_until(lambda: self.app.registry.snapshot()[3].landed == 2, 6)

        res2 = self.app.command("takeoff", [3])
        self.assertEqual(res2["status"], "failed")
        self.assertIn("ON_GROUND", res2["results"][0]["error"])

    def test_offboard_takeoff_disarmed_no_gps_and_chain_goto(self):
        with self.app.registry.lock:
            self.app.registry.vehicles[3].home_amsl = None
        status = self.app.takeoff_offboard([3], height=1.0, arrival_time=2.5)
        self.assertEqual(status["active"]["3"]["mode"], "takeoff")
        self.assertEqual(status["active"]["3"]["phase"], "priming")
        result = self.app.setpoints.wait([3], timeout=10)
        self.assertTrue(result["active"]["3"]["arrived"])
        self.assertGreaterEqual(result["active"]["3"]["elapsed"], 2.5)
        state = self.app.registry.snapshot()[3]
        self.assertTrue(state.armed)
        self.assertEqual(state.mode, "OFFBOARD")
        self.assertEqual(state.landed, 2)
        self.assertAlmostEqual(state.position.z, -1.0, delta=0.15)

        # Seamless transition from Offboard hover takeoff to Offboard goto and then land.
        self.app.send_setpoints({3: Target(3, Vec3(-2.0, 2.0, -1.5), arrival_time=2.0)})
        self.app.setpoints.wait([3], timeout=8)
        wait_until(lambda: (self.app.registry.snapshot()[3].position - Vec3(-2.0, 2.0, -1.5)).norm() < 0.2, 4)
        self.assertEqual(self.app.command("land", [3])["status"], "accepted")
        wait_until(lambda: self.app.registry.snapshot()[3].landed == 1, 6)

    def test_offboard_takeoff_single_drone_local_frame_without_origin(self):
        self.app.config.frame_confirmed = False
        self.app.config.drone(3).origin = None
        with self.app.transport.lock:
            self.app.transport.drones[3].position = Vec3(0.5, -1.0, -0.8)
        wait_until(lambda: abs(self.app.registry.snapshot()[3].position.z - (-0.8)) < 0.05, 4)

        with self.assertRaisesRegex(SafetyError, "frame_confirmed"):
            self.app.takeoff_offboard([1, 3], height=1.0)

        status = self.app.takeoff_offboard([3], height=1.0, arrival_time=2.5)
        self.assertTrue(status["active"]["3"]["local_frame"])
        result = self.app.setpoints.wait([3], timeout=10)
        self.assertTrue(result["active"]["3"]["arrived"])
        self.assertTrue(result["active"]["3"]["local_frame"])
        state = self.app.registry.snapshot()[3]
        self.assertEqual(state.mode, "OFFBOARD")
        self.assertAlmostEqual(state.position.z, -1.8, delta=0.15)

    def test_offboard_takeoff_already_armed_and_rejections(self):
        with self.assertRaises(ValueError):
            self.app.takeoff_offboard([3], height=0.1)
        with self.assertRaises(ValueError):
            self.app.takeoff_offboard([3], height=50.0)
        with self.assertRaisesRegex(SafetyError, "max_speed"):
            self.app.takeoff_offboard([3], height=1.5, arrival_time=0.2)

        self.assertEqual(self.app.command("arm", [3])["status"], "accepted")
        wait_until(lambda: self.app.registry.snapshot()[3].armed)
        self.app.takeoff_offboard([3], height=1.0, arrival_time=2.5)
        result = self.app.setpoints.wait([3], timeout=10)
        self.assertTrue(result["active"]["3"]["arrived"])
        self.assertEqual(self.app.registry.snapshot()[3].landed, 2)

        self.app.setpoints.stop([3])
        wait_until(lambda: self.app.registry.snapshot()[3].mode == "HOLD")
        with self.assertRaisesRegex(SafetyError, "ON_GROUND"):
            self.app.takeoff_offboard([3], height=1.0)

    def test_emergency_kill_disarms_airborne_and_stops_offboard(self):
        self.airborne()
        self.app.send_setpoints({3: Target(3, Vec3(-2.0, 2.0, -3.0), arrival_time=2.0)})
        wait_until(lambda: self.app.setpoints.status([3])["active"]["3"]["phase"] == "active", 6)

        self.assertEqual(self.app.command("disarm", [3])["status"], "failed")

        # Verify kill supersedes a stalled pending command 400.
        with patch.object(self.app.transport, "command"):
            pending = self.app.commands.send(3, 1, 400, [1.0], "arm")
        self.assertFalse(pending.done())
        res = self.app.command("kill", [3])
        self.assertEqual(res["status"], "accepted")
        self.assertTrue(res["results"][0]["state_confirmed"])
        self.assertEqual(self.app.setpoints.status([3])["active"], {})
        self.assertFalse(self.app.registry.snapshot()[3].armed)
        with self.assertRaisesRegex(RuntimeError, "superseded"):
            pending.result()

    def test_subset_manual_calibration_and_two_drone_offboard_takeoff(self):
        cfg2 = Config.load(ROOT / "config/px4_2drones.json")
        self.assertEqual([d.system_id for d in cfg2.drones], [1, 3])
        self.assertEqual(cfg2.leader_id, 1)

        self.app.config.frame_confirmed = False
        for d in self.app.config.drones:
            d.origin = None
        report = self.app.calibrate(mode="manual", duration=0.6, d_init={3: Vec3(0.0, 2.0, 0.0)})
        self.assertTrue(report["frame_confirmed"])
        self.assertEqual(set(report["drones"]), {"1", "3"})
        self.assertIsNotNone(self.app.config.drone(1).origin)
        self.assertIsNotNone(self.app.config.drone(3).origin)
        self.assertIsNone(self.app.config.drone(2).origin)

        with self.assertRaisesRegex(SafetyError, "origin"):
            self.app.takeoff_offboard([1, 2, 3], height=0.8)

        self.app.takeoff_offboard([1, 3], height=0.8, arrival_time=2.5)
        result = self.app.setpoints.wait([1, 3], timeout=10)
        self.assertEqual(set(result["active"]), {"1", "3"})
        self.assertTrue(all(info["arrived"] for info in result["active"].values()))
        states = self.app.registry.snapshot()
        self.assertAlmostEqual(states[1].position.z, -0.8, delta=0.15)
        self.assertAlmostEqual(states[3].position.z, -0.8, delta=0.15)

    def test_body_frame_calibration_and_yaw_rotating_formation(self):
        with self.app.transport.lock:
            self.app.transport.drones[1].position = Vec3(0.0, 0.0, 0.0)
            self.app.transport.drones[1].yaw = math.radians(90.0)
            self.app.transport.drones[3].position = Vec3(2.0, 0.0, 0.0)
            self.app.transport.drones[3].yaw = math.radians(-35.0)
            self.app.transport.drones[3].frame_origin = Vec3(5.0, -4.0, 0.5)
        wait_until(lambda: (
            abs(self.app.registry.snapshot()[1].yaw - math.radians(90.0)) < 0.02
            and (self.app.registry.snapshot()[3].position - Vec3(-3.0, 4.0, -0.5)).norm() < 0.05
        ), 4)

        self.app.config.frame_confirmed = False
        for d in self.app.config.drones:
            d.origin = None
        report = self.app.calibrate(mode="body", duration=0.6, d_init={3: Vec3(0.0, 2.0, 0.0)})
        self.assertTrue(report["frame_confirmed"])
        self.assertFalse(report["align_yaw"])
        self.assertAlmostEqual(report["drones"]["3"]["yaw_offset_deg"], 0.0, places=6)
        self.assertLess((Vec3(*report["drones"]["3"]["origin"]) - Vec3(5.0, -4.0, 0.5)).norm(), 1e-3)
        self.assertLess(report["drones"]["3"]["verification_error_m"], 1e-3)

        self.app.coordinator.configure(1, [3])
        self.app.config.drone(3).offset = Vec3(0.0, 2.0, 0.0)
        self.app.coordinator.set_offset_frame("body")

        self.app.takeoff_offboard([1, 3], height=1.0, arrival_time=2.5)
        self.app.setpoints.wait([1, 3], timeout=10)
        self.app.coordinator.start()
        wait_until(lambda: self.app.coordinator.phase == "active", 6)

        # Move Leader 1 forward (+1 m East when yaw=90 deg) and up (+0.5 m FLU -> z=-1.5); Follower 3 stays 2 m LEFT -> (2, 1, -1.5).
        self.app.move_relative([1], Vec3(1.0, 0.0, 0.5), arrival_time=1.5)
        self.app.setpoints.wait([1], timeout=8)
        wait_until(lambda: (
            (self.app.transport.drones[1].position - Vec3(0.0, 1.0, -1.5)).norm() < 0.2
            and (self.app.transport.drones[3].position - Vec3(2.0, 1.0, -1.5)).norm() < 0.25
        ), 6)

        # Rotate Leader 1 yaw to 180 deg (South) -> Leader LEFT becomes East -> Follower 3 moves to (0, 3, -1.5).
        self.app.transport.control("yaw", 1, [180.0])
        wait_until(lambda: (self.app.transport.drones[3].position - Vec3(0.0, 3.0, -1.5)).norm() < 0.25, 8)

    def test_body_frame_calibration_with_parallel_compass_bias(self):
        right_2m_at_60deg = Vec3(-math.sqrt(3.0), 1.0, 0.0)
        with self.app.transport.lock:
            self.app.transport.drones[1].position = Vec3(0.0, 0.0, 0.0)
            self.app.transport.drones[1].yaw = math.radians(60.0)
            self.app.transport.drones[3].position = right_2m_at_60deg
            self.app.transport.drones[3].yaw = math.radians(60.0)
            self.app.transport.drones[3].frame_origin = Vec3(4.0, -3.0, 0.0)
            self.app.transport.drones[3].frame_yaw_bias = math.radians(25.0)
        wait_until(lambda: (
            abs(self.app.registry.snapshot()[1].yaw - math.radians(60.0)) < 0.02
            and abs(self.app.registry.snapshot()[3].yaw - math.radians(35.0)) < 0.02
        ), 4)

        self.app.config.frame_confirmed = False
        report = self.app.calibrate(mode="body", duration=0.6, d_init={3: Vec3(0.0, -2.0, 0.0)}, align_yaw=True)
        self.assertTrue(report["frame_confirmed"])
        self.assertTrue(report["align_yaw"])
        self.assertAlmostEqual(report["drones"]["3"]["yaw_offset_deg"], 25.0, places=2)
        state3 = self.app.registry.snapshot()[3]
        self.assertLess((self.app.safety.common_position(state3) - right_2m_at_60deg).norm(), 1e-4)

    def test_leader_spin_and_follower_circular_orbit_body_frame(self):
        self.app.config.min_separation = 0.6
        with self.app.transport.lock:
            self.app.transport.drones[1].position = Vec3(0.0, 0.0, 0.0)
            self.app.transport.drones[1].yaw = 0.0
            self.app.transport.drones[3].position = Vec3(0.0, 1.0, 0.0)
            self.app.transport.drones[3].yaw = 0.0
        wait_until(lambda: abs(self.app.registry.snapshot()[3].position.y - 1.0) < 0.05, 4)

        self.app.coordinator.configure(1, [3])
        self.app.config.drone(3).offset = Vec3(0.0, -1.0, 0.0)  # 1 m RIGHT in FLU
        self.app.coordinator.set_offset_frame("body")
        self.app.coordinator.set_match_leader_yaw(True)

        self.app.takeoff_offboard([1, 3], height=0.8, arrival_time=2.0)
        self.app.setpoints.wait([1, 3], timeout=10)
        self.app.coordinator.start()
        wait_until(lambda: self.app.coordinator.phase == "active", 6)

        with self.assertRaisesRegex(SafetyError, "deg/s"):
            self.app.spin([1], 360.0, arrival_time=1.0)

        status = self.app.spin([1], 360.0, arrival_time=6.0)
        self.assertEqual(status["active"]["1"]["mode"], "spin")

        # Observe Follower 3 passing opposite side (y < -0.5) while keeping ~1.0 m radius around Leader 1.
        radii = []
        deadline = time.monotonic() + 10.0
        saw_opposite = False
        while time.monotonic() < deadline:
            states = self.app.registry.snapshot()
            p1, p3 = states[1].position, states[3].position
            r = math.hypot(p3.x - p1.x, p3.y - p1.y)
            radii.append(r)
            if p3.y < -0.5:
                saw_opposite = True
            sp_status = self.app.setpoints.status([1])
            if sp_status["active"]["1"]["arrived"]:
                break
            time.sleep(0.05)

        self.assertTrue(saw_opposite)
        self.assertTrue(all(0.7 <= r <= 1.3 for r in radii), f"Orbit radii drifted: min={min(radii):.2f}, max={max(radii):.2f}")
        result = self.app.setpoints.wait([1], timeout=5)
        self.assertTrue(result["active"]["1"]["arrived"])
        wait_until(lambda: (
            (self.app.transport.drones[1].position - Vec3(0.0, 0.0, -0.8)).norm() < 0.15
            and (self.app.transport.drones[3].position - Vec3(0.0, 1.0, -0.8)).norm() < 0.2
        ), 4)

    def test_csv_curved_path_on_leader_with_follower_formation_and_multidrone_csv(self):
        from pathlib import Path

        self.airborne()
        self.app.coordinator.configure(1, [3])
        self.app.config.drone(3).offset = Vec3(0.0, -2.0, 0.0)
        self.app.coordinator.set_offset_frame("body")
        self.app.coordinator.start()
        wait_until(lambda: self.app.coordinator.phase == "active", 6)

        with tempfile.TemporaryDirectory() as tmp:
            circle_csv = Path(tmp) / "circle.csv"
            lines = ["t,f,l,u"]
            for i in range(9):
                t = 2.4 * i / 8.0
                theta = 2.0 * math.pi * i / 8.0
                lines.append(f"{t:.3f},{0.5 * (1.0 - math.cos(theta)):.4f},{0.5 * math.sin(theta):.4f},0.0")
            circle_csv.write_text("\n".join(lines) + "\n", encoding="utf-8")

            status = self.app.follow_path([1], circle_csv)
            self.assertEqual(status["active"]["1"]["mode"], "path")
            self.assertEqual(self.app.coordinator.phase, "active")

            # Wait mid-circle around x > 0.7 before returning to 0.0
            wait_until(lambda: self.app.transport.drones[1].position.x > 0.65, 5)
            self.app.setpoints.wait([1], timeout=8)
            wait_until(lambda: (
                (self.app.transport.drones[1].position - Vec3(0.0, 0.0, -3.0)).norm() < 0.2
                and (self.app.transport.drones[3].position - Vec3(0.0, 2.0, -3.0)).norm() < 0.25
            ), 5)

            # Stop formation and test multi-drone CSV + collision rejection
            self.app.coordinator.stop()
            multi_csv = Path(tmp) / "multi.csv"
            multi_csv.write_text(
                "drone_id,t,x,y,z\n"
                "1,0,0,0,-3\n1,1.5,1,0,-3\n"
                "3,0,0,2,-3\n3,1.5,0,3,-3\n",
                encoding="utf-8",
            )
            self.app.follow_path([1, 3], multi_csv)
            self.app.setpoints.wait([1, 3], timeout=8)
            wait_until(lambda: (
                (self.app.transport.drones[1].position - Vec3(1.0, 0.0, -3.0)).norm() < 0.2
                and (self.app.transport.drones[3].position - Vec3(0.0, 3.0, -3.0)).norm() < 0.2
            ), 5)

            collide_csv = Path(tmp) / "collide.csv"
            collide_csv.write_text(
                "drone_id,t,x,y,z\n"
                "1,0,1,0,-3\n1,2,0.5,1.5,-3\n"
                "3,0,0,3,-3\n3,2,0.5,1.5,-3\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(SafetyError, "Separation"):
                self.app.follow_path([1, 3], collide_csv)
