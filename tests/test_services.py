import time
import unittest

from support import FakeTransport, MemoryLog, Packet, Vec3, ready_state
from multi_drone.commands import CommandService
from multi_drone.config import Config
from multi_drone.frames import (
    FrameTransform,
    circular_mean,
    flu_to_frd,
    flu_to_ned,
    gps_relative_ned,
    parse_flu_spec,
    rotate_z,
    wrap_angle,
)
from multi_drone.models import Target
from multi_drone.parameters import ParameterService, encode_parameter, decode_parameter
from multi_drone.safety import Safety, SafetyError


class CommandTests(unittest.TestCase):
    def setUp(self):
        self.transport = FakeTransport()
        self.service = CommandService(self.transport, MemoryLog())

    def ack(self, **updates):
        self.service.handle(Packet(2, 1, "COMMAND_ACK", {"command": 400, "result": 0, **updates}))

    def test_ack_is_targeted_and_in_progress_is_not_complete(self):
        future = self.service.send(2, 1, 400, [1.], "arm")
        self.ack(target_system=99)
        self.assertFalse(future.done())
        self.service.handle(Packet(3, 1, "COMMAND_ACK", {"command": 400, "result": 0}))
        self.assertFalse(future.done())
        self.ack(result=5, progress=30)
        self.assertFalse(future.done())
        self.ack()
        self.assertTrue(future.result()["acknowledged"])

    def test_duplicate_command_not_sent_twice(self):
        self.service.send(2, 1, 400, [1.])
        with self.assertRaises(RuntimeError):
            self.service.send(2, 1, 400, [1.])
        self.assertEqual(len(self.transport.sent), 1)

    def test_timeout_is_unknown_and_no_blind_retry(self):
        future = self.service.send(2, 1, 400, [1.])
        self.service.tick(time.monotonic()+10)
        with self.assertRaises(TimeoutError):
            future.result()
        self.assertEqual(len(self.transport.sent), 1)

    def test_denial_does_not_become_success(self):
        future = self.service.send(2, 1, 400, [1.])
        self.ack(result=2)
        self.assertFalse(future.result()["acknowledged"])

    def test_temporary_rejection_has_readable_reason(self):
        future = self.service.send(2, 1, 400, [1.], "arm")
        self.ack(result=1)
        self.assertEqual(future.result()["result_name"], "TEMPORARILY_REJECTED")
        self.assertIn("tạm thời", future.result()["error"])


class ParameterTests(unittest.TestCase):
    def setUp(self):
        self.service = ParameterService(FakeTransport(), MemoryLog())

    def packet(self, value=7, param_type=6, **updates):
        return Packet(2, 1, "PARAM_VALUE", {"param_id": "COUNT", "param_value": encode_parameter(value, param_type),
            "param_type": param_type, "param_index": 0, "param_count": 1, **updates})

    def test_bytewise_int32_including_negative(self):
        for value in (0, 7, -1, -100, 2147483647):
            self.assertEqual(decode_parameter(encode_parameter(value, 6), 6), value)

    def test_invalid_fractional_or_nonfinite(self):
        with self.assertRaises(ValueError):
            encode_parameter(1.5, 6)
        with self.assertRaises(ValueError):
            encode_parameter(float("nan"), 9)

    def test_write_mismatch_is_failure(self):
        future = self.service.request(2, 1, "set", "COUNT", 1000000000, 6)
        self.service.handle(self.packet(1000000001))
        with self.assertRaises(ValueError):
            future.result()

    def test_parameter_isolation_and_id_nul(self):
        future = self.service.request(2, 1, "get", "COUNT")
        self.service.handle(Packet(3, 1, "PARAM_VALUE", self.packet().data))
        self.assertFalse(future.done())
        self.service.handle(self.packet(param_id=b"COUNT\0"))
        self.assertEqual(future.result()["value"], 7)

    def test_missing_list_item_does_not_report_complete(self):
        future = self.service.request(2, 1, "list")
        self.service.handle(self.packet(param_count=2))
        self.assertFalse(future.done())
        self.service.tick(time.monotonic()+10)
        with self.assertRaises(TimeoutError):
            future.result()

    def test_list_completes_after_all_indices(self):
        future = self.service.request(2, 1, "list")
        self.service.handle(self.packet(param_count=2))
        self.service.handle(self.packet(param_id="OTHER", param_count=2, param_index=1))
        self.assertEqual(set(future.result()), {"COUNT", "OTHER"})

    def test_parameter_name_cannot_collide_with_list_request_key(self):
        future = self.service.request(2, 1, "list")
        self.service.handle(self.packet(param_id="*", param_count=2))
        self.assertFalse(future.done())
        self.service.handle(self.packet(param_id="OTHER", param_count=2, param_index=1))
        self.assertEqual(set(future.result()), {"*", "OTHER"})


    def test_unsolicited_parameter_flood_does_not_allocate_cache(self):
        for i in range(1000):
            self.service.handle(self.packet(param_id=f"P{i}"))
        self.assertEqual(self.service.cache, {})

    def test_requested_cache_is_bounded_across_names_and_vehicles(self):
        self.service = ParameterService(FakeTransport(), MemoryLog(), max_parameters=2, max_vehicles=2)
        for vehicle in range(1, 5):
            for i in range(4):
                name = f"P{i}"
                future = self.service.request(vehicle, 1, "get", name)
                self.service.handle(Packet(vehicle, 1, "PARAM_VALUE", self.packet(param_id=name).data))
                self.assertEqual(future.result()["value"], 7)
        self.assertEqual(len(self.service.cache), 2)
        self.assertTrue(all(len(values) == 2 for values in self.service.cache.values()))

    def test_inconsistent_list_metadata_fails_and_releases_state(self):
        for update in ({"param_count": 65535}, {"param_index": 2},
                       {"param_id": "OTHER"}, {"param_index": 1}, {"param_count": 1}):
            with self.subTest(update=update):
                future = self.service.request(2, 1, "list")
                self.service.handle(self.packet(param_count=2))
                self.service.handle(self.packet(**{"param_count": 2, **update}))
                with self.assertRaises(ValueError):
                    future.result(timeout=.1)
                self.assertEqual(self.service.lists, {})

    def test_new_list_excludes_stale_cache_and_allows_duplicates(self):
        self.service.request(2, 1, "get", "STALE")
        self.service.handle(self.packet(param_id="STALE"))
        future = self.service.request(2, 1, "list")
        self.service.handle(self.packet(param_count=2))
        self.service.handle(self.packet(param_count=2))
        self.assertFalse(future.done())
        self.service.handle(self.packet(param_id="OTHER", param_count=2, param_index=1))
        self.assertEqual(set(future.result()), {"COUNT", "OTHER"})
        self.assertEqual(self.service.lists, {})

    def test_list_timeout_cleans_up_and_late_responses_are_ignored(self):
        future = self.service.request(2, 1, "list")
        self.service.tick(time.monotonic()+10)
        self.assertIsInstance(future.exception(), TimeoutError)
        self.service.handle(self.packet())
        self.assertEqual(self.service.lists, {})
        self.assertEqual(self.service.cache, {})


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.config = Config.default()
        self.safety = Safety(self.config)
        self.now = time.monotonic()
        self.states = {1: ready_state(1, Vec3(0, 0, -3), self.now),
                       2: ready_state(2, Vec3(-3, -2, -3), self.now), 3: ready_state(3, Vec3(-3, 2, -3), self.now)}

    def test_reject_duplicate_identity(self):
        self.config.drones[1].system_id = 1
        with self.assertRaises(ValueError):
            self.config.__post_init__()

    def test_reject_unknown_common_frame(self):
        self.config.frame_confirmed = False
        with self.assertRaises(SafetyError):
            self.safety.fleet(self.states, [1, 2, 3], self.now)

    def test_origin_translation(self):
        self.config.drones[1].origin = Vec3(10, 0, 0)
        self.assertEqual(self.safety.common_position(self.states[2]), Vec3(7, -2, -3))

    def test_stale_position_even_when_heartbeat_alive(self):
        self.states[1].position_at -= 2
        with self.assertRaisesRegex(SafetyError, "position"):
            self.safety.fleet(self.states, [1, 2, 3], self.now)

    def test_unknown_or_low_battery(self):
        for value in (None, 5):
            self.states[1].set_fact("battery.percentRemaining", value, self.now)
            with self.assertRaises(SafetyError):
                self.safety.fleet(self.states, [1, 2, 3], self.now)

    def test_airborne_required(self):
        self.states[2].landed = 1
        with self.assertRaises(SafetyError):
            self.safety.fleet(self.states, [1, 2, 3], self.now)

    def test_takeoff_hover_counts_as_airborne_only_above_min_altitude(self):
        self.states[1].landed = 3
        self.states[1].position = Vec3(0, 0, -0.9)
        self.safety.fleet(self.states, [1, 2, 3], self.now)

        self.states[1].position = Vec3(0, 0, -0.2)
        with self.assertRaisesRegex(SafetyError, "airborne"):
            self.safety.fleet(self.states, [1, 2, 3], self.now)

        self.states[1].position = Vec3(0, 0, -0.9)
        self.states[1].armed = False
        with self.assertRaises(SafetyError):
            self.safety.fleet(self.states, [1, 2, 3], self.now)

    def test_colliding_targets_rejected(self):
        targets = {2: Target(2, Vec3(-3, 0, -3)), 3: Target(3, Vec3(-3, 0, -3))}
        with self.assertRaisesRegex(SafetyError, "Separation"):
            self.safety.targets(targets, self.states, 1, .05)

    def test_velocity_and_altitude_limits(self):
        with self.assertRaises(SafetyError):
            self.safety.targets({2: Target(2, velocity=Vec3(100, 0, 0))}, self.states, 1, .05)
        with self.assertRaises(SafetyError):
            self.safety.targets({2: Target(2, Vec3(-3, -2, 1))}, self.states, 1, .05)

    def test_nonfinite_vector(self):
        with self.assertRaises(ValueError):
            Vec3(float("nan"), 0, 0)

    def test_target_validation_thrust_and_arrival_time(self):
        t = Target(1, Vec3(1, 2, -3), thrust=0.6, arrival_time=2.5)
        self.assertEqual((t.thrust, t.arrival_time), (0.6, 2.5))
        t_only = Target(1, thrust=0.5)
        self.assertEqual(t_only.thrust, 0.5)
        for bad_kwargs in (
            {},
            {"velocity": Vec3(1, 0, 0), "thrust": 0.5},
            {"position": Vec3(0, 0, -3), "thrust": -0.1},
            {"position": Vec3(0, 0, -3), "thrust": 1.1},
            {"position": Vec3(0, 0, -3), "thrust": True},
            {"position": Vec3(0, 0, -3), "arrival_time": 0.0},
            {"position": Vec3(0, 0, -3), "arrival_time": -1.0},
            {"position": Vec3(0, 0, -3), "arrival_time": float("nan")},
            {"thrust": 0.5, "arrival_time": 2.0},
        ):
            with self.subTest(bad_kwargs=bad_kwargs):
                with self.assertRaises(ValueError):
                    Target(1, **bad_kwargs)

    def test_safety_targets_with_feedforward_and_thrust_only(self):
        self.safety.targets({1: Target(1, Vec3(0.5, 0, -3), velocity=Vec3(1.0, 0, 0), thrust=0.55)}, self.states, 1, .05)
        self.safety.targets({1: Target(1, thrust=0.55), 2: Target(2, thrust=0.55)}, self.states, 1, .05)
        with self.assertRaisesRegex(SafetyError, "Feedforward"):
            self.safety.targets({1: Target(1, Vec3(0.5, 0, -3), velocity=Vec3(10, 0, 0))}, self.states, 1, .05)

    def test_frame_transform_pdf_equations_and_helpers(self):
        import math
        self.assertAlmostEqual(wrap_angle(math.radians(190)), math.radians(-170), places=6)
        mean = circular_mean([math.radians(175), math.radians(-175)])
        self.assertAlmostEqual(abs(mean), math.pi, places=6)

        p_l0 = Vec3(1.0, 2.0, 0.0)
        d_init = Vec3(-3.0, -2.0, 0.0)
        p_f0 = Vec3(4.0, -1.0, 0.5)
        delta_psi = math.radians(30.0)
        tf = FrameTransform.from_calibration(p_l0, p_f0, d_init, delta_psi)

        # Eq. (2) at t=0 gives p_L(0) + d_init.
        p_f_in_l = tf.to_common_position(p_f0)
        self.assertLess((p_f_in_l - (p_l0 + d_init)).norm(), 1e-9)

        # Round-trip Eq. (12)-(14) between {L} and {F}.
        p_common = Vec3(5.0, -3.0, -4.0)
        p_local = tf.to_local_position(p_common)
        self.assertLess((tf.to_common_position(p_local) - p_common).norm(), 1e-9)
        vel_common = Vec3(1.2, -0.8, 0.3)
        self.assertLess((tf.to_common_velocity(tf.to_local_velocity(vel_common)) - vel_common).norm(), 1e-9)
        self.assertAlmostEqual(tf.to_common_yaw(tf.to_local_yaw(0.75)), 0.75, places=9)

        # Safety.common_position/velocity/yaw with origin + yaw_offset.
        self.config.drones[1].origin = tf.translation
        self.config.drones[1].yaw_offset = delta_psi
        self.states[2].position = p_f0
        self.states[2].velocity = tf.to_local_velocity(vel_common)
        self.states[2].yaw = tf.to_local_yaw(0.75)
        self.assertLess((self.safety.common_position(self.states[2]) - (p_l0 + d_init)).norm(), 1e-9)
        self.assertLess((self.safety.common_velocity(self.states[2]) - vel_common).norm(), 1e-9)
        self.assertAlmostEqual(self.safety.common_yaw(self.states[2]), 0.75, places=9)

        # GPS relative NED consistency.
        rel = gps_relative_ned({"lat": 10.7765, "lon": 106.7000, "alt": 10.0},
                               {"lat": 10.7765 + math.degrees(-3.0 / 6378137.0),
                                "lon": 106.7000 + math.degrees(-2.0 / (6378137.0 * math.cos(math.radians(10.7765)))),
                                "alt": 11.5})
        self.assertLess((rel - Vec3(-3.0, -2.0, -1.5)).norm(), 1e-3)

    def test_body_frame_flu_pdf_examples_and_parser(self):
        import math
        # FLU_to_NED.pdf Section 3.3 cardinal checks: d_L = R * [x_d, -y_d, -z_d]^T
        d_flu = Vec3(2.0, 1.0, 0.5)
        self.assertEqual(flu_to_frd(d_flu), Vec3(2.0, -1.0, -0.5))
        self.assertLess((flu_to_ned(d_flu, 0.0) - Vec3(2.0, -1.0, -0.5)).norm(), 1e-9)
        self.assertLess((flu_to_ned(d_flu, math.pi / 2) - Vec3(1.0, 2.0, -0.5)).norm(), 1e-9)
        self.assertLess((flu_to_ned(d_flu, math.pi) - Vec3(-2.0, 1.0, -0.5)).norm(), 1e-9)
        self.assertLess((flu_to_ned(d_flu, -math.pi / 2) - Vec3(-1.0, -2.0, -0.5)).norm(), 1e-9)

        # FLU_to_NED.pdf Section 5.1 exact calibration example (pp. 9-10)
        d_init_ned = flu_to_ned(Vec3(0.0, 2.0, 1.0), math.pi / 2)
        self.assertLess((d_init_ned - Vec3(2.0, 0.0, -1.0)).norm(), 1e-9)
        tf_cal = FrameTransform.from_calibration(Vec3(10.0, 5.0, -3.0), Vec3(0.5, -0.3, 0.1), d_init_ned, 0.0)
        self.assertLess((tf_cal.translation - Vec3(11.5, 5.3, -4.1)).norm(), 1e-9)

        # FLU_to_NED.pdf Section 5.2 exact flight setpoint example (pp. 10-11)
        p_l = Vec3(10.0, 5.0, -3.0)
        d_l = flu_to_ned(Vec3(2.0, 1.0, 1.0), math.pi / 2)
        self.assertLess((d_l - Vec3(1.0, 2.0, -1.0)).norm(), 1e-9)
        p_f_des_common = p_l + d_l
        self.assertLess((p_f_des_common - Vec3(11.0, 7.0, -4.0)).norm(), 1e-9)
        tf_fly = FrameTransform(translation=Vec3(10.6, 4.7, -2.8), yaw_offset=0.0)
        self.assertLess((tf_fly.to_local_position(p_f_des_common) - Vec3(0.4, 2.3, -1.2)).norm(), 1e-9)

        # FLU parser checks
        self.assertEqual(parse_flu_spec("0,2,1"), Vec3(0.0, 2.0, 1.0))
        self.assertEqual(parse_flu_spec("left:2"), Vec3(0.0, 2.0, 0.0))
        self.assertEqual(parse_flu_spec("left:2:1"), Vec3(0.0, 2.0, 1.0))
        self.assertEqual(parse_flu_spec("right:2"), Vec3(0.0, -2.0, 0.0))
        self.assertEqual(parse_flu_spec("front:1.5"), Vec3(1.5, 0.0, 0.0))
        self.assertEqual(parse_flu_spec("back:2:-0.5"), Vec3(-2.0, 0.0, -0.5))
        self.assertEqual(parse_flu_spec("up:1.5"), Vec3(0.0, 0.0, 1.5))
        self.assertEqual(parse_flu_spec("down:1.5"), Vec3(0.0, 0.0, -1.5))
        for bad in ("left:0", "left:-2", "north:2", "up:1:2", "left:1:2:3", "1,2"):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    parse_flu_spec(bad)
