import importlib.util
import socket
import unittest

from support import Registry, Telemetry


@unittest.skipUnless(importlib.util.find_spec("pymavlink"), "Install .[mavlink] to test real MAVLink wire")
class WireTests(unittest.TestCase):
    def test_udp_v2_multiple_sysids_and_explicit_setpoint_target(self):
        from pymavlink.dialects.v20 import common
        from multi_drone.connection import MavlinkTransport
        from multi_drone.models import Target, Vec3
        reserve = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        reserve.bind(("127.0.0.1", 0))
        port = reserve.getsockname()[1]
        reserve.close()
        transport = MavlinkTransport(f"udpin:127.0.0.1:{port}")
        self.addCleanup(transport.close)
        peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        peer.bind(("127.0.0.1", 0))
        peer.settimeout(2)
        self.addCleanup(peer.close)

        class Writer:
            def write(self, data):
                peer.sendto(data, ("127.0.0.1", port))

        sender = common.MAVLink(Writer(), srcSystem=1, srcComponent=1)
        registry, telemetry = Registry(), None
        telemetry = Telemetry(registry)
        for n in (1, 2):
            sender.srcSystem = n
            sender.heartbeat_send(2, 12, 129, 4 << 16 | 3 << 24, 4)
            packet = transport.receive(1)
            self.assertIsNotNone(packet)
            telemetry.ingest(packet, 10.)
        self.assertEqual(set(registry.snapshot()), {1, 2})
        transport.setpoint(Target(2, Vec3(4, -2, -3)), 1)
        data, _ = peer.recvfrom(4096)
        self.assertEqual(data[0], 0xFD)
        parser = common.MAVLink(None)
        message = parser.parse_char(data)
        self.assertEqual(message.target_system, 2)
        self.assertEqual(message.target_component, 1)
        self.assertEqual(message.coordinate_frame, 1)
        self.assertEqual((message.x, message.y, message.z), (4., -2., -3.))
        self.assertEqual(message.type_mask & 7, 0)
        self.assertEqual(message.type_mask & 56, 56)
        # Position uses PX4 custom main mode 3, submode 0, targeted to drone 2.
        from multi_drone.commands import MODE_PARAMS
        transport.command(2, 1, 176, MODE_PARAMS["position"])
        data, _ = peer.recvfrom(4096)
        command = parser.parse_char(data)
        self.assertEqual((command.target_system, command.target_component, command.command), (2, 1, 176))
        self.assertEqual((command.param1, command.param2, command.param3), (1., 3., 0.))
        transport.command(3, 1, 176, MODE_PARAMS["takeoff"])
        data, _ = peer.recvfrom(4096)
        takeoff_cmd = parser.parse_char(data)
        self.assertEqual((takeoff_cmd.target_system, takeoff_cmd.target_component, takeoff_cmd.command), (3, 1, 176))
        self.assertEqual((takeoff_cmd.param1, takeoff_cmd.param2, takeoff_cmd.param3), (1., 4., 2.))
        # Emergency kill uses Force Disarm magic number 21196 in param2.
        transport.command(3, 1, 400, [0., 21196.])
        data, _ = peer.recvfrom(4096)
        kill_cmd = parser.parse_char(data)
        self.assertEqual((kill_cmd.target_system, kill_cmd.target_component, kill_cmd.command), (3, 1, 400))
        self.assertEqual((kill_cmd.param1, kill_cmd.param2), (0., 21196.))
        # Stream rate changes are command 511 in microseconds, addressed to one vehicle.
        for hz, message_id in ((100, 30), (50, 32), (5, 147)):
            transport.command(2, 1, 511, [float(message_id), 1e6/hz])
            data, _ = peer.recvfrom(4096)
            request = parser.parse_char(data)
            self.assertEqual((request.target_system, request.target_component, request.command), (2, 1, 511))
            self.assertEqual((request.param1, request.param2), (message_id, 1e6/hz))
        # Preserve raw UTF-8 bytes across a split inside a multi-byte character.
        raw = ("A"*49+"ế error").encode("utf-8")
        sender.statustext_send(3, raw[:50], 7, 0)
        telemetry.ingest(transport.receive(1), 11.)
        self.assertEqual(registry.snapshot()[2].status_messages, [])
        sender.statustext_send(3, raw[50:], 7, 1)
        telemetry.ingest(transport.receive(1), 11.1)
        self.assertEqual(registry.snapshot()[2].status_messages[0]["text"], raw.decode())

    def test_position_velocity_feedforward_and_thrust_to_leader_and_followers(self):
        from pymavlink.dialects.v20 import common
        from multi_drone.connection import MavlinkTransport
        from multi_drone.models import Target, Vec3
        reserve = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        reserve.bind(("127.0.0.1", 0))
        port = reserve.getsockname()[1]
        reserve.close()
        transport = MavlinkTransport(f"udpin:127.0.0.1:{port}")
        self.addCleanup(transport.close)
        peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        peer.bind(("127.0.0.1", 0))
        peer.settimeout(2)
        self.addCleanup(peer.close)

        class Writer:
            def write(self, data):
                peer.sendto(data, ("127.0.0.1", port))

        sender = common.MAVLink(Writer(), srcSystem=1, srcComponent=1)
        telemetry = Telemetry(Registry())
        for n in (1, 2, 3):
            sender.srcSystem = n
            sender.heartbeat_send(2, 12, 129, 4 << 16 | 3 << 24, 4)
            telemetry.ingest(transport.receive(1), 10.)

        parser = common.MAVLink(None)

        # Feedforward position + velocity target.
        transport.setpoint(Target(1, Vec3(1, 2, -3), velocity=Vec3(0.5, 0.0, 0.0)), 1)
        data, _ = peer.recvfrom(4096)
        msg = parser.parse_char(data)
        self.assertEqual(msg.get_type(), "SET_POSITION_TARGET_LOCAL_NED")
        self.assertEqual((msg.target_system, msg.target_component), (1, 1))
        self.assertEqual(msg.type_mask & 63, 0)
        self.assertAlmostEqual(msg.vx, 0.5, places=5)

        # Thrust-only target sends SET_ATTITUDE_TARGET.
        transport.setpoint(Target(2, thrust=0.62, yaw=1.0), 1)
        data, _ = peer.recvfrom(4096)
        att = parser.parse_char(data)
        self.assertEqual(att.get_type(), "SET_ATTITUDE_TARGET")
        self.assertEqual((att.target_system, att.target_component, att.type_mask), (2, 1, 7))
        self.assertAlmostEqual(att.thrust, 0.62, places=5)

        # Coordinate + thrust to leader (1) and every follower (2, 3).
        for sysid, pos, th in ((1, Vec3(4, 0, -3), 0.55), (2, Vec3(1, -2, -3), 0.58), (3, Vec3(1, 2, -3), 0.60)):
            transport.setpoint(Target(sysid, pos, thrust=th), 1)
            p_data, _ = peer.recvfrom(4096)
            p_msg = parser.parse_char(p_data)
            a_data, _ = peer.recvfrom(4096)
            a_msg = parser.parse_char(a_data)
            self.assertEqual(p_msg.get_type(), "SET_POSITION_TARGET_LOCAL_NED")
            self.assertEqual((p_msg.target_system, p_msg.x, p_msg.y, p_msg.z), (sysid, pos.x, pos.y, pos.z))
            self.assertEqual(a_msg.get_type(), "SET_ATTITUDE_TARGET")
            self.assertEqual(a_msg.target_system, sysid)
            self.assertAlmostEqual(a_msg.thrust, th, places=5)
