import json
import subprocess
import sys
import tempfile
import unittest

from support import ROOT


class CliTests(unittest.TestCase):
    def test_position_and_message_history_commands(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "position 2,3", "--execute", "messages 3 10", "--execute", "status 3"],
                cwd=ROOT, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertTrue(all(r["state_confirmed"] for r in outputs[1]["results"]))
            self.assertEqual(outputs[2], {"messages": []})
            self.assertEqual(outputs[3]["mode"], "POSCTL")

    def test_group_arm_immediately_followed_by_takeoff(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "arm all", "--execute", "takeoff all 3"], cwd=ROOT, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertEqual(outputs[-1]["status"], "accepted")
            self.assertEqual(len(outputs[-1]["results"]), 3)

    def test_script_error_returns_nonzero(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "formation start"], cwd=ROOT, capture_output=True, text=True, timeout=10)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("not armed", result.stdout)

    def test_setpoint_fleet_timed_thrust_and_formation_time(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "arm all",
                "--execute", "takeoff all 3",
                "--execute", "wait 2.5",
                "--execute", "setpoint fleet 2 0 -3 time=2 thrust=0.55",
                "--execute", "setpoint wait 8",
                "--execute", "setpoint status",
                "--execute", "setpoint stop",
                "--execute", "formation time 3",
            ], cwd=ROOT, capture_output=True, text=True, timeout=20)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            wait_out = outputs[4]
            self.assertEqual(set(wait_out["active"]), {"1", "2", "3"})
            self.assertTrue(all(info["arrived"] and info["thrust"] == 0.55 for info in wait_out["active"].values()))
            self.assertEqual(outputs[6]["active"], {})
            self.assertEqual(outputs[7]["arrival_time"], 3.0)

    def test_calibrate_pre_takeoff_and_fly_biased_fleet(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "sim bias 2 25 10 -5 0",
                "--execute", "sim bias 3 -18 -7 4 0",
                "--execute", "wait 0.2",
                "--execute", "calibrate manual 0.6 2:-3,-2,0 3:-3,2,0",
                "--execute", "calibrate status",
                "--execute", "formation yaw on",
                "--execute", "arm all",
                "--execute", "takeoff all 3",
                "--execute", "wait 2.5",
                "--execute", "setpoint fleet 2 0 -3 time=1.5",
                "--execute", "setpoint wait 8",
                "--execute", "setpoint stop",
            ], cwd=ROOT, capture_output=True, text=True, timeout=25)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            cal = outputs[3]
            self.assertTrue(cal["frame_confirmed"])
            self.assertAlmostEqual(cal["drones"]["2"]["yaw_offset_deg"], 25.0, places=1)
            self.assertAlmostEqual(cal["drones"]["3"]["yaw_offset_deg"], -18.0, places=1)
            self.assertTrue(outputs[4]["calibration"]["frame_confirmed"])
            self.assertTrue(outputs[5]["match_leader_yaw"])
            self.assertEqual(set(outputs[9]["active"]), {"1", "2", "3"})
