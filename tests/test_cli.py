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

    def test_csv_flag_and_export_subcommand(self):
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            live_dir = Path(directory) / "live_csv"
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--csv", "--log-dir", directory,
                "--execute", "arm all",
                "--execute", "takeoff all 3",
                "--execute", "wait 0.3",
                "--execute", f"log export {live_dir}",
            ], cwd=ROOT, capture_output=True, text=True, timeout=20)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            log_path = outputs[0]["log"]
            self.assertIn("telemetry_1", outputs[3]["files"])
            self.assertTrue((live_dir / "telemetry_drone_1.csv").exists())
            self.assertIn("csv_export", outputs[-1])
            self.assertTrue(Path(outputs[-1]["csv_export"]["files"]["telemetry_1"]).exists())

            cli_dir = Path(directory) / "cli_csv"
            exported = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "export", log_path,
                "-o", str(cli_dir), "--drone", "1", "--sparse",
            ], cwd=ROOT, capture_output=True, text=True, timeout=15)
            self.assertEqual(exported.returncode, 0, exported.stdout + exported.stderr)
            summary = json.loads(exported.stdout)
            self.assertIn("telemetry_1", summary["files"])
            self.assertNotIn("telemetry_2", summary["files"])
            self.assertTrue((cli_dir / "telemetry_drone_1.csv").exists())
            self.assertFalse((cli_dir / "telemetry_drone_2.csv").exists())

    def test_setpoint_takeoff_cli_end_to_end(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "setpoint takeoff 3 1.0 time=2.5",
                "--execute", "setpoint wait 3 10",
                "--execute", "status 3",
                "--execute", "land 3",
            ], cwd=ROOT, capture_output=True, text=True, timeout=20)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            takeoff_status = outputs[1]
            self.assertEqual(takeoff_status["active"]["3"]["mode"], "takeoff")
            wait_out = outputs[2]
            self.assertTrue(wait_out["active"]["3"]["arrived"])
            vehicle_status = outputs[3]
            self.assertTrue(vehicle_status["armed"])
            self.assertEqual(vehicle_status["mode"], "OFFBOARD")
            self.assertEqual(vehicle_status["landed"], 2)
            self.assertAlmostEqual(vehicle_status["position"]["z"], -1.0, delta=0.15)
            self.assertEqual(outputs[4]["status"], "accepted")

    def test_kill_command_disarms_airborne_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "arm 3",
                "--execute", "takeoff 3 2",
                "--execute", "wait 2.5",
                "--execute", "kill 3",
                "--execute", "status 3",
            ], cwd=ROOT, capture_output=True, text=True, timeout=20)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertEqual(outputs[3]["status"], "accepted")
            self.assertFalse(outputs[4]["armed"])

    def test_calibrate_body_and_body_formation_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim",
                "--config", str(ROOT / "config/px4_2drones.json"),
                "--log-dir", directory,
                "--execute", "sim yaw 1 90",
                "--execute", "sim yaw 3 -20",
                "--execute", "wait 0.2",
                "--execute", "calibrate body 0.6 3:right:2",
                "--execute", "formation frame body",
                "--execute", "formation offset 3 right 2",
                "--execute", "setpoint takeoff all 0.8 time=2.5",
                "--execute", "setpoint wait all 10",
                "--execute", "formation start",
                "--execute", "formation wait 6",
                "--execute", "setpoint move 1 0.5 0 0 time=1.5",
                "--execute", "setpoint wait 1 8",
                "--execute", "land all",
            ], cwd=ROOT, capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            cal = outputs[3]
            self.assertEqual(cal["mode"], "body")
            self.assertFalse(cal["align_yaw"])
            self.assertTrue(cal["frame_confirmed"])
            self.assertEqual(outputs[4]["offset_frame"], "body")
            self.assertEqual(outputs[9]["phase"], "active")
            self.assertEqual(outputs[9]["offset_frame"], "body")
            self.assertEqual(outputs[-1]["status"], "accepted")

    def test_setpoint_spin_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim",
                "--config", str(ROOT / "config/px4_2drones.json"),
                "--log-dir", directory,
                "--execute", "calibrate body 0.6 3:right:2",
                "--execute", "setpoint takeoff 1 0.8 time=2.0",
                "--execute", "setpoint wait 1 8",
                "--execute", "setpoint spin 1 180 time=3.5",
                "--execute", "setpoint wait 1 8",
                "--execute", "land 1",
            ], cwd=ROOT, capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertEqual(outputs[4]["active"]["1"]["mode"], "spin")
            self.assertTrue(outputs[5]["active"]["1"]["arrived"])
            self.assertEqual(outputs[-1]["status"], "accepted")

    def test_setpoint_path_csv_cli(self):
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            csv_file = Path(directory) / "curve.csv"
            csv_file.write_text(
                "t,f,l,u\n"
                "0.0,0.0,0.0,0.0\n"
                "1.0,0.5,0.4,0.0\n"
                "2.0,1.0,0.0,0.0\n",
                encoding="utf-8",
            )
            result = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim",
                "--config", str(ROOT / "config/px4_2drones.json"),
                "--log-dir", directory,
                "--execute", "calibrate body 0.6 3:right:2",
                "--execute", "setpoint takeoff 1 0.8 time=2.0",
                "--execute", "setpoint wait 1 8",
                "--execute", f"setpoint path 1 {csv_file}",
                "--execute", "setpoint wait 1 8",
                "--execute", "status 1",
                "--execute", "land 1",
            ], cwd=ROOT, capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            outputs = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertEqual(outputs[4]["active"]["1"]["mode"], "path")
            self.assertTrue(outputs[5]["active"]["1"]["arrived"])
            self.assertAlmostEqual(outputs[6]["position"]["x"], 1.0, delta=0.2)
            self.assertEqual(outputs[-1]["status"], "accepted")

    def test_reboot_command_requires_disarmed_and_accepts_on_ground(self):
        with tempfile.TemporaryDirectory() as directory:
            ok = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "reboot 2",
            ], cwd=ROOT, capture_output=True, text=True, timeout=10)
            self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
            outputs = [json.loads(line) for line in ok.stdout.splitlines()]
            self.assertEqual(outputs[-1]["status"], "accepted")
            self.assertEqual(outputs[-1]["results"][0]["target"], 2)

            denied = subprocess.run([
                sys.executable, str(ROOT / "run_cli.py"), "--sim", "--log-dir", directory,
                "--execute", "arm 2",
                "--execute", "reboot 2",
            ], cwd=ROOT, capture_output=True, text=True, timeout=10)
            self.assertNotEqual(denied.returncode, 0)
            self.assertIn("disarmed", denied.stdout)
