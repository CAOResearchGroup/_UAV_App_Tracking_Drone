import csv
import math
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from support import wait_until
from multi_drone.app import App
from multi_drone.config import Config
from multi_drone.exporter import TELEMETRY_COLUMNS, export_csv
from multi_drone.logger import EventLog, replay
from multi_drone.models import Vec3


class LogTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)

    def log(self, **limits):
        log = EventLog(self.directory.name, **limits)
        self.addCleanup(log.close)
        return log

    def test_rotation_bounds_files_and_preserves_complete_json(self):
        log = self.log(max_bytes=512, max_files=3)
        for i in range(50):
            log.write("sample", index=i, text="Việt Nam")
        log.close()
        paths = list(Path(self.directory.name).glob("*.jsonl"))
        self.assertEqual(len(paths), 3)
        for path in paths:
            self.assertLessEqual(path.stat().st_size, 512)
            self.assertTrue(list(replay(path)))
        self.assertEqual(list(replay(log.path))[-1]["index"], 49)

    def test_disk_full_does_not_escape_to_producer(self):
        with patch.object(EventLog, "_write_line", side_effect=OSError("disk full")):
            log = self.log()
            log.write("sample")
            self.assertFalse(log.flush())
            self.assertIn("disk full", log.status()["error"])
            log.write("failsafe_request")
            self.assertGreaterEqual(log.status()["dropped"], 2)

    def test_blocked_disk_and_full_queue_do_not_block_producer(self):
        entered, release = threading.Event(), threading.Event()
        original = EventLog._write_line

        def blocked(log, line):
            entered.set()
            release.wait(5)
            original(log, line)

        with patch.object(EventLog, "_write_line", blocked):
            log = self.log(queue_size=2)
            try:
                log.write("first")
                self.assertTrue(entered.wait(1))
                start = time.monotonic()
                for i in range(100):
                    log.write("sample", index=i)
                self.assertLess(time.monotonic()-start, .5)
                self.assertEqual(log.status()["queued"], 2)
                self.assertEqual(log.status()["dropped"], 98)
            finally:
                release.set()
                log.close()

    def test_oversize_record_dropped_and_next_record_written(self):
        log = self.log(max_bytes=512)
        log.write("huge", value="x"*1024)
        log.write("small")
        self.assertTrue(log.flush())
        self.assertEqual(log.status()["dropped"], 1)
        self.assertEqual([e["kind"] for e in replay(log.path)], ["small"])

    def test_unwritable_directory_disables_logging_without_crashing(self):
        path = Path(self.directory.name) / "not-a-directory"
        path.write_text("occupied")
        log = EventLog(path)
        self.addCleanup(log.close)
        wait_until(lambda: log.last_error is not None)
        log.write("failsafe_request")
        self.assertFalse(log.flush())

    def test_export_csv_full_session_telemetry_setpoints_and_tracking(self):
        app = App(Config.default(), self.directory.name)
        try:
            app.connect("sim")
            app.wait_for_vehicles(3)
            wait_until(lambda: all(s.position is not None and s.landed is not None and s.yaw is not None for s in app.registry.snapshot().values()), 4)
            app.transport.control("bias", 2, [20.0, 5.0, -3.0, 0.0])
            wait_until(lambda: (s := app.registry.snapshot().get(2)) is not None and s.yaw is not None and abs(s.yaw - math.radians(-20.0)) < 0.02, 4)
            app.calibrate(mode="manual", duration=0.6, d_init={2: Vec3(-3.0, -2.0, 0.0), 3: Vec3(-3.0, 2.0, 0.0)})
            self.assertEqual(app.command("arm", [1, 2, 3])["status"], "accepted")
            self.assertEqual(app.command("takeoff", [1, 2, 3], 3.0)["status"], "accepted")
            wait_until(lambda: all(s.landed == 2 for s in app.registry.snapshot().values()), 6)
            app.send_fleet_setpoint(Vec3(2.0, 0.0, -3.0), arrival_time=1.5, thrust=0.55)
            app.setpoints.wait(timeout=6)
            app.coordinator.start()
            wait_until(lambda: app.coordinator.phase == "active", 6)
            time.sleep(0.4)
        finally:
            app.close()

        summary = export_csv(app.logger.path)
        for key in ("telemetry_1", "telemetry_2", "telemetry_3", "setpoints", "tracking"):
            self.assertIn(key, summary["files"])
            self.assertTrue(Path(summary["files"][key]).exists())

        with Path(summary["files"]["telemetry_2"]).open(encoding="utf-8", newline="") as handle:
            reader = csv.DictReader(handle)
            self.assertEqual(tuple(reader.fieldnames), TELEMETRY_COLUMNS)
            rows = list(reader)
        self.assertTrue(rows)
        t_vals = [float(r["t_sec"]) for r in rows]
        self.assertGreaterEqual(t_vals[0], 0.0)
        self.assertLess(t_vals[0], 1.0)
        self.assertTrue(all(b >= a for a, b in zip(t_vals, t_vals[1:])))
        local_rows = [r for r in rows if r["message"] == "LOCAL_POSITION_NED"]
        self.assertTrue(local_rows)
        self.assertLess(abs(float(local_rows[-1]["common.z"]) - (-3.0)), 0.4)
        self.assertNotAlmostEqual(float(local_rows[-1]["localPosition.x"]), float(local_rows[-1]["common.x"]), places=1)

        with Path(summary["files"]["setpoints"]).open(encoding="utf-8", newline="") as handle:
            sp_rows = list(csv.DictReader(handle))
        self.assertTrue(any(r["thrust"] == "0.55" and r["local.x"] != "" for r in sp_rows))

        with Path(summary["files"]["tracking"]).open(encoding="utf-8", newline="") as handle:
            tr_rows = list(csv.DictReader(handle))
        self.assertTrue(any(r["follower_id"] == "2" and float(r["err_norm"]) >= 0.0 for r in tr_rows))

        sparse_summary = export_csv(app.logger.path, Path(self.directory.name) / "sparse", sparse=True)
        with Path(sparse_summary["files"]["telemetry_1"]).open(encoding="utf-8", newline="") as handle:
            hb = next(r for r in csv.DictReader(handle) if r["message"] == "HEARTBEAT")
        self.assertEqual(hb["localPosition.x"], "")
        self.assertEqual(hb["common.x"], "")

        only2 = export_csv(app.logger.path, Path(self.directory.name) / "only2", drones=[2])
        self.assertIn("telemetry_2", only2["files"])
        self.assertNotIn("telemetry_1", only2["files"])
        self.assertNotIn("telemetry_3", only2["files"])

    def test_export_csv_combines_rotated_session_files(self):
        log = EventLog(self.directory.name, max_bytes=1200, max_files=3)
        try:
            log.write("session", config=Config.default().as_dict())
            log.write("telemetry", system_id=1, component_id=1, message="HEARTBEAT", sequence=0,
                      data={"autopilot": 12, "type": 2, "base_mode": 129, "custom_mode": 4 << 16 | 3 << 24, "system_status": 4})
            for i in range(1, 35):
                log.write("telemetry", system_id=1, component_id=1, message="LOCAL_POSITION_NED", sequence=i,
                          data={"time_boot_ms": i * 50, "x": float(i), "y": 0.0, "z": -3.0, "vx": 1.0, "vy": 0.0, "vz": 0.0})
        finally:
            log.close()
        self.assertTrue(log.path.with_suffix(".1.jsonl").exists())
        summary = export_csv(log.path, Path(self.directory.name) / "rotated_csv")
        self.assertGreater(len(summary["source_files"]), 1)
        with Path(summary["files"]["telemetry_1"]).open(encoding="utf-8", newline="") as handle:
            local_rows = [r for r in csv.DictReader(handle) if r["message"] == "LOCAL_POSITION_NED"]
        xs = [float(r["localPosition.x"]) for r in local_rows]
        self.assertEqual(xs, sorted(xs))
        self.assertEqual(xs[-1], 34.0)
