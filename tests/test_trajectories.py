import math
import tempfile
import unittest
from pathlib import Path

from support import ROOT, Vec3
from multi_drone.config import Config
from multi_drone.safety import Safety, SafetyError
from multi_drone.trajectories import load_csv_trajectories


class TrajectoryCsvTests(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmpdir.cleanup)
        self.safety = Safety(Config.default())

    def _write(self, name: str, text: str) -> Path:
        p = Path(self.tmpdir.name) / name
        p.write_text(text, encoding="utf-8")
        return p

    def test_load_ned_comments_velocity_and_shortest_arc_yaw_deg(self):
        p = self._write(
            "ned.csv",
            """
            # Leading comment
            t , X , Y , Z , VX , VY , VZ , YAW_DEG

            # Blank line and inline comment
            0.0, 0.0, 0.0, -1.0, 0.5, 0.0, 0.0, 170
            2.0, 1.0, 0.0, -1.0, 0.5, 0.0, 0.0, -170
            """,
        )
        loaded = load_csv_trajectories(p)
        self.assertIn(None, loaded)
        traj = loaded[None]
        self.assertEqual((traj.frame, traj.relative), ("ned", False))
        resolved = traj.resolve(Vec3(0.0, 0.0, -1.0), 0.0)
        resolved.validate(self.safety, max_speed=2.0, start_position=Vec3(0.0, 0.0, -1.0))

        pos, vel, yaw, arrived = resolved.evaluate(1.0, max_speed=2.0)
        self.assertFalse(arrived)
        self.assertLess((pos - Vec3(0.5, 0.0, -1.0)).norm(), 1e-9)
        self.assertLess((vel - Vec3(0.5, 0.0, 0.0)).norm(), 1e-9)
        self.assertAlmostEqual(abs(yaw), math.pi, places=6)

        pos_end, vel_end, yaw_end, arrived_end = resolved.evaluate(2.5, max_speed=2.0)
        self.assertTrue(arrived_end)
        self.assertEqual(pos_end, Vec3(1.0, 0.0, -1.0))
        self.assertEqual(vel_end, Vec3(0.0, 0.0, 0.0))
        self.assertAlmostEqual(yaw_end, math.radians(-170.0), places=6)

    def test_load_body_flu_rotates_with_yaw_and_prepends_nonzero_start_time(self):
        p = self._write(
            "body.csv",
            "t_sec,f,l,u,yaw\n"
            "2.0,1.0,0.0,0.0,0.5\n"
            "4.0,1.0,1.0,0.5,1.0\n",
        )
        loaded = load_csv_trajectories(p)
        traj = loaded[None]
        self.assertEqual((traj.frame, traj.relative), ("body", True))
        # Drone currently at (2, 3, -1) facing East (pi/2) -> forward (+1 FLU) is +1 East, up (+0.5 FLU) is -0.5 Down.
        resolved = traj.resolve(Vec3(2.0, 3.0, -1.0), math.pi / 2)
        self.assertEqual(len(resolved.samples), 3)
        self.assertEqual(resolved.samples[0].t, 0.0)
        self.assertEqual(resolved.samples[0].position, Vec3(2.0, 3.0, -1.0))
        self.assertLess((resolved.samples[1].position - Vec3(2.0, 4.0, -1.0)).norm(), 1e-9)
        self.assertLess((resolved.samples[2].position - Vec3(3.0, 4.0, -1.5)).norm(), 1e-9)
        self.assertAlmostEqual(resolved.samples[2].yaw, math.pi / 2 + 1.0, places=6)

    def test_multidrone_id_column_and_example_files(self):
        p = self._write(
            "multi.csv",
            "drone_id,t,n,e,d\n"
            "1,0,0,0,-1\n"
            "1,2,1,0,-1\n"
            "3,0,-3,2,-1\n"
            "3,2,-2,2,-1\n",
        )
        loaded = load_csv_trajectories(p, ids=[1, 3])
        self.assertEqual(set(loaded), {1, 3})
        self.assertEqual(loaded[3].samples[1].position, Vec3(-2.0, 2.0, -1.0))

        for name in ("circle_flu.csv", "square_flu.csv"):
            ex = load_csv_trajectories(ROOT / "trajectories" / name)[None]
            res = ex.resolve(Vec3(0.0, 0.0, -0.8), 0.0)
            res.validate(self.safety, max_speed=2.0, start_position=Vec3(0.0, 0.0, -0.8))

    def test_validation_rejects_bad_csv_and_unsafe_paths(self):
        with self.assertRaisesRegex(ValueError, "strictly increase"):
            load_csv_trajectories(self._write("bad_t.csv", "t,x,y,z\n1,0,0,-1\n1,1,0,-1\n"))
        with self.assertRaisesRegex(ValueError, "both 'yaw' and 'yaw_deg'"):
            load_csv_trajectories(self._write("bad_yaw.csv", "t,x,y,z,yaw,yaw_deg\n0,0,0,-1,0,0\n"))
        with self.assertRaisesRegex(ValueError, "missing rows for drone"):
            load_csv_trajectories(self._write("bad_id.csv", "id,t,x,y,z\n1,0,0,0,-1\n"), ids=[1, 3])
        with self.assertRaisesRegex(ValueError, "requires relative=on"):
            load_csv_trajectories(self._write("bad_rel.csv", "t,f,l,u\n0,0,0,0\n"), relative=False)

        fast = load_csv_trajectories(self._write("fast.csv", "t,x,y,z\n0,0,0,-1\n0.5,5,0,-1\n"))[None].resolve(Vec3(0, 0, -1), 0.0)
        with self.assertRaisesRegex(SafetyError, "max_speed"):
            fast.validate(self.safety, max_speed=2.0, start_position=Vec3(0, 0, -1))

        low = load_csv_trajectories(self._write("low.csv", "t,x,y,z\n0,0,0,-0.1\n1,0,0,-0.1\n"))[None].resolve(Vec3(0, 0, -0.1), 0.0)
        with self.assertRaisesRegex(SafetyError, "altitude"):
            low.validate(self.safety, max_speed=2.0, start_position=Vec3(0, 0, -0.1))

        jump = load_csv_trajectories(self._write("jump.csv", "t,x,y,z\n0,5,0,-1\n2,6,0,-1\n"))[None].resolve(Vec3(0, 0, -1), 0.0)
        with self.assertRaisesRegex(SafetyError, "current position"):
            jump.validate(self.safety, max_speed=2.0, start_position=Vec3(0, 0, -1), max_start_jump=1.0)
