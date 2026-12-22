import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from gamelanku_control.config_store import default_hardware_config
from gamelanku_control.controller_core import RobotControllerCore
from gamelanku_control.teach_store import (
    create_program,
    delete_program,
    export_program_dict,
    import_program_dict,
    load_teach_data,
    save_program_points,
    save_teach_data,
)
from tests.test_controller_core import FakeBusDriver


class TestTeachStoreAndPlayback(unittest.TestCase):
    def test_teach_store_crud_export_import_and_sanitization(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "teach_programs.json")
            data = load_teach_data(path)
            self.assertEqual(len(data["programs"]), 1)
            self.assertEqual(data["programs"][0]["id"], "kalibrasi_saron")

            data, prog = create_program(data, "Gending Uji")
            data, prog = save_program_points(
                data,
                prog["id"],
                [
                    {
                        "name": "Bilah 1 Hover",
                        "joints_rad": {"left_shoulder_swing_joint": -0.35, "left_elbow_pitch_joint": float("nan")},
                        "speed": 999,
                        "delay_ms": 500,
                    },
                    {
                        "name": "Bilah 1 Pukul",
                        "joints_rad": {"left_shoulder_swing_joint": -0.35, "left_elbow_pitch_joint": 0.2},
                        "speed": 5,
                        "delay_ms": 200,
                    },
                ],
            )
            save_teach_data(data, path)

            reloaded = load_teach_data(path)
            self.assertEqual(len(reloaded["programs"]), 2)
            p = [x for x in reloaded["programs"] if x["id"] == prog["id"]][0]
            self.assertEqual(p["points"][0]["speed"], 120)  # clamped
            self.assertEqual(p["points"][0]["joints_rad"]["left_elbow_pitch_joint"], 0.0)  # NaN sanitized
            self.assertEqual(p["points"][1]["speed"], 10)  # clamped

            exported = export_program_dict(reloaded, prog["id"])
            self.assertEqual(exported["format"], "gamelanku_teach_v1")
            merged, imp = import_program_dict(reloaded, exported)
            self.assertNotEqual(imp["id"], prog["id"])
            self.assertEqual(len(imp["points"]), 2)

            after_del = delete_program(merged, imp["id"])
            self.assertEqual(len(after_del["programs"]), 2)

    def test_sim_playback_progresses_through_waypoints_and_completes(self):
        with tempfile.TemporaryDirectory() as td:
            core = RobotControllerCore(config_path=os.path.join(td, "hw.json"), driver=FakeBusDriver())
            pts = [
                {"name": "Step 1", "joints_rad": {"left_shoulder_swing_joint": -0.4}, "speed": 40, "delay_ms": 100},
                {"name": "Step 2", "joints_rad": {"left_shoulder_swing_joint": 0.0}, "speed": 40, "delay_ms": 50},
            ]
            res = core.handle_control_cmd({"cmd": "teach_play", "program_id": "p1", "points": pts, "loop": False})
            self.assertTrue(res["ok"])
            self.assertTrue(core.get_status_dict()["playback"]["running"])
            self.assertEqual(core.get_status_dict()["playback"]["current_index"], 0)

            # Advance simulation until step 1 reaches -0.4 rad and dwells 100 ms
            reached_step2 = False
            for _ in range(80):
                core.step(0.05)
                pb = core.get_status_dict()["playback"]
                if pb["running"] and pb["current_index"] == 1:
                    reached_step2 = True
                if not pb["running"]:
                    break
            self.assertTrue(reached_step2)
            self.assertFalse(core.get_status_dict()["playback"]["running"])
            names, pos = core.get_joint_state()
            idx = names.index("left_shoulder_swing_joint")
            self.assertAlmostEqual(pos[idx], 0.0, places=2)

    def test_live_playback_enforces_mast_clamp_and_aborts_on_estop_or_torque_off(self):
        with tempfile.TemporaryDirectory() as td:
            drv = FakeBusDriver(online_ids=[1, 2, 3, 4])
            core = RobotControllerCore(config_path=os.path.join(td, "hw.json"), driver=drv)
            core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
            core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
            core.step(0.05)

            pts = [
                {
                    "name": "Danger Inward",
                    "joints_rad": {"left_shoulder_pitch_joint": math.radians(45.0)},  # exceeds +10 deg mast limit!
                    "speed": 35,
                    "delay_ms": 500,
                }
            ]
            # Must reject while Torque OFF
            self.assertFalse(core.handle_control_cmd({"cmd": "teach_play", "points": pts})["ok"])

            # Arm torque and play
            self.assertTrue(core.handle_control_cmd({"cmd": "set_torque", "enabled": True})["ok"])
            self.assertTrue(core.handle_control_cmd({"cmd": "teach_play", "points": pts, "loop": True})["ok"])
            core.step(0.05)

            # ID 4 (home=180, urdf_sign=+1, live_max_deg=+10) MUST be clamped to <= 190 deg (raw 2162)!
            self.assertLessEqual(drv.raw_pos[4], 2162)

            # E-Stop MUST abort playback immediately and cut torque!
            core.handle_control_cmd({"cmd": "estop"})
            st = core.get_status_dict()
            self.assertFalse(st["playback"]["running"])
            self.assertFalse(st["torque_enabled"])
            self.assertTrue(st["estop_active"])

    def test_playback_restores_velocity_aborts_on_hw_error_and_manual_jog_halts_other_joints(self):
        with tempfile.TemporaryDirectory() as td:
            drv = FakeBusDriver(online_ids=[1, 2, 3, 4])
            core = RobotControllerCore(config_path=os.path.join(td, "hw.json"), driver=drv)
            core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
            core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
            core.step(0.05)
            core.handle_control_cmd({"cmd": "set_torque", "enabled": True})

            # Play fast waypoint (speed=110) while default is 30
            pts = [
                {
                    "name": "Fast Strike",
                    "joints_rad": {"left_shoulder_swing_joint": -0.25, "left_elbow_pitch_joint": 0.2},
                    "speed": 110,
                    "delay_ms": 500,
                }
            ]
            self.assertTrue(core.handle_control_cmd({"cmd": "teach_play", "points": pts, "loop": True})["ok"])
            self.assertEqual(drv.profile_velocity[1], 110)

            # Hardware error mid-playback MUST abort playback AND restore default velocity (30)!
            drv.hw_error[1] = 32
            core.step(0.05)
            st = core.get_status_dict()
            self.assertFalse(st["playback"]["running"])
            self.assertIn("hardware error", st["last_error"].lower())
            self.assertEqual(drv.profile_velocity[1], 30)

            # Clear error & restart in Sim to test manual jog halting other joints
            core.handle_control_cmd({"cmd": "set_mode", "mode": "sim"})
            self.assertTrue(core.handle_control_cmd({"cmd": "teach_play", "points": pts})["ok"])
            core.step(0.05)
            # Manual jog on wrist MUST abort playback AND freeze swing/elbow targets at current pos!
            core.handle_joint_cmd(["left_wrist_pitch_joint"], [0.2])
            self.assertFalse(core.get_status_dict()["playback"]["running"])
            cur_names, cur_pos = core.get_joint_state()
            swing_now = cur_pos[cur_names.index("left_shoulder_swing_joint")]
            for _ in range(10):
                core.step(0.05)
            _, after_pos = core.get_joint_state()
            self.assertAlmostEqual(after_pos[cur_names.index("left_shoulder_swing_joint")], swing_now, places=3)


if __name__ == "__main__":
    unittest.main()
