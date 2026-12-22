import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from gamelanku_control.config_store import (
    default_hardware_config,
    is_raw_in_single_turn,
    load_hardware_config,
    save_hardware_config,
    servo_raw_to_urdf_rad,
    urdf_rad_to_servo_raw,
)


class TestConfigStore(unittest.TestCase):
    def test_default_joints_match_calibrated_spec(self):
        cfg = default_hardware_config()
        joints = {j["urdf_name"]: j for j in cfg["joints"]}
        self.assertEqual(len(joints), 8)

        expected = {
            "left_shoulder_swing_joint":  (1, "MX-106", 5, 180.0, -1, -45.0, 30.0),
            "left_shoulder_pitch_joint":  (4, "MX-106", 5, 180.0, +1, -35.0, 10.0),
            "left_elbow_pitch_joint":     (2, "MX-64",  5, 210.0, +1, -45.0, 30.0),
            "left_wrist_pitch_joint":     (3, "MX-28",  3, 180.0, -1, -35.0, 35.0),
            "right_shoulder_swing_joint": (5, "MX-106", 5, 130.0, -1, -30.0, 45.0),
            "right_shoulder_pitch_joint": (6, "MX-106", 5, 174.0, -1, -35.0, 10.0),
            "right_elbow_pitch_joint":    (7, "MX-64",  5, 113.0, -1, -45.0, 30.0),
            "right_wrist_pitch_joint":    (8, "MX-28",  3, 180.0, +1, -35.0, 35.0),
        }
        for name, (jid, model, mode, home, sign, lmin, lmax) in expected.items():
            j = joints[name]
            self.assertEqual(j["id"], jid)
            self.assertEqual(j["model"], model)
            self.assertEqual(j["mode"], mode)
            self.assertAlmostEqual(j["home_deg"], home)
            self.assertEqual(j["urdf_sign"], sign)
            self.assertAlmostEqual(j["live_min_deg"], lmin)
            self.assertAlmostEqual(j["live_max_deg"], lmax)

    def test_home_zero_rad_maps_to_exact_raw(self):
        cfg = default_hardware_config()
        joints = {j["urdf_name"]: j for j in cfg["joints"]}
        expected_raw = {
            "left_shoulder_swing_joint": 2048,
            "left_shoulder_pitch_joint": 2048,
            "left_elbow_pitch_joint": 2389,
            "left_wrist_pitch_joint": 2048,
            "right_shoulder_swing_joint": 1479,
            "right_shoulder_pitch_joint": 1980,
            "right_elbow_pitch_joint": 1286,
            "right_wrist_pitch_joint": 2048,
        }
        for name, exp_raw in expected_raw.items():
            raw, clamped_rad, servo_deg = urdf_rad_to_servo_raw(joints[name], 0.0, live=True)
            self.assertEqual(raw, exp_raw, msg=name)
            self.assertAlmostEqual(clamped_rad, 0.0)
            self.assertAlmostEqual(servo_deg, joints[name]["home_deg"])

    def test_signed_direction_and_mast_clearance_clamp(self):
        cfg = default_hardware_config()
        joints = {j["urdf_name"]: j for j in cfg["joints"]}

        # right_shoulder_swing_joint: +15 deg URDF (forward) -> 130 - 15 = 115 deg -> raw 1308
        raw, _, sdeg = urdf_rad_to_servo_raw(joints["right_shoulder_swing_joint"], math.radians(15.0), live=True)
        self.assertAlmostEqual(sdeg, 115.0)
        self.assertEqual(raw, 1308)

        # left_shoulder_pitch_joint (ID 4): inward +30 deg must clamp to +10 deg in live mode!
        raw_live, rad_live, sdeg_live = urdf_rad_to_servo_raw(
            joints["left_shoulder_pitch_joint"], math.radians(30.0), live=True
        )
        self.assertAlmostEqual(math.degrees(rad_live), 10.0)
        self.assertAlmostEqual(sdeg_live, 190.0)

        # In simulation mode, +30 deg is within URDF limit (+69 deg) so not clamped to 10 deg
        _, rad_sim, _ = urdf_rad_to_servo_raw(
            joints["left_shoulder_pitch_joint"], math.radians(30.0), live=False
        )
        self.assertAlmostEqual(math.degrees(rad_sim), 30.0)

    def test_round_trip_conversion(self):
        cfg = default_hardware_config()
        for j in cfg["joints"]:
            target = math.radians(8.0)
            raw, _, _ = urdf_rad_to_servo_raw(j, target, live=True)
            back_rad, _ = servo_raw_to_urdf_rad(j, raw)
            self.assertAlmostEqual(math.degrees(back_rad), 8.0, delta=0.1, msg=j["urdf_name"])

    def test_single_turn_wrap_check(self):
        self.assertTrue(is_raw_in_single_turn(0))
        self.assertTrue(is_raw_in_single_turn(2048))
        self.assertTrue(is_raw_in_single_turn(4095))
        self.assertFalse(is_raw_in_single_turn(-1))
        self.assertFalse(is_raw_in_single_turn(-500))
        self.assertFalse(is_raw_in_single_turn(4096))
        self.assertFalse(is_raw_in_single_turn(5000))

    def test_corrupt_config_fallback_and_atomic_save(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "nested", "hardware.json")
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as f:
                f.write("{not valid json!!!")
            loaded = load_hardware_config(path)
            self.assertEqual(len(loaded["joints"]), 8)

            loaded["openrb"]["port"] = "/dev/ttyACM0"
            loaded["audio"]["capture_device"] = "plughw:2,0"
            save_hardware_config(loaded, path)
            reloaded = load_hardware_config(path)
            self.assertEqual(reloaded["openrb"]["port"], "/dev/ttyACM0")
            self.assertEqual(reloaded["audio"]["capture_device"], "plughw:2,0")
            self.assertEqual(len(reloaded["joints"]), 8)


if __name__ == "__main__":
    unittest.main()
