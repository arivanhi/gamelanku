import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from gamelanku_control.config_store import (
    default_hardware_config,
    load_hardware_config,
    save_hardware_config,
)
from gamelanku_control.controller_core import RobotControllerCore
from gamelanku_control.dxl_driver import (
    ADDR_CURRENT_LIMIT,
    ADDR_GOAL_CURRENT,
    ADDR_OPERATING_MODE,
    ADDR_PROFILE_ACCEL,
    ADDR_PROFILE_VELOCITY,
    ADDR_TORQUE_ENABLE,
    DynamixelBusDriver,
)


class FakeBusDriver:
    """In-memory fake DynamixelBusDriver for deterministic state-machine testing."""

    def __init__(self, online_ids=None, initial_raw=None, modes=None, fail_on_read=False):
        self.connected = False
        self.port = ""
        self.baudrate = 1000000
        self.online_ids = list(online_ids if online_ids is not None else [1, 2, 3, 4])
        self.raw_pos = dict(initial_raw or {1: 2048, 2: 2389, 3: 2048, 4: 2048, 5: 1479, 6: 1980, 7: 1286, 8: 2048})
        self.modes = dict(modes or {1: 3, 2: 3, 3: 3, 4: 3, 5: 3, 6: 3, 7: 3, 8: 3})
        self.torque = {i: False for i in range(1, 9)}
        self.goal_current = {}
        self.profile_velocity = {}
        self.hw_error = {i: 0 for i in range(1, 9)}
        self.rebooted = []
        self.estop_calls = 0
        self.fail_on_read = fail_on_read
        self.fail_on_write = False
        self.fail_on_torque = False
        self.provisioned = []

    def _provision_ids(self, ids, joints_cfg, motion_cfg):
        if not motion_cfg:
            return
        by_id = {j["id"]: j for j in joints_cfg}
        for sid in ids:
            j = by_id[sid]
            target_mode = j["mode"]
            if self.modes.get(sid) != target_mode:
                self.modes[sid] = target_mode
                self.provisioned.append((sid, target_mode))
            if target_mode == 5:
                cur = motion_cfg["mx106_goal_current"] if j["model"] == "MX-106" else motion_cfg["mx64_goal_current"]
                self.goal_current[sid] = cur
            self.profile_velocity[sid] = motion_cfg["profile_velocity"]

    def connect(self, port, baudrate, joints_cfg, motion_cfg):
        if not port:
            raise RuntimeError("Port kosong")
        self.connected = True
        self.port = port
        self.baudrate = baudrate
        self._provision_ids(self.online_ids, joints_cfg, motion_cfg)
        return list(self.online_ids)

    def disconnect(self):
        self.connected = False
        for sid in self.torque:
            self.torque[sid] = False

    def scan_servos(self, joints_cfg, motion_cfg=None):
        if not self.connected:
            return []
        self._provision_ids(self.online_ids, joints_cfg, motion_cfg)
        return list(self.online_ids)

    def sync_read_state(self):
        if not self.connected:
            return {}
        if self.fail_on_read:
            raise IOError("USB disconnected")
        out = {}
        for sid in self.online_ids:
            out[sid] = {
                "online": True,
                "raw": self.raw_pos[sid],
                "voltage_v": 12.1,
                "temp_c": 32,
                "current_ma": 120,
                "hw_error": self.hw_error[sid],
                "mode": self.modes[sid],
            }
        return out

    def sync_write_goals(self, id_to_raw):
        if not self.connected:
            return
        if self.fail_on_write:
            raise IOError("Serial write failed")
        for sid, raw in id_to_raw.items():
            if sid in self.online_ids and self.torque.get(sid):
                self.raw_pos[sid] = raw

    def set_torque(self, enabled, ids=None):
        if enabled and self.fail_on_torque:
            self.estop()
            raise RuntimeError("Torque refused")
        target = ids if ids is not None else self.online_ids
        for sid in target:
            if sid in self.online_ids:
                self.torque[sid] = bool(enabled)

    def set_profile_velocity(self, velocity):
        for sid in self.online_ids:
            self.profile_velocity[sid] = velocity

    def estop(self):
        self.estop_calls += 1
        for sid in self.torque:
            self.torque[sid] = False

    def reboot_servo(self, sid, j_cfg=None, motion_cfg=None):
        self.rebooted.append(sid)
        self.hw_error[sid] = 0
        self.torque[sid] = False
        # Simulate DYNAMIXEL RAM reset on reboot, then re-provisioning
        self.profile_velocity[sid] = 0
        if j_cfg is not None and motion_cfg is not None:
            self._provision_ids([sid], [j_cfg], motion_cfg)


class TestRobotControllerCore(unittest.TestCase):
    def _make_core(self, driver=None):
        self.td = tempfile.TemporaryDirectory()
        self.addCleanup(self.td.cleanup)
        self.cfg_path = os.path.join(self.td.name, "hardware.json")
        demo_clip = {
            "duration_s": 2.0,
            "joint_names": [j["urdf_name"] for j in default_hardware_config()["joints"]],
            "keyframes": [
                {"time_s": 0.0, "positions": [0.0] * 8},
                {"time_s": 2.0, "positions": [-0.5, 0.1, 0.2, 0.1, 0.5, 0.1, 0.2, 0.1]},
            ],
        }
        return RobotControllerCore(
            config_path=self.cfg_path,
            driver=driver or FakeBusDriver(),
            demo_clip=demo_clip,
            ready_pose={
                "left_shoulder_swing_joint": -0.9,
                "right_shoulder_swing_joint": 0.9,
            },
        )

    def test_startup_invariants_safe(self):
        core = self._make_core()
        st = core.get_status_dict()
        self.assertEqual(st["mode"], "sim")
        self.assertFalse(st["torque_enabled"])
        self.assertFalse(st["estop_active"])
        names, pos = core.get_joint_state()
        self.assertEqual(len(names), 8)
        self.assertEqual(pos, [0.0] * 8)

    def test_partial_bus_auto_provisions_mode5_and_syncs_before_torque_on(self):
        drv = FakeBusDriver(online_ids=[1, 2, 3, 4], initial_raw={1: 2150, 2: 2389, 3: 2048, 4: 2048})
        core = self._make_core(drv)

        res = core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        self.assertTrue(res["ok"])
        self.assertEqual(drv.modes[1], 5)
        self.assertEqual(drv.modes[2], 5)
        self.assertEqual(drv.modes[4], 5)
        self.assertEqual(drv.modes[3], 3)

        res = core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        self.assertTrue(res["ok"])
        core.step(0.05)

        res = core.handle_control_cmd({"cmd": "set_torque", "enabled": True})
        self.assertTrue(res["ok"])
        self.assertTrue(drv.torque[1])
        self.assertFalse(drv.torque[5])
        core.step(0.05)
        self.assertEqual(drv.raw_pos[1], 2150)

    def test_scan_servos_provisions_newly_discovered_servos(self):
        drv = FakeBusDriver(online_ids=[])
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        # User powers on 12V PSU after OpenRB connect, then scans
        drv.online_ids = [5, 6, 7, 8]
        res = core.handle_control_cmd({"cmd": "scan_servos"})
        self.assertTrue(res["ok"])
        self.assertEqual(drv.modes[5], 5)
        self.assertEqual(drv.modes[6], 5)
        self.assertEqual(drv.modes[7], 5)
        self.assertEqual(drv.modes[8], 3)
        self.assertEqual(drv.goal_current[5], 750)
        self.assertEqual(drv.goal_current[7], 600)
        self.assertEqual(drv.profile_velocity[5], 30)

    def test_multiturn_wrap_blocks_torque_on_for_wrapped_servo(self):
        drv = FakeBusDriver(online_ids=[1, 2], initial_raw={1: -200, 2: 2389})
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        core.step(0.05)

        res = core.handle_control_cmd({"cmd": "set_torque", "enabled": True})
        self.assertFalse(res["ok"])
        self.assertIn("wrap", res["error"].lower())
        self.assertFalse(drv.torque[1])

    def test_estop_cuts_torque_blocks_demo_and_clear_keeps_torque_off(self):
        drv = FakeBusDriver(online_ids=[1, 2, 3, 4])
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        core.step(0.05)
        core.handle_control_cmd({"cmd": "set_torque", "enabled": True})
        self.assertTrue(core.get_status_dict()["torque_enabled"])

        res = core.handle_control_cmd({"cmd": "estop"})
        self.assertTrue(res["ok"])
        self.assertTrue(core.get_status_dict()["estop_active"])
        self.assertFalse(core.get_status_dict()["torque_enabled"])
        self.assertGreaterEqual(drv.estop_calls, 1)

        # Cannot enable torque or start demo while E-Stop latched
        self.assertFalse(core.handle_control_cmd({"cmd": "set_torque", "enabled": True})["ok"])
        core.handle_control_cmd({"cmd": "set_mode", "mode": "sim"})
        self.assertFalse(core.handle_control_cmd({"cmd": "demo", "action": "start"})["ok"])

        # Clear E-Stop keeps torque OFF!
        res_clear = core.handle_control_cmd({"cmd": "clear_estop"})
        self.assertTrue(res_clear["ok"])
        self.assertFalse(core.get_status_dict()["estop_active"])
        self.assertFalse(core.get_status_dict()["torque_enabled"])

    def test_live_rejects_demo_and_ready_and_drops_torque_on_switch_to_sim(self):
        drv = FakeBusDriver(online_ids=[1, 2, 3, 4])
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        core.step(0.05)
        core.handle_control_cmd({"cmd": "set_torque", "enabled": True})

        self.assertFalse(core.handle_control_cmd({"cmd": "demo", "action": "start"})["ok"])
        self.assertFalse(core.handle_control_cmd({"cmd": "go_pose", "pose": "ready"})["ok"])
        self.assertTrue(core.handle_control_cmd({"cmd": "go_pose", "pose": "home"})["ok"])

        res = core.handle_control_cmd({"cmd": "set_mode", "mode": "sim"})
        self.assertTrue(res["ok"])
        self.assertFalse(drv.torque[1])
        self.assertFalse(core.get_status_dict()["torque_enabled"])

        self.assertTrue(core.handle_control_cmd({"cmd": "go_pose", "pose": "ready"})["ok"])
        self.assertTrue(core.handle_control_cmd({"cmd": "demo", "action": "start"})["ok"])

    def test_hw_error_blocks_torque_and_reboot_reprovisions_safe_profile(self):
        drv = FakeBusDriver(online_ids=[1, 2])
        drv.hw_error[1] = 32  # Overload error
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        core.step(0.05)

        # Hardware error must block Torque ON until rebooted
        res_arm = core.handle_control_cmd({"cmd": "set_torque", "enabled": True})
        self.assertFalse(res_arm["ok"])
        self.assertIn("reboot", res_arm["error"].lower())

        # Reboot while Torque OFF clears hw_error and re-applies safe Profile Velocity!
        res_rb = core.handle_control_cmd({"cmd": "reboot_servo", "id": 1})
        self.assertTrue(res_rb["ok"])
        self.assertIn(1, drv.rebooted)
        self.assertEqual(drv.profile_velocity[1], 30)

        # Now Torque ON succeeds, and Reboot while Torque ON is rejected
        self.assertTrue(core.handle_control_cmd({"cmd": "set_torque", "enabled": True})["ok"])
        self.assertFalse(core.handle_control_cmd({"cmd": "reboot_servo", "id": 1})["ok"])

    def test_torque_enable_failure_rolls_back_safely(self):
        drv = FakeBusDriver(online_ids=[1, 2])
        drv.fail_on_torque = True
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        res = core.handle_control_cmd({"cmd": "set_torque", "enabled": True})
        self.assertFalse(res["ok"])
        self.assertFalse(core.get_status_dict()["torque_enabled"])
        self.assertGreaterEqual(drv.estop_calls, 1)

    def test_nan_inf_and_bad_payload_never_crash(self):
        core = self._make_core()
        core.handle_joint_cmd(["left_shoulder_swing_joint"], [float("nan")])
        core.handle_joint_cmd(["left_shoulder_swing_joint"], [float("inf")])
        core.step(0.05)
        self.assertFalse(core.handle_control_cmd({"cmd": "set_speed", "profile_velocity": "fast"})["ok"])
        self.assertFalse(core.handle_control_cmd({"cmd": "reboot_servo", "id": "abc"})["ok"])

    def test_partial_config_save_preserves_audio_settings(self):
        drv = FakeBusDriver(online_ids=[1, 2])
        core = self._make_core(drv)
        # Simulate server.py saving audio settings to disk independently
        disk_cfg = load_hardware_config(self.cfg_path)
        disk_cfg["audio"]["capture_device"] = "plughw:2,0"
        save_hardware_config(disk_cfg, self.cfg_path)

        # Now controller_core updates speed -> must NOT wipe audio capture_device!
        res = core.handle_control_cmd({"cmd": "set_speed", "profile_velocity": 50})
        self.assertTrue(res["ok"])
        reloaded = load_hardware_config(self.cfg_path)
        self.assertEqual(reloaded["audio"]["capture_device"], "plughw:2,0")
        self.assertEqual(reloaded["motion"]["profile_velocity"], 50)

    def test_usb_hot_unplug_on_read_and_write_clears_online_ids(self):
        drv = FakeBusDriver(online_ids=[1, 2], fail_on_read=False)
        core = self._make_core(drv)
        core.handle_control_cmd({"cmd": "connect_openrb", "port": "/dev/ttyACM0", "baudrate": 1000000})
        core.handle_control_cmd({"cmd": "set_mode", "mode": "live"})
        core.step(0.05)
        core.handle_control_cmd({"cmd": "set_torque", "enabled": True})

        # Write failure path must also clear online_ids & disconnect cleanly
        drv.fail_on_write = True
        core.handle_joint_cmd(["left_shoulder_swing_joint"], [-0.1])
        core.step(0.05)
        st = core.get_status_dict()
        self.assertFalse(st["openrb_connected"])
        self.assertFalse(st["torque_enabled"])
        self.assertEqual(st["online_ids"], [])
        self.assertTrue(bool(st["last_error"]))


class TestDynamixelBusDriverSafety(unittest.TestCase):
    """Tests critical DynamixelBusDriver hardware protocol behaviors with a mock SDK."""

    def _make_mock_sdk(self):
        class MockSyncWrite:
            instances = []

            def __init__(self, ph, pkt, addr, length):
                self.addr = addr
                self.length = length
                self.params = {}
                MockSyncWrite.instances.append(self)

            def clearParam(self):
                self.params.clear()

            def addParam(self, sid, data):
                self.params[sid] = list(data)

            def txPacket(self):
                return 0

        class MockPacketHandler:
            def __init__(self):
                # Factory defaults: Mode 3, Current Limit 2047 (MX-106 ~6.9A)
                self.regs = {
                    1: {ADDR_OPERATING_MODE: 3, ADDR_CURRENT_LIMIT: 2047, ADDR_PROFILE_VELOCITY: 0},
                    2: {ADDR_OPERATING_MODE: 3, ADDR_CURRENT_LIMIT: 1941, ADDR_PROFILE_VELOCITY: 0},
                }
                self.tx_only_calls = []

            def ping(self, ph, sid):
                return (321 if sid == 1 else 311), 0, 0

            def read1ByteTxRx(self, ph, sid, addr):
                return self.regs[sid].get(addr, 0), 0, 0

            def read2ByteTxRx(self, ph, sid, addr):
                return self.regs[sid].get(addr, 0), 0, 0

            def write1ByteTxRx(self, ph, sid, addr, val):
                self.regs[sid][addr] = val
                return 0, 0

            def write2ByteTxRx(self, ph, sid, addr, val):
                self.regs[sid][addr] = val
                return 0, 0

            def write4ByteTxRx(self, ph, sid, addr, val):
                self.regs[sid][addr] = val
                return 0, 0

            def write1ByteTxOnly(self, ph, sid, addr, val):
                self.tx_only_calls.append((sid, addr, val))

            def reboot(self, ph, sid):
                # Simulate DYNAMIXEL reboot wiping RAM Profile Velocity=0 and Goal Current=EEPROM
                self.regs[sid][ADDR_PROFILE_VELOCITY] = 0
                self.regs[sid][ADDR_GOAL_CURRENT] = self.regs[sid][ADDR_CURRENT_LIMIT]
                return 0, 0

            def getTxRxResult(self, c):
                return f"comm={c}"

            def getRxPacketError(self, e):
                return f"err={e}"

        class MockSDK:
            COMM_SUCCESS = 0
            BROADCAST_ID = 254
            GroupSyncWrite = MockSyncWrite

        return MockSDK, MockPacketHandler(), MockSyncWrite

    def test_mode5_lowers_factory_current_limit_and_reboot_reprovisions(self):
        MockSDK, pkt, MockSyncWrite = self._make_mock_sdk()
        drv = DynamixelBusDriver()
        drv._sdk = MockSDK
        drv._port_handler = object()
        drv._packet_handler = pkt
        drv.connected = True
        drv.online_ids = [1, 2]
        drv._models = {1: 321, 2: 311}

        cfg = default_hardware_config()
        j1 = [j for j in cfg["joints"] if j["id"] == 1][0]
        j2 = [j for j in cfg["joints"] if j["id"] == 2][0]

        drv._provision_servo(1, 321, j1, cfg["motion"])
        drv._provision_servo(2, 311, j2, cfg["motion"])

        # Factory Current Limit 2047/1941 MUST be lowered to 750/600!
        self.assertEqual(pkt.regs[1][ADDR_OPERATING_MODE], 5)
        self.assertEqual(pkt.regs[1][ADDR_CURRENT_LIMIT], 750)
        self.assertEqual(pkt.regs[1][ADDR_GOAL_CURRENT], 750)
        self.assertEqual(pkt.regs[1][ADDR_PROFILE_VELOCITY], 30)
        self.assertEqual(pkt.regs[2][ADDR_CURRENT_LIMIT], 600)
        self.assertEqual(pkt.regs[2][ADDR_GOAL_CURRENT], 600)

        # Reboot resets RAM velocity=0, then driver MUST re-provision velocity=30 & accel=15
        drv.reboot_servo(1, j_cfg=j1, motion_cfg=cfg["motion"])
        self.assertEqual(pkt.regs[1][ADDR_PROFILE_VELOCITY], 30)
        self.assertEqual(pkt.regs[1][ADDR_PROFILE_ACCEL], 15)
        self.assertEqual(pkt.regs[1][ADDR_GOAL_CURRENT], 750)

        # E-Stop MUST use atomic GroupSyncWrite + BROADCAST_ID=254 (never per-ID write1ByteTxOnly loop!)
        drv.estop()
        self.assertTrue(any(sw.addr == ADDR_TORQUE_ENABLE and len(sw.params) == 8 for sw in MockSyncWrite.instances))
        self.assertEqual(pkt.tx_only_calls, [(254, ADDR_TORQUE_ENABLE, 0)])


if __name__ == "__main__":
    unittest.main()
