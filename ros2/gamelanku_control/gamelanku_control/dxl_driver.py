"""DYNAMIXEL Protocol 2.0 bus driver over OpenRB-150 serial (dynamixel_sdk)."""

from __future__ import annotations

import os
import threading
import time
from typing import Any

# MX(2.0) Control Table (Protocol 2.0)
ADDR_MODEL_NUMBER = 0          # 2 bytes
ADDR_OPERATING_MODE = 11       # 1 byte (EEPROM, Torque OFF only)
ADDR_CURRENT_LIMIT = 38        # 2 bytes (EEPROM, MX-106 / MX-64 only)
ADDR_TORQUE_ENABLE = 64        # 1 byte
ADDR_HARDWARE_ERROR = 70       # 1 byte
ADDR_GOAL_CURRENT = 102        # 2 bytes (MX-106 / MX-64 only)
ADDR_PROFILE_ACCEL = 108       # 4 bytes
ADDR_PROFILE_VELOCITY = 112    # 4 bytes
ADDR_GOAL_POSITION = 116       # 4 bytes
ADDR_PRESENT_CURRENT = 126     # 2 bytes (signed int16; MX-28 = Present Load)
ADDR_PRESENT_POSITION = 132    # 4 bytes (signed int32)
ADDR_PRESENT_VOLTAGE = 144     # 2 bytes (0.1 V/unit)
ADDR_PRESENT_TEMP = 146        # 1 byte (deg C)

SYNC_READ_START = ADDR_PRESENT_CURRENT  # 126
SYNC_READ_LEN = 21                      # 126..146 inclusive

MODEL_NAMES = {321: "MX-106(2.0)", 311: "MX-64(2.0)", 30: "MX-28(2.0)"}


def _to_int32(val: int) -> int:
    val &= 0xFFFFFFFF
    return val - 0x100000000 if val >= 0x80000000 else val


def _to_int16(val: int) -> int:
    val &= 0xFFFF
    return val - 0x10000 if val >= 0x8000 else val


def _u32_bytes(val: int) -> list[int]:
    val &= 0xFFFFFFFF
    return [val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0xFF, (val >> 24) & 0xFF]


class DynamixelBusDriver:
    """Thread-safe DynamixelSDK Protocol 2.0 driver for OpenRB-150."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.connected = False
        self.port = ""
        self._real_port = ""
        self.baudrate = 1000000
        self.online_ids: list[int] = []
        self._modes: dict[int, int] = {}
        self._models: dict[int, int] = {}
        self._port_handler: Any = None
        self._packet_handler: Any = None
        self._sync_read: Any = None
        self._sync_read_err: Any = None
        self._sync_write_pos: Any = None
        self._sdk: Any = None
        self._read_cycle = 0
        self._last_hw_err: dict[int, int] = {}

    def _load_sdk(self) -> Any:
        if self._sdk is None:
            import dynamixel_sdk as sdk  # type: ignore
            self._sdk = sdk
        return self._sdk

    def connect(
        self,
        port: str,
        baudrate: int,
        joints_cfg: list[dict[str, Any]],
        motion_cfg: dict[str, Any],
    ) -> list[int]:
        with self._lock:
            self.disconnect()
            if not port:
                raise RuntimeError("Port serial OpenRB-150 belum dipilih.")
            real_port = os.path.realpath(port) if os.path.exists(port) else port
            if not os.path.exists(real_port):
                raise RuntimeError(f"Port {port} tidak ditemukan. Periksa kabel USB OpenRB-150.")

            sdk = self._load_sdk()
            ph = sdk.PortHandler(real_port)
            pkt = sdk.PacketHandler(2.0)

            if not ph.openPort():
                raise RuntimeError(f"Gagal membuka port serial {port}.")
            if not ph.setBaudRate(int(baudrate)):
                ph.closePort()
                raise RuntimeError(f"Gagal menyetel baudrate {baudrate} bps pada {port}.")

            self._port_handler = ph
            self._packet_handler = pkt
            self.port = port
            self._real_port = real_port
            self.baudrate = int(baudrate)
            self.connected = True
            self._last_hw_err = {}

            # Brief settle for OpenRB-150 USB CDC + DXL power FET
            time.sleep(0.15)
            found = self._scan_and_provision(joints_cfg, motion_cfg)
            self._rebuild_sync_groups(found)
            return found

    def disconnect(self) -> None:
        with self._lock:
            if self._port_handler is not None:
                try:
                    self.estop()
                except Exception:
                    pass
                try:
                    self._port_handler.closePort()
                except Exception:
                    pass
            self._port_handler = None
            self._packet_handler = None
            self._sync_read = None
            self._sync_read_err = None
            self._sync_write_pos = None
            self._real_port = ""
            self.online_ids = []
            self._modes = {}
            self._models = {}
            self.connected = False

    def _provision_servo(
        self,
        sid: int,
        model_num: int,
        j_cfg: dict[str, Any],
        motion_cfg: dict[str, Any],
    ) -> None:
        sdk = self._load_sdk()
        vel = max(5, min(200, int(motion_cfg.get("profile_velocity", 30))))
        acc = max(1, min(100, int(motion_cfg.get("profile_acceleration", 15))))
        cur_106 = max(100, min(1500, int(motion_cfg.get("mx106_goal_current", 750))))
        cur_64 = max(100, min(1200, int(motion_cfg.get("mx64_goal_current", 600))))

        # Force Torque OFF before any EEPROM check/write
        self._packet_handler.write1ByteTxRx(self._port_handler, sid, ADDR_TORQUE_ENABLE, 0)

        cur_mode, m_comm, _ = self._packet_handler.read1ByteTxRx(
            self._port_handler, sid, ADDR_OPERATING_MODE
        )
        desired_mode = int(j_cfg.get("mode", 3))
        # Only MX-106(2.0) [321] and MX-64(2.0) [311] support Mode 5
        if desired_mode == 5 and model_num not in (321, 311):
            desired_mode = 3

        actual_mode = int(cur_mode) if m_comm == sdk.COMM_SUCCESS else 3
        if m_comm == sdk.COMM_SUCCESS and cur_mode != desired_mode:
            w_comm, w_err = self._packet_handler.write1ByteTxRx(
                self._port_handler, sid, ADDR_OPERATING_MODE, desired_mode
            )
            time.sleep(0.03)
            if w_comm == sdk.COMM_SUCCESS and w_err == 0:
                actual_mode = desired_mode
            else:
                re_mode, re_comm, _ = self._packet_handler.read1ByteTxRx(
                    self._port_handler, sid, ADDR_OPERATING_MODE
                )
                if re_comm == sdk.COMM_SUCCESS:
                    actual_mode = int(re_mode)

        self._modes[sid] = actual_mode

        if model_num in (321, 311) and actual_mode == 5:
            goal_cur = cur_106 if model_num == 321 else cur_64
            # Cap EEPROM Current Limit to goal_cur (factory is ~2047/1941 ~6.5-6.9 A)
            lim_now, l_comm, _ = self._packet_handler.read2ByteTxRx(
                self._port_handler, sid, ADDR_CURRENT_LIMIT
            )
            if l_comm == sdk.COMM_SUCCESS and lim_now != goal_cur:
                self._packet_handler.write2ByteTxRx(
                    self._port_handler, sid, ADDR_CURRENT_LIMIT, goal_cur
                )
                time.sleep(0.02)
            self._packet_handler.write2ByteTxRx(
                self._port_handler, sid, ADDR_GOAL_CURRENT, goal_cur
            )

        self._packet_handler.write4ByteTxRx(self._port_handler, sid, ADDR_PROFILE_ACCEL, acc)
        self._packet_handler.write4ByteTxRx(self._port_handler, sid, ADDR_PROFILE_VELOCITY, vel)

    def _scan_and_provision(
        self,
        joints_cfg: list[dict[str, Any]],
        motion_cfg: dict[str, Any],
    ) -> list[int]:
        sdk = self._load_sdk()
        found: list[int] = []
        self._modes = {}
        self._models = {}

        for j in joints_cfg:
            sid = int(j["id"])
            model_num, comm, _ = self._packet_handler.ping(self._port_handler, sid)
            if comm != sdk.COMM_SUCCESS:
                continue
            found.append(sid)
            self._models[sid] = int(model_num)
            self._provision_servo(sid, int(model_num), j, motion_cfg)

        self.online_ids = found
        return list(found)

    def _rebuild_sync_groups(self, ids: list[int]) -> None:
        sdk = self._load_sdk()
        sr = sdk.GroupSyncRead(self._port_handler, self._packet_handler, SYNC_READ_START, SYNC_READ_LEN)
        sr_err = sdk.GroupSyncRead(self._port_handler, self._packet_handler, ADDR_HARDWARE_ERROR, 1)
        sw = sdk.GroupSyncWrite(self._port_handler, self._packet_handler, ADDR_GOAL_POSITION, 4)
        for sid in ids:
            sr.addParam(sid)
            sr_err.addParam(sid)
        self._sync_read = sr
        self._sync_read_err = sr_err
        self._sync_write_pos = sw

    def scan_servos(self, joints_cfg: list[dict[str, Any]], motion_cfg: dict[str, Any] | None = None) -> list[int]:
        with self._lock:
            if not self.connected or self._port_handler is None:
                return []
            if motion_cfg is not None:
                found = self._scan_and_provision(joints_cfg, motion_cfg)
            else:
                sdk = self._load_sdk()
                found = []
                for j in joints_cfg:
                    sid = int(j["id"])
                    model_num, comm, _ = self._packet_handler.ping(self._port_handler, sid)
                    if comm == sdk.COMM_SUCCESS:
                        found.append(sid)
                        self._models[sid] = int(model_num)
                self.online_ids = found
            self._rebuild_sync_groups(found)
            return list(found)

    def sync_read_state(self) -> dict[int, dict[str, Any]]:
        with self._lock:
            if not self.connected or not self.online_ids or self._sync_read is None:
                return {}
            if self._real_port and not os.path.exists(self._real_port):
                raise IOError(f"Perangkat USB {self.port} dicabut.")
            sdk = self._load_sdk()
            comm = self._sync_read.txRxPacket()
            if comm != sdk.COMM_SUCCESS:
                # Single brief retry for transient half-duplex TTL packet glitches
                transient = {
                    getattr(sdk, "COMM_RX_TIMEOUT", -3001),
                    getattr(sdk, "COMM_RX_CORRUPT", -3002),
                }
                if comm in transient and (not self._real_port or os.path.exists(self._real_port)):
                    time.sleep(0.005)
                    comm = self._sync_read.txRxPacket()
            if comm != sdk.COMM_SUCCESS:
                raise IOError(self._packet_handler.getTxRxResult(comm))

            # Poll Hardware Error Status at ~2 Hz (every 10th cycle)
            self._read_cycle += 1
            if self._sync_read_err is not None and (self._read_cycle % 10 == 1):
                if self._sync_read_err.txRxPacket() == sdk.COMM_SUCCESS:
                    for sid in self.online_ids:
                        if self._sync_read_err.isAvailable(sid, ADDR_HARDWARE_ERROR, 1):
                            self._last_hw_err[sid] = int(
                                self._sync_read_err.getData(sid, ADDR_HARDWARE_ERROR, 1)
                            )

            out: dict[int, dict[str, Any]] = {}
            for sid in self.online_ids:
                if not self._sync_read.isAvailable(sid, ADDR_PRESENT_POSITION, 4):
                    continue
                raw_pos = _to_int32(self._sync_read.getData(sid, ADDR_PRESENT_POSITION, 4))
                raw_cur = _to_int16(self._sync_read.getData(sid, ADDR_PRESENT_CURRENT, 2))
                raw_volt = int(self._sync_read.getData(sid, ADDR_PRESENT_VOLTAGE, 2))
                raw_temp = int(self._sync_read.getData(sid, ADDR_PRESENT_TEMP, 1))
                # MX-106/MX-64 current is 3.36 mA/unit; MX-28 has no current sensor
                cur_ma = int(round(raw_cur * 3.36)) if self._models.get(sid) in (321, 311) else 0
                out[sid] = {
                    "online": True,
                    "raw": raw_pos,
                    "voltage_v": round(raw_volt * 0.1, 1),
                    "temp_c": raw_temp,
                    "current_ma": cur_ma,
                    "hw_error": self._last_hw_err.get(sid, 0),
                    "mode": self._modes.get(sid, 3),
                }
            return out

    def sync_write_goals(self, id_to_raw: dict[int, int]) -> None:
        with self._lock:
            if not self.connected or not id_to_raw or self._sync_write_pos is None:
                return
            sdk = self._load_sdk()
            self._sync_write_pos.clearParam()
            added = 0
            for sid, raw in id_to_raw.items():
                if sid in self.online_ids:
                    self._sync_write_pos.addParam(sid, _u32_bytes(int(raw)))
                    added += 1
            if added == 0:
                return
            comm = self._sync_write_pos.txPacket()
            if comm != sdk.COMM_SUCCESS:
                raise IOError(self._packet_handler.getTxRxResult(comm))

    def set_torque(self, enabled: bool, ids: list[int] | None = None) -> None:
        with self._lock:
            if not self.connected or self._port_handler is None:
                return
            sdk = self._load_sdk()
            target = ids if ids is not None else self.online_ids
            val = 1 if enabled else 0
            for sid in target:
                if sid not in self.online_ids:
                    continue
                comm, err = self._packet_handler.write1ByteTxRx(
                    self._port_handler, sid, ADDR_TORQUE_ENABLE, val
                )
                if enabled and (comm != sdk.COMM_SUCCESS or err != 0):
                    # Roll back all torque immediately if any servo refuses Torque ON
                    self.estop()
                    if comm != sdk.COMM_SUCCESS:
                        detail = self._packet_handler.getTxRxResult(comm)
                    else:
                        detail = self._packet_handler.getRxPacketError(err)
                    raise RuntimeError(f"Gagal mengaktifkan Torque pada ID {sid}: {detail}")

    def set_profile_velocity(self, velocity: int) -> None:
        with self._lock:
            if not self.connected or self._port_handler is None:
                return
            vel = max(5, min(200, int(velocity)))
            for sid in self.online_ids:
                self._packet_handler.write4ByteTxRx(
                    self._port_handler, sid, ADDR_PROFILE_VELOCITY, vel
                )

    def estop(self) -> None:
        with self._lock:
            if not self.connected or self._port_handler is None:
                return
            sdk = self._load_sdk()
            all_ids = sorted(set(self.online_ids) | set(range(1, 9)))
            # 1) Atomic GroupSyncWrite Torque=0 (zero status replies -> zero bus collisions)
            sync_ok = False
            try:
                sw_torque = sdk.GroupSyncWrite(
                    self._port_handler, self._packet_handler, ADDR_TORQUE_ENABLE, 1
                )
                for sid in all_ids:
                    sw_torque.addParam(sid, [0])
                comm = sw_torque.txPacket()
                sync_ok = comm == sdk.COMM_SUCCESS
            except Exception:
                sync_ok = False

            # 2) Broadcast Torque=0 fallback (Protocol 2.0 ID 254 never returns a status packet)
            try:
                broadcast_id = getattr(sdk, "BROADCAST_ID", 254)
                self._packet_handler.write1ByteTxOnly(
                    self._port_handler, broadcast_id, ADDR_TORQUE_ENABLE, 0
                )
            except Exception:
                pass

            # 3) If SyncWrite failed, individually verify Torque=0 on online IDs with TxRx (no collision)
            if not sync_ok:
                for sid in list(self.online_ids):
                    try:
                        self._packet_handler.write1ByteTxRx(
                            self._port_handler, sid, ADDR_TORQUE_ENABLE, 0
                        )
                    except Exception:
                        pass

    def reboot_servo(
        self,
        sid: int,
        j_cfg: dict[str, Any] | None = None,
        motion_cfg: dict[str, Any] | None = None,
    ) -> None:
        with self._lock:
            if not self.connected or self._port_handler is None:
                raise RuntimeError("OpenRB-150 belum terhubung.")
            sdk = self._load_sdk()
            sid_int = int(sid)
            comm, err = self._packet_handler.reboot(self._port_handler, sid_int)
            if comm != sdk.COMM_SUCCESS:
                raise RuntimeError(f"Gagal reboot ID {sid_int}: {self._packet_handler.getTxRxResult(comm)}")
            if err != 0:
                raise RuntimeError(f"Reboot ID {sid_int} error: {self._packet_handler.getRxPacketError(err)}")
            self._last_hw_err[sid_int] = 0
            time.sleep(0.35)
            # Critical safety: re-apply Mode 5 / Goal Current / Profile Velocity & Accel
            # because DYNAMIXEL reboot resets RAM Profile Velocity=0 (MAX SPEED!)
            if j_cfg is not None and motion_cfg is not None:
                model_num, p_comm, _ = self._packet_handler.ping(self._port_handler, sid_int)
                if p_comm == sdk.COMM_SUCCESS:
                    self._models[sid_int] = int(model_num)
                    self._provision_servo(sid_int, int(model_num), j_cfg, motion_cfg)
                elif sid_int in self._models:
                    self._provision_servo(sid_int, self._models[sid_int], j_cfg, motion_cfg)
