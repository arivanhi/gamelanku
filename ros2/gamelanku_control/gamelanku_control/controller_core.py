"""Core state machine and safety interlocks for Gamelanku 8-DOF robot.

Pure Python (no rclpy dependency) so all safety invariants are unit-tested
deterministically without requiring a ROS 2 runtime or physical servos.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any

from .audio_monitor import AlsaLevelMonitor
from .config_store import (
    clamp,
    is_raw_in_single_turn,
    load_hardware_config,
    save_hardware_config,
    servo_raw_to_urdf_rad,
    urdf_rad_to_servo_raw,
)


def _sample_clip(clip: dict[str, Any], t_s: float) -> list[float]:
    kfs = clip.get("keyframes") or []
    if not kfs:
        return [0.0] * 8
    if t_s <= kfs[0]["time_s"]:
        return list(kfs[0]["positions"])
    if t_s >= kfs[-1]["time_s"]:
        return list(kfs[-1]["positions"])
    for i in range(len(kfs) - 1):
        a, b = kfs[i], kfs[i + 1]
        if a["time_s"] <= t_s <= b["time_s"]:
            dt = max(1e-6, b["time_s"] - a["time_s"])
            u = (t_s - a["time_s"]) / dt
            # Smooth quintic blend
            s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            return [pa + (pb - pa) * s for pa, pb in zip(a["positions"], b["positions"])]
    return list(kfs[-1]["positions"])


class RobotControllerCore:
    def __init__(
        self,
        config_path: str | None = None,
        driver: Any = None,
        audio_monitor: AlsaLevelMonitor | None = None,
        demo_clip: dict[str, Any] | None = None,
        ready_pose: dict[str, float] | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self._config_path = config_path
        self._cfg = load_hardware_config(config_path)
        self._driver = driver
        self._audio = audio_monitor or AlsaLevelMonitor()
        self._demo_clip = demo_clip
        self._ready_pose = ready_pose or {}

        self._joint_order: list[str] = [j["urdf_name"] for j in self._cfg["joints"]]
        self._joints_by_name: dict[str, dict[str, Any]] = {
            j["urdf_name"]: j for j in self._cfg["joints"]
        }
        self._joints_by_id: dict[int, dict[str, Any]] = {
            int(j["id"]): j for j in self._cfg["joints"]
        }

        # Safe startup invariants
        self._mode: str = "sim"
        self._torque_enabled: bool = False
        self._estop_active: bool = False
        self._demo_running: bool = False
        self._demo_elapsed: float = 0.0
        self._last_error: str = ""
        self._last_info: str = "Siap (Mode Simulasi)"

        self._sim_current: dict[str, float] = {n: 0.0 for n in self._joint_order}
        self._sim_target: dict[str, float] = {n: 0.0 for n in self._joint_order}
        self._live_target_raw: dict[int, int] = {}
        self._live_dirty: bool = False

        self._online_ids: set[int] = set()
        self._servo_telemetry: dict[int, dict[str, Any]] = {
            int(j["id"]): self._blank_servo_status(j) for j in self._cfg["joints"]
        }

        # Dobot-style Teach playback state
        self._pb_running: bool = False
        self._pb_paused: bool = False
        self._pb_loop: bool = False
        self._pb_program_id: str = ""
        self._pb_points: list[dict[str, Any]] = []
        self._pb_index: int = 0
        self._pb_phase: str = "idle"  # idle | moving | dwelling
        self._pb_phase_elapsed: float = 0.0
        self._pb_target_rad: dict[str, float] = {}
        self._pb_active_ids: list[int] = []
        self._hw_velocity_overridden: bool = False

    def _restore_default_velocity_locked(self) -> None:
        if not self._hw_velocity_overridden:
            return
        self._hw_velocity_overridden = False
        if self._driver is not None and getattr(self._driver, "connected", False):
            try:
                self._driver.set_profile_velocity(int(self._cfg["motion"]["profile_velocity"]))
            except Exception:
                pass

    def _abort_playback_locked(self) -> None:
        self._pb_running = False
        self._pb_paused = False
        self._pb_loop = False
        self._pb_phase = "idle"
        self._pb_phase_elapsed = 0.0
        self._pb_points = []
        self._pb_index = 0
        self._pb_target_rad = {}
        self._pb_active_ids = []
        self._restore_default_velocity_locked()

    def _hold_live_current_locked(self) -> None:
        if self._mode == "live" and self._torque_enabled:
            self._live_target_raw = {}
            for sid in sorted(self._online_ids):
                tel = self._servo_telemetry.get(sid, {})
                raw = tel.get("raw")
                if tel.get("online") and raw is not None and not tel.get("wrapped"):
                    self._live_target_raw[sid] = int(raw)
                    j = self._joints_by_id[sid]
                    urdf_rad, _ = servo_raw_to_urdf_rad(j, int(raw))
                    self._sim_target[j["urdf_name"]] = urdf_rad
            self._live_dirty = bool(self._live_target_raw)
        elif self._mode == "sim":
            for n in self._joint_order:
                self._sim_target[n] = self._sim_current[n]

    def _command_waypoint_locked(self, point: dict[str, Any]) -> tuple[bool, str]:
        if self._estop_active:
            return False, "E-Stop aktif."
        joints_map = point.get("joints_rad")
        if not isinstance(joints_map, dict):
            return False, "Data sudut titik teaching tidak valid."
        default_vel = int(self._cfg["motion"]["profile_velocity"])
        try:
            spd_f = float(point.get("speed", default_vel))
            speed = int(clamp(round(spd_f), 10, 120)) if math.isfinite(spd_f) else default_vel
        except (TypeError, ValueError, OverflowError):
            speed = default_vel

        if self._mode == "sim":
            self._demo_running = False
            self._pb_target_rad = {}
            for n in self._joint_order:
                j = self._joints_by_name[n]
                raw_val = joints_map.get(n, self._sim_current[n])
                try:
                    p_val = float(raw_val)
                except (TypeError, ValueError):
                    p_val = self._sim_current[n]
                if not math.isfinite(p_val):
                    p_val = self._sim_current[n]
                _, clamped_rad, _ = urdf_rad_to_servo_raw(j, p_val, live=False)
                self._sim_target[n] = clamped_rad
                self._pb_target_rad[n] = clamped_rad
            self._pb_active_ids = []
            return True, ""

        # Live mode requires armed torque and connected bus
        if not self._torque_enabled:
            return False, "Nyalakan Torque terlebih dahulu untuk menggerakkan robot fisik ke titik teaching."
        if self._driver is None or not getattr(self._driver, "connected", False):
            return False, "OpenRB-150 tidak terhubung."
        if not self._online_ids:
            return False, "Tidak ada servo online."

        if speed != default_vel:
            try:
                self._driver.set_profile_velocity(speed)
                self._hw_velocity_overridden = True
            except Exception:
                pass
        else:
            self._restore_default_velocity_locked()

        self._pb_target_rad = {}
        active_ids: list[int] = []
        for n in self._joint_order:
            j = self._joints_by_name[n]
            sid = int(j["id"])
            if sid not in self._online_ids:
                self._live_target_raw.pop(sid, None)
                continue
            tel = self._servo_telemetry.get(sid, {})
            if not tel.get("online") or tel.get("wrapped") or int(tel.get("hw_error") or 0) != 0:
                self._live_target_raw.pop(sid, None)
                continue
            raw_val = joints_map.get(n, self._sim_current[n])
            try:
                p_val = float(raw_val)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(p_val):
                continue
            raw, clamped_rad, _ = urdf_rad_to_servo_raw(j, p_val, live=True)
            self._live_target_raw[sid] = raw
            self._sim_target[n] = clamped_rad
            self._pb_target_rad[n] = clamped_rad
            active_ids.append(sid)
            self._live_dirty = True

        if not active_ids:
            return False, "Tidak ada servo online/bebas-wrap/bebas-error yang dapat digerakkan."
        self._pb_active_ids = active_ids
        return True, ""

    def _step_playback_locked(self, dt: float) -> None:
        if not self._pb_running or self._pb_paused or not self._pb_points:
            return
        if self._estop_active or (self._mode == "live" and not self._torque_enabled):
            self._abort_playback_locked()
            return
        if not (0 <= self._pb_index < len(self._pb_points)):
            self._abort_playback_locked()
            return

        # Live fault guard: abort playback immediately if any active servo reports hw_error, wrap, or goes offline
        if self._mode == "live":
            for sid in self._pb_active_ids:
                tel = self._servo_telemetry.get(sid, {})
                if not tel.get("online"):
                    self._abort_playback_locked()
                    self._hold_live_current_locked()
                    self._last_error = f"Playback dihentikan: servo ID {sid} offline di tengah gerakan."
                    return
                if tel.get("wrapped"):
                    self._abort_playback_locked()
                    self._hold_live_current_locked()
                    self._last_error = f"Playback dihentikan: servo ID {sid} mengalami multi-turn wrap."
                    return
                if int(tel.get("hw_error") or 0) != 0:
                    self._abort_playback_locked()
                    self._hold_live_current_locked()
                    self._last_error = f"Playback dihentikan: Hardware Error ({tel.get('hw_error')}) pada servo ID {sid}."
                    return

        pt = self._pb_points[self._pb_index]
        self._pb_phase_elapsed += dt

        if self._pb_phase == "moving":
            if self._mode == "sim":
                arrived = all(
                    abs(self._sim_current[n] - self._pb_target_rad.get(n, self._sim_current[n])) <= 0.025
                    for n in self._joint_order
                )
                timed_out = self._pb_phase_elapsed >= 6.0
            else:
                max_err = max(
                    (
                        abs(
                            self._sim_current[self._joints_by_id[sid]["urdf_name"]]
                            - self._pb_target_rad.get(self._joints_by_id[sid]["urdf_name"], 0.0)
                        )
                        for sid in self._pb_active_ids
                        if sid in self._joints_by_id
                    ),
                    default=0.0,
                )
                arrived = max_err <= 0.045
                timed_out = self._pb_phase_elapsed >= 6.0
                if timed_out and max_err > 0.15:
                    self._abort_playback_locked()
                    self._hold_live_current_locked()
                    self._last_error = f"Playback dihentikan: lengan tidak mencapai titik '{pt.get('name', '')}' dalam 6 detik (kemungkinan macet/terhalang)."
                    return
            if arrived or timed_out:
                self._pb_phase = "dwelling"
                self._pb_phase_elapsed = 0.0
            return

        if self._pb_phase == "dwelling":
            try:
                d_ms = float(pt.get("delay_ms", 350))
                dwell_s = max(0.0, min(30.0, d_ms / 1000.0)) if math.isfinite(d_ms) else 0.35
            except (TypeError, ValueError, OverflowError):
                dwell_s = 0.35
            if self._pb_phase_elapsed < dwell_s:
                return
            next_idx = self._pb_index + 1
            if next_idx >= len(self._pb_points):
                if self._pb_loop:
                    next_idx = 0
                else:
                    self._abort_playback_locked()
                    self._last_info = "Playback Teaching selesai."
                    return
            next_pt = self._pb_points[next_idx]
            ok, err = self._command_waypoint_locked(next_pt)
            if not ok:
                self._abort_playback_locked()
                self._last_error = err
                return
            self._pb_index = next_idx
            self._pb_phase = "moving"
            self._pb_phase_elapsed = 0.0
            self._last_info = f"Teaching [{next_idx + 1}/{len(self._pb_points)}]: {next_pt.get('name', '')}"

    def _blank_servo_status(self, j: dict[str, Any]) -> dict[str, Any]:
        return {
            "id": int(j["id"]),
            "urdf_name": j["urdf_name"],
            "label": j["label"],
            "arm": j["arm"],
            "model": j["model"],
            "mode": int(j["mode"]),
            "online": False,
            "raw": None,
            "servo_deg": None,
            "urdf_deg": 0.0,
            "voltage_v": None,
            "temp_c": None,
            "current_ma": None,
            "hw_error": 0,
            "wrapped": False,
        }

    def _refresh_joint_maps(self) -> None:
        self._joint_order = [j["urdf_name"] for j in self._cfg["joints"]]
        self._joints_by_name = {j["urdf_name"]: j for j in self._cfg["joints"]}
        self._joints_by_id = {int(j["id"]): j for j in self._cfg["joints"]}

    def _handle_bus_fault_locked(self, msg: str) -> None:
        self._abort_playback_locked()
        self._last_error = msg
        self._torque_enabled = False
        self._live_dirty = False
        self._online_ids = set()
        for j in self._cfg["joints"]:
            self._servo_telemetry[int(j["id"])] = self._blank_servo_status(j)
        if self._driver is not None:
            try:
                self._driver.disconnect()
            except Exception:
                pass

    def _save_partial_config_locked(self, mutate_fn: Any) -> None:
        disk_cfg = load_hardware_config(self._config_path)
        mutate_fn(disk_cfg)
        self._cfg = save_hardware_config(disk_cfg, self._config_path)
        self._refresh_joint_maps()

    def _poll_live_bus_locked(self) -> None:
        if self._driver is None or not getattr(self._driver, "connected", False):
            return
        try:
            states = self._driver.sync_read_state()
        except Exception as exc:
            # Review Focus #5: hot-unplug mid-live fails safe without crashing
            self._handle_bus_fault_locked(f"Koneksi OpenRB-150 terputus: {exc}")
            return

        seen: set[int] = set()
        for sid, data in states.items():
            j = self._joints_by_id.get(int(sid))
            if not j:
                continue
            seen.add(int(sid))
            raw = int(data["raw"])
            wrapped = not is_raw_in_single_turn(raw)
            urdf_rad, servo_deg = servo_raw_to_urdf_rad(j, raw)
            self._servo_telemetry[int(sid)] = {
                "id": int(sid),
                "urdf_name": j["urdf_name"],
                "label": j["label"],
                "arm": j["arm"],
                "model": j["model"],
                "mode": int(data.get("mode", j["mode"])),
                "online": True,
                "raw": raw,
                "servo_deg": round(servo_deg, 2),
                "urdf_deg": round(math.degrees(urdf_rad), 2),
                "voltage_v": data.get("voltage_v"),
                "temp_c": data.get("temp_c"),
                "current_ma": data.get("current_ma"),
                "hw_error": int(data.get("hw_error", 0)),
                "wrapped": wrapped,
            }
            if self._mode == "live" and not wrapped:
                self._sim_current[j["urdf_name"]] = urdf_rad
                if not self._torque_enabled:
                    self._sim_target[j["urdf_name"]] = urdf_rad

        for sid, j in self._joints_by_id.items():
            if sid not in seen:
                self._servo_telemetry[sid]["online"] = False
                self._live_target_raw.pop(sid, None)
            elif self._servo_telemetry[sid].get("wrapped"):
                self._live_target_raw.pop(sid, None)

    def step(self, dt_s: float) -> None:
        dt = max(0.005, min(0.2, float(dt_s)))
        with self._lock:
            if self._driver is not None and getattr(self._driver, "connected", False):
                self._poll_live_bus_locked()

            if self._mode == "sim":
                if self._demo_running and self._demo_clip:
                    self._demo_elapsed += dt
                    dur = float(self._demo_clip.get("duration_s", 1.0))
                    if self._demo_elapsed > dur + 1.0:
                        self._demo_elapsed = 0.0
                    clip_names = self._demo_clip.get("joint_names", self._joint_order)
                    vals = _sample_clip(self._demo_clip, min(self._demo_elapsed, dur))
                    for n, v in zip(clip_names, vals):
                        if n in self._sim_current:
                            self._sim_current[n] = v
                            self._sim_target[n] = v
                else:
                    # Smooth simulation slew rate (~2.2 rad/s)
                    max_step = 2.2 * dt
                    for n in self._joint_order:
                        cur = self._sim_current[n]
                        tgt = self._sim_target[n]
                        diff = tgt - cur
                        if abs(diff) <= max_step:
                            self._sim_current[n] = tgt
                        else:
                            self._sim_current[n] = cur + math.copysign(max_step, diff)
                self._step_playback_locked(dt)
            else:
                self._step_playback_locked(dt)
                # Live mode: write goals only when armed, no E-Stop, and new targets pending
                if (
                    self._torque_enabled
                    and not self._estop_active
                    and self._live_dirty
                    and self._driver is not None
                    and getattr(self._driver, "connected", False)
                ):
                    try:
                        self._driver.sync_write_goals(self._live_target_raw)
                        self._live_dirty = False
                    except Exception as exc:
                        self._handle_bus_fault_locked(f"Gagal kirim perintah servo: {exc}")

    def handle_joint_cmd(self, names: list[str], positions: list[float]) -> None:
        with self._lock:
            if self._estop_active:
                return
            if self._pb_running:
                self._abort_playback_locked()
                self._hold_live_current_locked()
            else:
                self._restore_default_velocity_locked()
            if self._mode == "sim":
                self._demo_running = False
                for n, p in zip(names, positions):
                    j = self._joints_by_name.get(n)
                    if not j:
                        continue
                    try:
                        p_val = float(p)
                    except (TypeError, ValueError):
                        continue
                    if not math.isfinite(p_val):
                        continue
                    _, clamped_rad, _ = urdf_rad_to_servo_raw(j, p_val, live=False)
                    self._sim_target[n] = clamped_rad
                return

            # Live mode
            if not self._torque_enabled:
                return
            for n, p in zip(names, positions):
                j = self._joints_by_name.get(n)
                if not j:
                    continue
                try:
                    p_val = float(p)
                except (TypeError, ValueError):
                    continue
                if not math.isfinite(p_val):
                    continue
                sid = int(j["id"])
                if sid not in self._online_ids:
                    continue
                tel = self._servo_telemetry.get(sid, {})
                if not tel.get("online") or tel.get("wrapped"):
                    continue
                raw, clamped_rad, _ = urdf_rad_to_servo_raw(j, p_val, live=True)
                self._live_target_raw[sid] = raw
                self._sim_target[n] = clamped_rad
                self._live_dirty = True

    def handle_control_cmd(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(payload, dict):
            return {"ok": False, "error": "Payload perintah tidak valid."}
        cmd = str(payload.get("cmd", "")).strip()

        with self._lock:
            if cmd == "estop":
                self._abort_playback_locked()
                self._demo_running = False
                self._torque_enabled = False
                self._estop_active = True
                self._live_dirty = False
                if self._driver is not None and getattr(self._driver, "connected", False):
                    try:
                        self._driver.estop()
                    except Exception:
                        pass
                self._last_info = "E-STOP AKTIF: Torsi seluruh servo diputus."
                return {"ok": True, "message": self._last_info}

            if cmd == "clear_estop":
                self._estop_active = False
                self._torque_enabled = False
                self._last_info = "E-Stop dilepas (Torque tetap OFF — nyalakan manual bila aman)."
                return {"ok": True, "message": self._last_info}

            if cmd == "reload_config":
                self._cfg = load_hardware_config(self._config_path)
                self._refresh_joint_maps()
                return {"ok": True, "message": "Konfigurasi dimuat ulang."}

            if cmd == "connect_openrb":
                self._abort_playback_locked()
                if self._driver is None:
                    return {"ok": False, "error": "Driver Dynamixel tidak tersedia."}
                port = str(payload.get("port") or self._cfg["openrb"].get("port") or "").strip()
                try:
                    baud = int(payload.get("baudrate") or self._cfg["openrb"].get("baudrate") or 1000000)
                except (TypeError, ValueError):
                    return {"ok": False, "error": "Baudrate tidak valid."}
                if baud not in (57600, 115200, 1000000):
                    return {"ok": False, "error": "Baudrate OpenRB-150 harus 57600, 115200, atau 1000000 bps."}
                self._torque_enabled = False
                self._live_dirty = False
                try:
                    found = self._driver.connect(port, baud, self._cfg["joints"], self._cfg["motion"])
                except Exception as exc:
                    self._last_error = str(exc)
                    return {"ok": False, "error": str(exc)}
                self._online_ids = set(int(x) for x in found)
                self._save_partial_config_locked(
                    lambda c: c["openrb"].update({"port": port, "baudrate": baud})
                )
                self._last_error = ""
                for j in self._cfg["joints"]:
                    sid = int(j["id"])
                    if sid not in self._online_ids:
                        self._servo_telemetry[sid] = self._blank_servo_status(j)
                self._poll_live_bus_locked()
                self._last_info = f"OpenRB terhubung di {port} ({baud} bps). Servo online: {sorted(self._online_ids)}."
                return {"ok": True, "online_ids": sorted(self._online_ids), "message": self._last_info}

            if cmd == "disconnect_openrb":
                self._abort_playback_locked()
                self._torque_enabled = False
                self._live_dirty = False
                if self._mode == "live":
                    self._mode = "sim"
                if self._driver is not None:
                    self._driver.disconnect()
                self._online_ids = set()
                for j in self._cfg["joints"]:
                    self._servo_telemetry[int(j["id"])] = self._blank_servo_status(j)
                self._last_info = "Koneksi OpenRB-150 diputus."
                return {"ok": True, "message": self._last_info}

            if cmd == "scan_servos":
                if self._driver is None or not getattr(self._driver, "connected", False):
                    return {"ok": False, "error": "Hubungkan OpenRB-150 terlebih dahulu sebelum scan servo."}
                if self._torque_enabled:
                    return {"ok": False, "error": "Matikan Torque terlebih dahulu sebelum scan servo."}
                try:
                    found = self._driver.scan_servos(self._cfg["joints"], self._cfg["motion"])
                except Exception as exc:
                    self._last_error = str(exc)
                    return {"ok": False, "error": str(exc)}
                self._online_ids = set(int(x) for x in found)
                for j in self._cfg["joints"]:
                    sid = int(j["id"])
                    if sid not in self._online_ids:
                        self._servo_telemetry[sid] = self._blank_servo_status(j)
                self._poll_live_bus_locked()
                self._last_info = f"Scan selesai: {len(self._online_ids)}/8 servo online ({sorted(self._online_ids)})."
                return {"ok": True, "online_ids": sorted(self._online_ids), "message": self._last_info}

            if cmd == "set_mode":
                new_mode = str(payload.get("mode", "sim")).strip().lower()
                if new_mode not in ("sim", "live"):
                    return {"ok": False, "error": "Mode harus 'sim' atau 'live'."}
                if new_mode == self._mode:
                    return {"ok": True, "mode": self._mode}
                if new_mode == "sim":
                    self._abort_playback_locked()
                    # Review Focus #4: cut torque safely when leaving live mode
                    if self._torque_enabled and self._driver is not None:
                        try:
                            self._driver.set_torque(False)
                        except Exception:
                            pass
                    self._torque_enabled = False
                    self._live_dirty = False
                    self._mode = "sim"
                    self._last_info = "Beralih ke Mode Simulasi (Torque OFF)."
                    return {"ok": True, "mode": "sim", "message": self._last_info}
                # Switching sim -> live
                if self._driver is None or not getattr(self._driver, "connected", False):
                    return {"ok": False, "error": "OpenRB-150 belum terhubung. Pilih & hubungkan port USB di tab Perangkat."}
                if not self._online_ids:
                    return {"ok": False, "error": "Tidak ada servo yang terdeteksi online (ID 1–8)."}
                self._abort_playback_locked()
                self._demo_running = False
                self._torque_enabled = False
                self._live_dirty = False
                self._mode = "live"
                self._poll_live_bus_locked()
                self._last_info = f"Mode Live aktif ({len(self._online_ids)}/8 servo online, Torque masih OFF)."
                return {"ok": True, "mode": "live", "message": self._last_info}

            if cmd == "set_torque":
                enabled = bool(payload.get("enabled", False))
                if not enabled:
                    self._abort_playback_locked()
                    if self._driver is not None and getattr(self._driver, "connected", False):
                        try:
                            self._driver.set_torque(False)
                        except Exception:
                            pass
                    self._torque_enabled = False
                    self._live_dirty = False
                    self._last_info = "Torque dimatikan (bebas digerakkan manual)."
                    return {"ok": True, "torque_enabled": False, "message": self._last_info}

                # Turning Torque ON
                if self._estop_active:
                    return {"ok": False, "error": "E-Stop masih aktif. Tekan Reset E-Stop terlebih dahulu."}
                if self._mode != "live":
                    return {"ok": False, "error": "Pindah ke Mode Live terlebih dahulu untuk menyalakan Torque."}
                if self._driver is None or not getattr(self._driver, "connected", False):
                    return {"ok": False, "error": "OpenRB-150 tidak terhubung."}
                if not self._online_ids:
                    return {"ok": False, "error": "Tidak ada servo online."}

                # Read fresh encoder state before arming!
                self._poll_live_bus_locked()
                if not getattr(self._driver, "connected", False):
                    return {"ok": False, "error": self._last_error or "Koneksi OpenRB-150 terputus."}

                # Verify fresh online status & position for each servo before arming
                armable_ids = [
                    sid for sid in sorted(self._online_ids)
                    if self._servo_telemetry.get(sid, {}).get("online")
                    and self._servo_telemetry.get(sid, {}).get("raw") is not None
                ]
                if not armable_ids:
                    msg = "Tidak ada servo yang merespons pembacaan posisi segar. Coba Scan ulang."
                    self._last_error = msg
                    return {"ok": False, "error": msg}

                hw_err_ids = [
                    sid for sid in armable_ids
                    if int(self._servo_telemetry.get(sid, {}).get("hw_error") or 0) != 0
                ]
                if hw_err_ids:
                    msg = f"Hardware Error aktif pada servo ID {hw_err_ids}. Tekan Reboot pada tab Status Servo dulu!"
                    self._last_error = msg
                    return {"ok": False, "error": msg}

                # Review Focus #1: reject Torque ON if any online servo is multi-turn wrapped!
                wrapped_ids = [
                    sid for sid in armable_ids
                    if self._servo_telemetry.get(sid, {}).get("wrapped")
                ]
                if wrapped_ids:
                    msg = f"Multi-turn wrap terdeteksi pada ID {wrapped_ids} (di luar 0–4095). Reboot/luruskan poros dulu!"
                    self._last_error = msg
                    return {"ok": False, "error": msg}

                # Pre-sync targets to current encoder positions so arms NEVER jerk on Torque ON
                self._live_target_raw = {}
                for sid in armable_ids:
                    raw = int(self._servo_telemetry[sid]["raw"])
                    self._live_target_raw[sid] = raw
                    j = self._joints_by_id[sid]
                    urdf_rad, _ = servo_raw_to_urdf_rad(j, raw)
                    self._sim_target[j["urdf_name"]] = urdf_rad
                    self._sim_current[j["urdf_name"]] = urdf_rad

                try:
                    self._driver.set_torque(True, ids=armable_ids)
                    self._driver.sync_write_goals(self._live_target_raw)
                except Exception as exc:
                    self._torque_enabled = False
                    self._live_dirty = False
                    try:
                        self._driver.estop()
                    except Exception:
                        pass
                    msg = f"Gagal menyalakan Torque (dibatalkan demi keamanan): {exc}"
                    self._last_error = msg
                    return {"ok": False, "error": msg}

                self._live_dirty = False
                self._torque_enabled = True
                self._last_error = ""
                self._last_info = f"Torque ON untuk servo ID {armable_ids}."
                return {"ok": True, "torque_enabled": True, "message": self._last_info}

            if cmd == "reboot_servo":
                if self._torque_enabled:
                    return {"ok": False, "error": "Matikan Torque terlebih dahulu sebelum reboot servo."}
                if self._driver is None or not getattr(self._driver, "connected", False):
                    return {"ok": False, "error": "OpenRB-150 belum terhubung."}
                try:
                    sid = int(payload.get("id", 0))
                except (TypeError, ValueError):
                    return {"ok": False, "error": "ID servo harus berupa angka."}
                if sid not in self._joints_by_id:
                    return {"ok": False, "error": f"ID servo tidak valid: {sid}."}
                try:
                    self._driver.reboot_servo(
                        sid,
                        j_cfg=self._joints_by_id[sid],
                        motion_cfg=self._cfg["motion"],
                    )
                    self._poll_live_bus_locked()
                except Exception as exc:
                    self._last_error = str(exc)
                    return {"ok": False, "error": str(exc)}
                self._last_info = f"Servo ID {sid} berhasil di-reboot & dikonfigurasi ulang (Mode 5/profil aman)."
                return {"ok": True, "message": self._last_info}

            if cmd == "set_speed":
                try:
                    raw_vel = int(payload.get("profile_velocity", 30))
                except (TypeError, ValueError):
                    return {"ok": False, "error": "Nilai kecepatan profil tidak valid."}
                vel = int(clamp(raw_vel, 10, 120))
                self._save_partial_config_locked(
                    lambda c: c["motion"].update({"profile_velocity": vel})
                )
                if self._driver is not None and getattr(self._driver, "connected", False):
                    try:
                        self._driver.set_profile_velocity(vel)
                    except Exception:
                        pass
                return {"ok": True, "profile_velocity": vel}

            if cmd == "go_pose":
                pose = str(payload.get("pose", "home")).strip().lower()
                if self._estop_active:
                    return {"ok": False, "error": "E-Stop aktif."}
                if pose == "ready":
                    if self._mode == "live":
                        return {"ok": False, "error": "Pose Ready dikunci khusus Mode Simulasi sampai posisi saron riil dikalibrasi."}
                    self._abort_playback_locked()
                    self._demo_running = False
                    for n in self._joint_order:
                        val = float(self._ready_pose.get(n, 0.0))
                        _, clamped_rad, _ = urdf_rad_to_servo_raw(self._joints_by_name[n], val, live=False)
                        self._sim_target[n] = clamped_rad
                    self._last_info = "Menuju pose Ready (Simulasi)."
                    return {"ok": True, "message": self._last_info}

                if pose == "home":
                    if self._mode == "live" and not self._torque_enabled:
                        return {"ok": False, "error": "Nyalakan Torque terlebih dahulu untuk menggerakkan ke posisi Home."}
                    self._abort_playback_locked()
                    self._restore_default_velocity_locked()
                    self._demo_running = False
                    self.handle_joint_cmd(self._joint_order, [0.0] * len(self._joint_order))
                    self._last_info = "Menuju posisi Home (θ₀)."
                    return {"ok": True, "message": self._last_info}

                return {"ok": False, "error": f"Pose tidak dikenal: {pose}."}

            if cmd == "demo":
                action = str(payload.get("action", "stop")).strip().lower()
                if action == "start":
                    if self._estop_active:
                        return {"ok": False, "error": "E-Stop aktif."}
                    if self._mode == "live":
                        return {"ok": False, "error": "Demo 3D dikunci khusus Mode Simulasi demi keamanan lengan fisik."}
                    if not self._demo_clip:
                        return {"ok": False, "error": "File demo_motion.json tidak ditemukan."}
                    self._abort_playback_locked()
                    self._demo_running = True
                    self._demo_elapsed = 0.0
                    self._last_info = "Memutar Demo 3D (Mode Simulasi)."
                    return {"ok": True, "demo_running": True, "message": self._last_info}
                self._demo_running = False
                self._last_info = "Demo 3D dihentikan."
                return {"ok": True, "demo_running": False, "message": self._last_info}

            if cmd == "teach_move_to":
                pt = payload.get("point")
                if not isinstance(pt, dict):
                    return {"ok": False, "error": "Data titik teaching tidak valid."}
                self._abort_playback_locked()
                ok, err = self._command_waypoint_locked(pt)
                if not ok:
                    return {"ok": False, "error": err}
                pt_name = str(pt.get("name") or "Titik")
                self._last_error = ""
                self._last_info = f"Menuju titik teaching: {pt_name}."
                return {"ok": True, "message": self._last_info}

            if cmd == "teach_play":
                if self._estop_active:
                    return {"ok": False, "error": "E-Stop aktif."}
                pts = payload.get("points")
                if not isinstance(pts, list) or not pts:
                    return {"ok": False, "error": "Daftar titik program teaching masih kosong."}
                clean_pts = [p for p in pts[:200] if isinstance(p, dict) and isinstance(p.get("joints_rad"), dict)]
                if not clean_pts:
                    return {"ok": False, "error": "Tidak ada titik valid untuk diputar."}
                try:
                    start_idx = int(payload.get("start_index", 0))
                except (TypeError, ValueError):
                    start_idx = 0
                start_idx = max(0, min(len(clean_pts) - 1, start_idx))
                loop = bool(payload.get("loop", False))
                prog_id = str(payload.get("program_id") or "")

                self._abort_playback_locked()
                ok, err = self._command_waypoint_locked(clean_pts[start_idx])
                if not ok:
                    return {"ok": False, "error": err}
                self._pb_running = True
                self._pb_paused = False
                self._pb_loop = loop
                self._pb_program_id = prog_id
                self._pb_points = clean_pts
                self._pb_index = start_idx
                self._pb_phase = "moving"
                self._pb_phase_elapsed = 0.0
                self._last_error = ""
                self._last_info = f"Memutar Teaching [{start_idx + 1}/{len(clean_pts)}]: {clean_pts[start_idx].get('name', '')}"
                return {"ok": True, "message": self._last_info}

            if cmd == "teach_pause":
                if not self._pb_running:
                    return {"ok": True, "message": "Playback tidak sedang berjalan."}
                self._pb_paused = True
                self._hold_live_current_locked()
                self._last_info = "Playback Teaching dijeda."
                return {"ok": True, "message": self._last_info}

            if cmd == "teach_resume":
                if not self._pb_running or not self._pb_paused:
                    return {"ok": False, "error": "Tidak ada playback yang dijeda."}
                if self._estop_active:
                    return {"ok": False, "error": "E-Stop aktif."}
                pt = self._pb_points[self._pb_index]
                ok, err = self._command_waypoint_locked(pt)
                if not ok:
                    self._abort_playback_locked()
                    return {"ok": False, "error": err}
                self._pb_paused = False
                self._pb_phase = "moving"
                self._pb_phase_elapsed = 0.0
                self._last_info = f"Melanjutkan Teaching: {pt.get('name', '')}"
                return {"ok": True, "message": self._last_info}

            if cmd == "teach_stop":
                if self._pb_running:
                    self._abort_playback_locked()
                    self._hold_live_current_locked()
                self._last_info = "Playback Teaching dihentikan."
                return {"ok": True, "message": self._last_info}

            if cmd == "audio_monitor":
                enabled = bool(payload.get("enabled", False))
                if not enabled:
                    st = self._audio.stop()
                    return {"ok": True, "audio": st}
                dev = str(payload.get("device") or self._cfg["audio"].get("capture_device") or "").strip()
                rate = int(self._cfg["audio"].get("sample_rate", 48000))
                st = self._audio.start(dev, sample_rate=rate)
                return {"ok": bool(st.get("active")), "audio": st, "error": st.get("error", "")}

            return {"ok": False, "error": f"Perintah tidak dikenal: {cmd}"}

    def get_joint_state(self) -> tuple[list[str], list[float]]:
        with self._lock:
            return list(self._joint_order), [float(self._sim_current[n]) for n in self._joint_order]

    def get_status_dict(self) -> dict[str, Any]:
        with self._lock:
            servos = [dict(self._servo_telemetry[int(j["id"])]) for j in self._cfg["joints"]]
            # Update sim degrees when in simulation mode for clean UI readout
            if self._mode == "sim":
                for s in servos:
                    s["urdf_deg"] = round(math.degrees(self._sim_current[s["urdf_name"]]), 1)
            return {
                "ros_node_alive": True,
                "mode": self._mode,
                "torque_enabled": self._torque_enabled,
                "estop_active": self._estop_active,
                "demo_running": self._demo_running,
                "openrb_connected": bool(self._driver is not None and getattr(self._driver, "connected", False)),
                "openrb_port": getattr(self._driver, "port", "") if self._driver else "",
                "openrb_baudrate": getattr(self._driver, "baudrate", self._cfg["openrb"]["baudrate"]) if self._driver else 1000000,
                "online_ids": sorted(self._online_ids),
                "profile_velocity": int(self._cfg["motion"]["profile_velocity"]),
                "servos": servos,
                "audio": self._audio.get_level(),
                "playback": {
                    "running": self._pb_running,
                    "paused": self._pb_paused,
                    "loop": self._pb_loop,
                    "program_id": self._pb_program_id,
                    "current_index": self._pb_index if self._pb_running else -1,
                    "total_steps": len(self._pb_points) if self._pb_running else 0,
                    "current_name": (
                        str(self._pb_points[self._pb_index].get("name", ""))
                        if (self._pb_running and 0 <= self._pb_index < len(self._pb_points))
                        else ""
                    ),
                    "phase": self._pb_phase,
                },
                "last_error": self._last_error,
                "last_info": self._last_info,
                "timestamp": time.time(),
            }
