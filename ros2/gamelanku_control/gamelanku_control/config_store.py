"""Shared hardware, audio, and 8-DOF calibration config store.

Used by both the ROS 2 `gamelanku_hardware_node` and `kiosk_app/server.py`.
Zero external dependencies (Python standard library only).
"""

from __future__ import annotations

import copy
import json
import math
import os
import tempfile
from typing import Any

DEFAULT_CONFIG_PATH = os.environ.get(
    "GAMELANKU_HARDWARE_CONFIG",
    os.path.expanduser("~/.config/gamelanku/hardware.json"),
)

COUNTS_PER_DEG = 4096.0 / 360.0
DEG_PER_COUNT = 360.0 / 4096.0
SAFE_RAW_MIN = 100
SAFE_RAW_MAX = 3995

# Calibrated against KALIBRASI_DAN_RUMUS_SERVO.md & verified URDF FK (2026-12-22)
DEFAULT_JOINTS: list[dict[str, Any]] = [
    {
        "urdf_name": "left_shoulder_swing_joint",
        "label": "Bahu Kiri (Depan/Blkg)",
        "arm": "left",
        "id": 1,
        "model": "MX-106",
        "mode": 5,
        "home_deg": 180.0,
        "urdf_sign": -1,
        "sim_min_deg": -90.0,
        "sim_max_deg": 90.0,
        "live_min_deg": -45.0,
        "live_max_deg": 30.0,
    },
    {
        "urdf_name": "left_shoulder_pitch_joint",
        "label": "Bahu Kiri (Luar/Dalam)",
        "arm": "left",
        "id": 4,
        "model": "MX-106",
        "mode": 5,
        "home_deg": 180.0,
        "urdf_sign": 1,
        "sim_min_deg": -86.0,
        "sim_max_deg": 69.0,
        "live_min_deg": -35.0,
        "live_max_deg": 10.0,
    },
    {
        "urdf_name": "left_elbow_pitch_joint",
        "label": "Sikut Kiri",
        "arm": "left",
        "id": 2,
        "model": "MX-64",
        "mode": 5,
        "home_deg": 210.0,
        "urdf_sign": 1,
        "sim_min_deg": -92.0,
        "sim_max_deg": 92.0,
        "live_min_deg": -45.0,
        "live_max_deg": 30.0,
    },
    {
        "urdf_name": "left_wrist_pitch_joint",
        "label": "Pergelangan Kiri",
        "arm": "left",
        "id": 3,
        "model": "MX-28",
        "mode": 3,
        "home_deg": 180.0,
        "urdf_sign": -1,
        "sim_min_deg": -86.0,
        "sim_max_deg": 86.0,
        "live_min_deg": -35.0,
        "live_max_deg": 35.0,
    },
    {
        "urdf_name": "right_shoulder_swing_joint",
        "label": "Bahu Kanan (Depan/Blkg)",
        "arm": "right",
        "id": 5,
        "model": "MX-106",
        "mode": 5,
        "home_deg": 130.0,
        "urdf_sign": -1,
        "sim_min_deg": -90.0,
        "sim_max_deg": 90.0,
        "live_min_deg": -30.0,
        "live_max_deg": 45.0,
    },
    {
        "urdf_name": "right_shoulder_pitch_joint",
        "label": "Bahu Kanan (Luar/Dalam)",
        "arm": "right",
        "id": 6,
        "model": "MX-106",
        "mode": 5,
        "home_deg": 174.0,
        "urdf_sign": -1,
        "sim_min_deg": -86.0,
        "sim_max_deg": 69.0,
        "live_min_deg": -35.0,
        "live_max_deg": 10.0,
    },
    {
        "urdf_name": "right_elbow_pitch_joint",
        "label": "Sikut Kanan",
        "arm": "right",
        "id": 7,
        "model": "MX-64",
        "mode": 5,
        "home_deg": 113.0,
        "urdf_sign": -1,
        "sim_min_deg": -92.0,
        "sim_max_deg": 92.0,
        "live_min_deg": -45.0,
        "live_max_deg": 30.0,
    },
    {
        "urdf_name": "right_wrist_pitch_joint",
        "label": "Pergelangan Kanan",
        "arm": "right",
        "id": 8,
        "model": "MX-28",
        "mode": 3,
        "home_deg": 180.0,
        "urdf_sign": 1,
        "sim_min_deg": -86.0,
        "sim_max_deg": 86.0,
        "live_min_deg": -35.0,
        "live_max_deg": 35.0,
    },
]


def default_hardware_config() -> dict[str, Any]:
    return {
        "version": 1,
        "openrb": {
            "port": "",
            "baudrate": 1000000,
            "protocol": 2.0,
            "auto_connect": False,
        },
        "audio": {
            "capture_device": "",
            "playback_device": "",
            "sample_rate": 48000,
        },
        "motion": {
            "profile_velocity": 30,
            "profile_acceleration": 15,
            "mx106_goal_current": 750,
            "mx64_goal_current": 600,
        },
        "joints": copy.deepcopy(DEFAULT_JOINTS),
        "poses": {
            "home": {j["urdf_name"]: 0.0 for j in DEFAULT_JOINTS},
        },
    }


def _merge_config(raw: Any) -> dict[str, Any]:
    base = default_hardware_config()
    if not isinstance(raw, dict):
        return base

    for section in ("openrb", "audio", "motion"):
        if isinstance(raw.get(section), dict):
            for k in base[section]:
                if k in raw[section]:
                    base[section][k] = raw[section][k]

    if isinstance(raw.get("joints"), list):
        by_name = {j["urdf_name"]: j for j in raw["joints"] if isinstance(j, dict) and "urdf_name" in j}
        for default_j in base["joints"]:
            user_j = by_name.get(default_j["urdf_name"])
            if not user_j:
                continue
            for k in ("home_deg", "live_min_deg", "live_max_deg", "sim_min_deg", "sim_max_deg"):
                if k in user_j:
                    try:
                        val = float(user_j[k])
                        if math.isfinite(val):
                            default_j[k] = val
                    except (TypeError, ValueError):
                        pass
            if "urdf_sign" in user_j:
                try:
                    sign = int(user_j["urdf_sign"])
                    if sign in (-1, 1):
                        default_j["urdf_sign"] = sign
                except (TypeError, ValueError):
                    pass
            if "id" in user_j:
                try:
                    sid = int(user_j["id"])
                    if 1 <= sid <= 252:
                        default_j["id"] = sid
                except (TypeError, ValueError):
                    pass
            if "mode" in user_j:
                try:
                    mode = int(user_j["mode"])
                    if mode in (3, 5):
                        default_j["mode"] = mode
                except (TypeError, ValueError):
                    pass
            if default_j["live_min_deg"] > default_j["live_max_deg"]:
                default_j["live_min_deg"], default_j["live_max_deg"] = (
                    default_j["live_max_deg"],
                    default_j["live_min_deg"],
                )
            if default_j["sim_min_deg"] > default_j["sim_max_deg"]:
                default_j["sim_min_deg"], default_j["sim_max_deg"] = (
                    default_j["sim_max_deg"],
                    default_j["sim_min_deg"],
                )

    if isinstance(raw.get("poses"), dict):
        for k, v in raw["poses"].items():
            if isinstance(v, dict):
                base["poses"][k] = v

    return base


def load_hardware_config(path: str | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_CONFIG_PATH
    try:
        with open(cfg_path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return _merge_config(data)
    except (OSError, ValueError, TypeError):
        return default_hardware_config()


def save_hardware_config(cfg: dict[str, Any], path: str | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_CONFIG_PATH
    merged = _merge_config(cfg)
    parent = os.path.dirname(os.path.abspath(cfg_path))
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".hwcfg_", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(merged, f, indent=2, ensure_ascii=False)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, cfg_path)
    except Exception:
        if os.path.exists(tmp_path):
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
        raise
    return merged


def clamp(value: float, lo: float, hi: float) -> float:
    if not math.isfinite(value):
        raise ValueError(f"Non-finite value passed to clamp: {value}")
    return lo if value < lo else (hi if value > hi else value)


def is_raw_in_single_turn(raw_signed: int) -> bool:
    return 0 <= int(raw_signed) <= 4095


def urdf_rad_to_servo_raw(
    joint_cfg: dict[str, Any],
    urdf_rad: float,
    live: bool = True,
) -> tuple[int, float, float]:
    """Convert URDF joint angle (rad) to clamped DYNAMIXEL Protocol 2.0 raw counts.

    Returns (raw_counts, clamped_urdf_rad, servo_deg).
    """
    rad_val = float(urdf_rad)
    if not math.isfinite(rad_val):
        raise ValueError(f"Non-finite urdf_rad: {urdf_rad}")
    urdf_deg = math.degrees(rad_val)
    lo = float(joint_cfg["live_min_deg"] if live else joint_cfg["sim_min_deg"])
    hi = float(joint_cfg["live_max_deg"] if live else joint_cfg["sim_max_deg"])
    clamped_deg = clamp(urdf_deg, lo, hi)
    sign = int(joint_cfg["urdf_sign"])
    home_deg = float(joint_cfg["home_deg"])
    servo_deg = home_deg + sign * clamped_deg
    raw = int(round(servo_deg * COUNTS_PER_DEG))
    if live:
        clamped_raw = int(clamp(raw, SAFE_RAW_MIN, SAFE_RAW_MAX))
        if clamped_raw != raw:
            raw = clamped_raw
            servo_deg = raw * DEG_PER_COUNT
            clamped_deg = sign * (servo_deg - home_deg)
    else:
        raw = int(clamp(raw, 0, 4095))
    return raw, math.radians(clamped_deg), servo_deg


def servo_raw_to_urdf_rad(joint_cfg: dict[str, Any], raw_signed: int) -> tuple[float, float]:
    """Convert signed DYNAMIXEL raw position to (urdf_rad, servo_deg)."""
    servo_deg = float(raw_signed) * DEG_PER_COUNT
    urdf_deg = int(joint_cfg["urdf_sign"]) * (servo_deg - float(joint_cfg["home_deg"]))
    return math.radians(urdf_deg), servo_deg
