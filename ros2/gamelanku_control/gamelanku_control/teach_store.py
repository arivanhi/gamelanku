"""Persistent atomic store for Dobot-style robot Teaching programs & waypoints.

Zero external dependencies (Python standard library only). Shared between
`kiosk_app/server.py` and `gamelanku_control`.
"""

from __future__ import annotations

import copy
import json
import math
import os
import re
import tempfile
import time
import uuid
from typing import Any

from .config_store import DEFAULT_JOINTS

DEFAULT_TEACH_PATH = os.environ.get(
    "GAMELANKU_TEACH_CONFIG",
    os.path.expanduser("~/.config/gamelanku/teach_programs.json"),
)

JOINT_NAMES: list[str] = [j["urdf_name"] for j in DEFAULT_JOINTS]
_ID_SAFE_RE = re.compile(r"[^a-zA-Z0-9_\-]+")


def _now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime())


def _make_id(prefix: str = "id") -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


def _clean_id(val: Any, prefix: str) -> str:
    raw = str(val or "").strip()
    cleaned = _ID_SAFE_RE.sub("_", raw).strip("_")[:48]
    return cleaned or _make_id(prefix)


def sanitize_point(raw: Any, fallback_index: int = 1) -> dict[str, Any]:
    if not isinstance(raw, dict):
        raw = {}
    name = str(raw.get("name") or f"Titik {fallback_index}").strip()[:64] or f"Titik {fallback_index}"
    pid = _clean_id(raw.get("id"), "pt")

    joints_in = raw.get("joints_rad")
    if not isinstance(joints_in, dict):
        joints_in = {}
    joints_out: dict[str, float] = {}
    for jn in JOINT_NAMES:
        val = joints_in.get(jn, 0.0)
        try:
            f = float(val)
            if not math.isfinite(f):
                f = 0.0
        except (TypeError, ValueError):
            f = 0.0
        # Hard sanity bound (-pi..pi)
        f = max(-math.pi, min(math.pi, f))
        joints_out[jn] = round(f, 5)

    try:
        speed_f = float(raw.get("speed", 30))
        speed = int(round(speed_f)) if math.isfinite(speed_f) else 30
    except (TypeError, ValueError, OverflowError):
        speed = 30
    speed = max(10, min(120, speed))

    try:
        delay_f = float(raw.get("delay_ms", 350))
        delay_ms = int(round(delay_f)) if math.isfinite(delay_f) else 350
    except (TypeError, ValueError, OverflowError):
        delay_ms = 350
    delay_ms = max(0, min(30000, delay_ms))

    return {
        "id": pid,
        "name": name,
        "joints_rad": joints_out,
        "speed": speed,
        "delay_ms": delay_ms,
    }


def sanitize_program(raw: Any, fallback_index: int = 1) -> dict[str, Any]:
    if not isinstance(raw, dict):
        raw = {}
    name = str(raw.get("name") or f"Program {fallback_index}").strip()[:64] or f"Program {fallback_index}"
    prog_id = _clean_id(raw.get("id"), "prog")
    pts_in = raw.get("points")
    points: list[dict[str, Any]] = []
    if isinstance(pts_in, list):
        for idx, pt in enumerate(pts_in[:200], start=1):
            points.append(sanitize_point(pt, idx))
    return {
        "id": prog_id,
        "name": name,
        "updated_at": str(raw.get("updated_at") or _now_iso()),
        "points": points,
    }


def default_teach_data() -> dict[str, Any]:
    return {
        "version": 1,
        "active_program_id": "kalibrasi_saron",
        "programs": [
            {
                "id": "kalibrasi_saron",
                "name": "Kalibrasi Bilah Saron",
                "updated_at": _now_iso(),
                "points": [
                    {
                        "id": "pt_home",
                        "name": "Home (θ₀)",
                        "joints_rad": {jn: 0.0 for jn in JOINT_NAMES},
                        "speed": 30,
                        "delay_ms": 400,
                    }
                ],
            }
        ],
    }


def _merge_teach_data(raw: Any) -> dict[str, Any]:
    if not isinstance(raw, dict):
        return default_teach_data()
    progs_in = raw.get("programs")
    if not isinstance(progs_in, list) or not progs_in:
        return default_teach_data()

    programs: list[dict[str, Any]] = []
    seen_ids: set[str] = set()
    for idx, p in enumerate(progs_in[:50], start=1):
        sp = sanitize_program(p, idx)
        if sp["id"] in seen_ids:
            sp["id"] = _make_id("prog")
        seen_ids.add(sp["id"])
        programs.append(sp)

    active_id = str(raw.get("active_program_id") or "")
    if active_id not in seen_ids:
        active_id = programs[0]["id"]

    return {
        "version": 1,
        "active_program_id": active_id,
        "programs": programs,
    }


def load_teach_data(path: str | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_TEACH_PATH
    try:
        with open(cfg_path, "r", encoding="utf-8") as f:
            raw = json.load(f)
        return _merge_teach_data(raw)
    except (OSError, ValueError, TypeError):
        return default_teach_data()


def save_teach_data(data: dict[str, Any], path: str | None = None) -> dict[str, Any]:
    cfg_path = path or DEFAULT_TEACH_PATH
    merged = _merge_teach_data(data)
    parent = os.path.dirname(os.path.abspath(cfg_path))
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".teach_", suffix=".tmp", dir=parent)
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


def get_program_by_id(data: dict[str, Any], prog_id: str) -> dict[str, Any] | None:
    for p in data.get("programs", []):
        if p.get("id") == prog_id:
            return p
    return None


def create_program(data: dict[str, Any], name: str, copy_from_id: str | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
    out = copy.deepcopy(_merge_teach_data(data))
    if len(out["programs"]) >= 50:
        raise ValueError("Maksimal 50 program teaching tersimpan. Hapus program lama terlebih dahulu.")
    clean_name = str(name or "").strip()[:64] or f"Program {len(out['programs']) + 1}"
    points: list[dict[str, Any]] = []
    if copy_from_id:
        src = get_program_by_id(out, copy_from_id)
        if src:
            for idx, pt in enumerate(src.get("points", []), start=1):
                c = sanitize_point(pt, idx)
                c["id"] = _make_id("pt")
                points.append(c)
    if not points and not copy_from_id:
        points = [
            sanitize_point(
                {"id": _make_id("pt"), "name": "Home (θ₀)", "joints_rad": {jn: 0.0 for jn in JOINT_NAMES}, "speed": 30, "delay_ms": 400},
                1,
            )
        ]
    prog = {
        "id": _make_id("prog"),
        "name": clean_name,
        "updated_at": _now_iso(),
        "points": points,
    }
    out["programs"].append(prog)
    out["active_program_id"] = prog["id"]
    return out, prog


def save_program_points(
    data: dict[str, Any],
    prog_id: str,
    points: list[Any],
    name: str | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    out = copy.deepcopy(_merge_teach_data(data))
    prog = get_program_by_id(out, prog_id)
    if prog is None:
        raise ValueError(f"Program teaching tidak ditemukan: {prog_id}")
    if name is not None:
        clean_name = str(name).strip()[:64]
        if clean_name:
            prog["name"] = clean_name
    if not isinstance(points, list):
        raise ValueError("Daftar titik (points) harus berupa list.")
    prog["points"] = [sanitize_point(pt, idx) for idx, pt in enumerate(points[:200], start=1)]
    prog["updated_at"] = _now_iso()
    out["active_program_id"] = prog["id"]
    return out, prog


def delete_program(data: dict[str, Any], prog_id: str) -> dict[str, Any]:
    out = copy.deepcopy(_merge_teach_data(data))
    out["programs"] = [p for p in out["programs"] if p.get("id") != prog_id]
    if not out["programs"]:
        return default_teach_data()
    if out["active_program_id"] == prog_id:
        out["active_program_id"] = out["programs"][0]["id"]
    return out


def export_program_dict(data: dict[str, Any], prog_id: str) -> dict[str, Any]:
    merged = _merge_teach_data(data)
    prog = get_program_by_id(merged, prog_id)
    if prog is None:
        raise ValueError(f"Program teaching tidak ditemukan: {prog_id}")
    return {
        "format": "gamelanku_teach_v1",
        "exported_at": _now_iso(),
        "program": copy.deepcopy(prog),
    }


def import_program_dict(data: dict[str, Any], raw_payload: Any) -> tuple[dict[str, Any], dict[str, Any]]:
    if not isinstance(raw_payload, dict):
        raise ValueError("File JSON program teaching tidak valid.")
    prog_raw = raw_payload.get("program") if isinstance(raw_payload.get("program"), dict) else raw_payload
    if not isinstance(prog_raw.get("points"), list):
        raise ValueError("JSON harus memiliki daftar 'points'.")

    out = copy.deepcopy(_merge_teach_data(data))
    if len(out["programs"]) >= 50:
        raise ValueError("Maksimal 50 program teaching tersimpan. Hapus program lama terlebih dahulu.")
    existing_ids = {p["id"] for p in out["programs"]}
    prog = sanitize_program(prog_raw, len(out["programs"]) + 1)
    if prog["id"] in existing_ids:
        prog["id"] = _make_id("prog")
    prog["updated_at"] = _now_iso()
    out["programs"].append(prog)
    out["active_program_id"] = prog["id"]
    return out, prog
