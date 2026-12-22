#!/usr/bin/env python3
"""Lightweight local + LAN web server, Robot/Teaching/Camera API, and Wi-Fi manager for Gamelanku.

Listens on 0.0.0.0:8080 by default so laptops on the same LAN can operate Robot 3D,
Teaching, and Sony IMX219 Camera Capture/Download, while Wi-Fi/Power mutations remain
restricted to the local Raspberry Pi touchscreen (127.0.0.1) unless GAMELANKU_LAN_ADMIN=1.
"""

from __future__ import annotations

import glob
import json
import mimetypes
import os
import posixpath
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

# Locate gamelanku_control.config_store both on RPi (colcon install) and local dev repo
for _cand in (
    os.path.expanduser("~/gamelanku_ws/src/gamelanku_control"),
    os.path.abspath(os.path.join(BASE_DIR, "..", "ros2", "gamelanku_control")),
):
    if os.path.isdir(_cand) and _cand not in sys.path:
        sys.path.append(_cand)

from camera_manager import CameraManager
from device_discovery import list_audio_devices, list_serial_ports
from gamelanku_control.config_store import load_hardware_config, save_hardware_config
from gamelanku_control.teach_store import (
    create_program as teach_create_program,
    delete_program as teach_delete_program,
    export_program_dict as teach_export_program,
    import_program_dict as teach_import_program,
    load_teach_data,
    save_program_points as teach_save_program_points,
    save_teach_data,
)
from ros_bridge import RosKioskBridge
from urdf_parser import parse_urdf_metadata

HOST = os.environ.get("GAMELANKU_WEB_HOST", "0.0.0.0")
PORT = int(os.environ.get("GAMELANKU_WEB_PORT", "8080"))
WIFI_IFACE = os.environ.get("GAMELANKU_WIFI_IFACE", "wlan0")
ETH_IFACE = os.environ.get("GAMELANKU_ETH_IFACE", "eth0")
STATIC_DIR = os.path.join(BASE_DIR, "static")

_ros_bridge = RosKioskBridge()
_camera_mgr = CameraManager()
_urdf_meta_cache: dict[str, Any] | None = None
_config_lock = threading.Lock()
_teach_lock = threading.Lock()
_SAFE_ALSA_DEV_RE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_:,.\-=]*$")
_SAFE_DEV_PATH_RE = re.compile(r"^/dev/[a-zA-Z0-9._/\-:]+$")


def _find_description_dir() -> str | None:
    env_dir = os.environ.get("GAMELANKU_DESCRIPTION_DIR")
    if env_dir and os.path.isdir(env_dir):
        return env_dir
    try:
        from ament_index_python.packages import get_package_share_directory  # type: ignore
        d = get_package_share_directory("gamelanku_description")
        if os.path.isdir(d):
            return d
    except Exception:
        pass
    for cand in (
        os.path.expanduser("~/gamelanku_ws/install/gamelanku_description/share/gamelanku_description"),
        os.path.expanduser("~/gamelanku_ws/src/gamelanku_description"),
        os.path.abspath(os.path.join(BASE_DIR, "..", "ros2", "gamelanku_description")),
    ):
        if os.path.isdir(cand):
            return cand
    return None


def get_robot_meta() -> dict[str, Any]:
    global _urdf_meta_cache
    cfg = load_hardware_config()
    meta = _urdf_meta_cache
    if meta is None:
        desc_dir = _find_description_dir()
        urdf_path = os.path.join(desc_dir, "urdf", "gamelanku.urdf") if desc_dir else ""
        if urdf_path and os.path.isfile(urdf_path):
            parsed = parse_urdf_metadata(urdf_path)
            if parsed.get("links"):
                _urdf_meta_cache = parsed
            meta = parsed
        else:
            meta = {"robot_name": "gamelanku_dual_arm", "links": [], "urdf_joints": []}
    return {
        **meta,
        "joints": cfg["joints"],
        "motion": cfg["motion"],
        "saron_zones": {"left": [1, 2, 3], "right": [4, 5, 6, 7]},
    }


def get_devices_payload() -> dict[str, Any]:
    return {
        "serial_ports": list_serial_ports(),
        "audio": list_audio_devices(),
        "config": load_hardware_config(),
    }


def save_devices_config(body: dict[str, Any]) -> dict[str, Any]:
    with _config_lock:
        cfg = load_hardware_config()
        if "openrb_port" in body:
            port = str(body.get("openrb_port") or "").strip()
            if port and (not _SAFE_DEV_PATH_RE.match(port) or ".." in port):
                raise ValueError("Path port serial OpenRB-150 tidak valid (harus diawali /dev/).")
            cfg["openrb"]["port"] = port
        if "openrb_baudrate" in body:
            try:
                baud = int(body.get("openrb_baudrate") or 1000000)
            except (TypeError, ValueError):
                raise ValueError("Baudrate OpenRB-150 harus berupa angka.")
            if baud not in (57600, 115200, 1000000):
                raise ValueError("Baudrate OpenRB-150 harus 57600, 115200, atau 1000000 bps.")
            cfg["openrb"]["baudrate"] = baud
        if "audio_capture" in body:
            cap = str(body.get("audio_capture") or "").strip()
            if cap and not _SAFE_ALSA_DEV_RE.match(cap):
                raise ValueError("Nama perangkat ALSA capture tidak valid.")
            cfg["audio"]["capture_device"] = cap
        if "audio_playback" in body:
            play = str(body.get("audio_playback") or "").strip()
            if play and not _SAFE_ALSA_DEV_RE.match(play):
                raise ValueError("Nama perangkat ALSA playback tidak valid.")
            cfg["audio"]["playback_device"] = play

        saved = save_hardware_config(cfg)
    _ros_bridge.send_control_cmd({"cmd": "reload_config"}, wait_reply=False)
    return {"ok": True, "config": saved, "message": "Pengaturan perangkat USB tersimpan."}

_wifi_lock = threading.Lock()
_scan_cache: dict[str, Any] = {"ts": 0.0, "data": None}


def _run(cmd: list[str], sudo: bool = False, timeout: int = 20) -> subprocess.CompletedProcess[str]:
    full = (["sudo", "-n"] + cmd) if (sudo and os.geteuid() != 0) else cmd
    env = os.environ.copy()
    env["LC_ALL"] = "C"
    env["LANG"] = "C"
    return subprocess.run(
        full,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
        env=env,
    )


def _nmcli(args: list[str], timeout: int = 20) -> subprocess.CompletedProcess[str]:
    # Runs directly without sudo via /etc/polkit-1/rules.d/50-gamelanku-nm.rules
    # so polling never spams journald and passwords are never logged by sudo.
    return _run(["/usr/bin/nmcli", *args], sudo=False, timeout=timeout)


def _split_nmcli_line(line: str) -> list[str]:
    """Split a terse (`-t`) nmcli line respecting backslash-escaped colons."""
    fields: list[str] = []
    buf: list[str] = []
    i = 0
    n = len(line)
    while i < n:
        ch = line[i]
        if ch == "\\" and i + 1 < n:
            nxt = line[i + 1]
            if nxt in (":", "\\"):
                buf.append(nxt)
            else:
                buf.append(ch)
                buf.append(nxt)
            i += 2
        elif ch == ":":
            fields.append("".join(buf))
            buf = []
            i += 1
        else:
            buf.append(ch)
            i += 1
    fields.append("".join(buf))
    return fields


def _read_iface_ip(iface: str) -> str | None:
    res = _run(["/usr/sbin/ip", "-4", "-o", "addr", "show", "dev", iface], timeout=5)
    if res.returncode != 0:
        return None
    m = re.search(r"inet\s+(\d+\.\d+\.\d+\.\d+)", res.stdout)
    return m.group(1) if m else None


def _read_default_gateway(iface: str) -> str | None:
    res = _run(["/usr/sbin/ip", "-4", "route", "show", "default", "dev", iface], timeout=5)
    if res.returncode != 0:
        return None
    m = re.search(r"via\s+(\d+\.\d+\.\d+\.\d+)", res.stdout)
    return m.group(1) if m else None


def _read_cpu_temp() -> float | None:
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except OSError:
        return None


def _read_mem_info() -> dict[str, Any]:
    info: dict[str, int] = {}
    try:
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for line in f:
                parts = line.split(":")
                if len(parts) == 2:
                    key = parts[0].strip()
                    val = parts[1].strip().split()[0]
                    if val.isdigit():
                        info[key] = int(val)  # kB
    except OSError:
        return {}
    total_kb = info.get("MemTotal", 0)
    avail_kb = info.get("MemAvailable", info.get("MemFree", 0))
    used_kb = max(0, total_kb - avail_kb)
    swap_total_kb = info.get("SwapTotal", 0)
    swap_free_kb = info.get("SwapFree", 0)
    swap_used_kb = max(0, swap_total_kb - swap_free_kb)
    pct = round((used_kb / total_kb) * 100.0, 1) if total_kb else 0.0
    return {
        "total_mb": round(total_kb / 1024),
        "used_mb": round(used_kb / 1024),
        "available_mb": round(avail_kb / 1024),
        "percent": pct,
        "swap_total_mb": round(swap_total_kb / 1024),
        "swap_used_mb": round(swap_used_kb / 1024),
    }


def _read_disk_info() -> dict[str, Any]:
    try:
        st = os.statvfs("/")
        total = st.f_frsize * st.f_blocks
        avail = st.f_frsize * st.f_bavail
        used = max(0, total - avail)
        pct = round((used / total) * 100.0, 1) if total else 0.0
        return {
            "total_gb": round(total / (1024**3), 1),
            "used_gb": round(used / (1024**3), 1),
            "free_gb": round(avail / (1024**3), 1),
            "percent": pct,
        }
    except OSError:
        return {}


def _read_uptime_sec() -> int:
    try:
        with open("/proc/uptime", "r", encoding="utf-8") as f:
            return int(float(f.read().split()[0]))
    except (OSError, ValueError):
        return 0


_throttled_cache: dict[str, Any] = {"ts": 0.0, "data": None}


def _read_throttled() -> dict[str, Any]:
    now = time.time()
    if _throttled_cache["data"] is not None and (now - _throttled_cache["ts"]) < 15.0:
        return _throttled_cache["data"]
    result = {"raw": None, "undervoltage_now": False, "throttled_now": False, "undervoltage_past": False, "throttled_past": False}
    try:
        res = _run(["/usr/bin/vcgencmd", "get_throttled"], sudo=False, timeout=3)
        if res.returncode == 0 and "=" in res.stdout:
            raw = res.stdout.strip().split("=", 1)[1]
            val = int(raw, 16)
            result = {
                "raw": raw,
                "undervoltage_now": bool(val & 0x1),
                "throttled_now": bool(val & 0x4),
                "undervoltage_past": bool(val & 0x10000),
                "throttled_past": bool(val & 0x40000),
            }
    except Exception:
        pass
    _throttled_cache["ts"] = now
    _throttled_cache["data"] = result
    return result


def _detect_ros_distro() -> str | None:
    if os.path.isdir("/opt/ros"):
        entries = sorted(d for d in os.listdir("/opt/ros") if os.path.isdir(os.path.join("/opt/ros", d)))
        if entries:
            return entries[-1]
    return None


def _detect_serial_devices() -> list[str]:
    return sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))


def _get_saved_wifi_profiles() -> list[dict[str, Any]]:
    res = _nmcli(["-t", "-f", "NAME,UUID,TYPE,AUTOCONNECT,ACTIVE", "connection", "show"], timeout=8)
    if res.returncode != 0:
        return []
    saved: list[dict[str, Any]] = []
    for line in res.stdout.splitlines():
        if not line.strip():
            continue
        parts = _split_nmcli_line(line)
        if len(parts) < 5:
            continue
        name, uuid, ctype, autoconnect, active = parts[:5]
        if ctype != "802-11-wireless":
            continue
        saved.append({
            "name": name,
            "uuid": uuid,
            "autoconnect": autoconnect == "yes",
            "active": active == "yes",
        })
    return saved


def _get_wifi_radio() -> bool:
    res = _nmcli(["radio", "wifi"], timeout=5)
    return res.returncode == 0 and res.stdout.strip().lower() == "enabled"


def _get_active_wifi() -> dict[str, Any]:
    radio = _get_wifi_radio()
    state = "unavailable"
    conn_name = None
    mac = None
    res = _nmcli(["-t", "-f", "GENERAL.STATE,GENERAL.CONNECTION,GENERAL.HWADDR", "device", "show", WIFI_IFACE], timeout=6)
    if res.returncode == 0:
        for line in res.stdout.splitlines():
            if ":" not in line:
                continue
            k, v = line.split(":", 1)
            k = k.strip()
            v = v.strip()
            if k == "GENERAL.STATE":
                # e.g. "100 (connected)"
                m = re.search(r"\(([^)]+)\)", v)
                state = m.group(1) if m else v
            elif k == "GENERAL.CONNECTION" and v and v != "--":
                conn_name = v
            elif k == "GENERAL.HWADDR" and v and v != "--":
                mac = v

    ssid = None
    signal = None
    security = None
    freq = None
    if radio and state == "connected":
        wres = _nmcli(
            ["-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY,FREQ", "device", "wifi", "list", "--rescan", "no", "ifname", WIFI_IFACE],
            timeout=6,
        )
        if wres.returncode == 0:
            for line in wres.stdout.splitlines():
                parts = _split_nmcli_line(line)
                if len(parts) >= 5 and parts[0] == "*":
                    ssid = parts[1]
                    signal = int(parts[2]) if parts[2].isdigit() else None
                    security = parts[3] or "Terbuka"
                    freq = parts[4]
                    break
        if not ssid:
            ssid = conn_name

    ip_addr = _read_iface_ip(WIFI_IFACE) if state == "connected" else _read_iface_ip(WIFI_IFACE)
    gateway = _read_default_gateway(WIFI_IFACE) if ip_addr else None

    return {
        "iface": WIFI_IFACE,
        "radio_enabled": radio,
        "state": state,
        "connected": state == "connected" and bool(ip_addr),
        "connection": conn_name,
        "ssid": ssid,
        "signal": signal,
        "security": security,
        "freq": freq,
        "band": _freq_to_band(freq),
        "ip": ip_addr,
        "gateway": gateway,
        "mac": mac,
    }


def _freq_to_band(freq: str | None) -> str | None:
    if not freq:
        return None
    m = re.search(r"(\d+)", freq)
    if not m:
        return None
    mhz = int(m.group(1))
    if mhz >= 5000:
        return "5 GHz"
    if mhz >= 2400:
        return "2.4 GHz"
    return None


def _normalize_security(sec: str) -> str:
    sec = (sec or "").strip()
    if not sec or sec == "--":
        return "Terbuka"
    if "WPA3" in sec and "WPA2" in sec:
        return "WPA2/WPA3"
    if "WPA3" in sec:
        return "WPA3"
    if "WPA2" in sec:
        return "WPA2"
    if "WPA1" in sec:
        return "WPA"
    return sec


def scan_wifi(force_rescan: bool = True) -> dict[str, Any]:
    now = time.time()
    if not force_rescan and _scan_cache["data"] is not None and (now - _scan_cache["ts"]) < 6.0:
        return _scan_cache["data"]

    with _wifi_lock:
        active = _get_active_wifi()
        saved = _get_saved_wifi_profiles()
        saved_names = {p["name"] for p in saved}

        if not active["radio_enabled"]:
            payload = {"active": active, "networks": [], "saved": saved, "scanned_at": int(time.time())}
            _scan_cache["ts"] = time.time()
            _scan_cache["data"] = payload
            return payload

        if force_rescan:
            # Trigger scan; ignore transient busy errors if a scan is already running.
            _nmcli(["device", "wifi", "rescan", "ifname", WIFI_IFACE], timeout=12)
            time.sleep(0.8)

        res = _nmcli(
            ["-t", "-f", "IN-USE,BSSID,SSID,SIGNAL,SECURITY,FREQ", "device", "wifi", "list", "--rescan", "no", "ifname", WIFI_IFACE],
            timeout=10,
        )
        if res.returncode != 0:
            raise RuntimeError(res.stderr.strip() or "Gagal memindai jaringan Wi-Fi.")

        by_ssid: dict[str, dict[str, Any]] = {}
        for line in res.stdout.splitlines():
            if not line.strip():
                continue
            parts = _split_nmcli_line(line)
            if len(parts) < 6:
                continue
            in_use_s, bssid, ssid, sig_s, sec_raw, freq = parts[:6]
            ssid = ssid.strip()
            if not ssid:
                continue
            in_use = in_use_s == "*"
            signal = int(sig_s) if sig_s.isdigit() else 0
            sec_label = _normalize_security(sec_raw)
            secured = sec_label != "Terbuka"
            entry = {
                "ssid": ssid,
                "bssid": bssid,
                "signal": signal,
                "security": sec_label,
                "secured": secured,
                "freq": freq,
                "band": _freq_to_band(freq),
                "in_use": in_use,
                "saved": ssid in saved_names,
            }
            prev = by_ssid.get(ssid)
            if prev is None or (entry["in_use"] and not prev["in_use"]) or (
                entry["in_use"] == prev["in_use"] and entry["signal"] > prev["signal"]
            ):
                by_ssid[ssid] = entry

        networks = sorted(
            by_ssid.values(),
            key=lambda x: (not x["in_use"], not x["saved"], -x["signal"], x["ssid"].lower()),
        )
        payload = {"active": active, "networks": networks, "saved": saved, "scanned_at": int(time.time())}
        _scan_cache["ts"] = time.time()
        _scan_cache["data"] = payload
        return payload


def _translate_nm_error(stderr: str, stdout: str) -> str:
    msg = f"{stderr} {stdout}".strip().lower()
    if "secrets were required" in msg or "no secrets" in msg or "wrong password" in msg or "802-11-wireless-security" in msg:
        return "Sandi Wi-Fi salah atau ditolak oleh router."
    if "no network with ssid" in msg or "not found" in msg:
        return "Jaringan Wi-Fi tidak ditemukan. Coba pindai ulang."
    if "timeout" in msg or "timed out" in msg:
        return "Waktu koneksi habis. Periksa sandi atau jarak sinyal."
    if "wifi is disabled" in msg or "radio" in msg:
        return "Wi-Fi sedang dimatikan. Aktifkan Wi-Fi terlebih dahulu."
    if "property '802-11-wireless-security.psk' is invalid" in msg or "invalid psk" in msg:
        return "Sandi WPA harus minimal 8 karakter (atau 64 karakter hex)."
    if "ip configuration" in msg or "dhcp" in msg:
        return "Terhubung ke Wi-Fi, tetapi gagal mendapatkan alamat IP (DHCP)."
    clean = (stderr or stdout or "Gagal menghubungkan ke Wi-Fi.").strip().splitlines()[-1]
    return f"Gagal terhubung: {clean}"


def connect_wifi(ssid: str, password: str | None, hidden: bool = False) -> dict[str, Any]:
    ssid = (ssid or "").strip()
    if not ssid:
        raise ValueError("Nama Wi-Fi (SSID) tidak boleh kosong.")
    if "\n" in ssid or "\r" in ssid or "\x00" in ssid:
        raise ValueError("Nama Wi-Fi mengandung karakter tidak valid.")
    if len(ssid.encode("utf-8")) > 32:
        raise ValueError("Nama Wi-Fi maksimal 32 byte.")
    if password is not None and ("\n" in password or "\r" in password or "\x00" in password):
        raise ValueError("Sandi mengandung karakter tidak valid.")

    with _wifi_lock:
        if not _get_wifi_radio():
            _nmcli(["radio", "wifi", "on"], timeout=6)
            time.sleep(1.5)

        saved = {p["name"]: p for p in _get_saved_wifi_profiles()}
        prev_active = _get_active_wifi()
        prev_conn = prev_active.get("connection")

        # Reconnect saved profile without replacing password.
        if ssid in saved and (password is None or password == "") and not hidden:
            res = _nmcli(["--wait", "22", "connection", "up", "id", ssid], timeout=28)
            if res.returncode != 0:
                if prev_conn and prev_conn != ssid:
                    _nmcli(["connection", "up", "id", prev_conn], timeout=12)
                raise RuntimeError(_translate_nm_error(res.stderr, res.stdout))
            _scan_cache["ts"] = 0.0
            time.sleep(0.5)
            return {"ok": True, "message": f"Berhasil terhubung ke {ssid}.", "active": _get_active_wifi()}

        # Validate WPA PSK length when supplied.
        if password and not (8 <= len(password) <= 63 or (len(password) == 64 and re.fullmatch(r"[0-9a-fA-F]{64}", password))):
            raise ValueError("Sandi Wi-Fi WPA2/WPA3 harus 8–63 karakter.")

        # Use a temporary profile name if modifying an existing one so failure
        # never corrupts a working saved profile.
        existed = ssid in saved
        tmp_name = f"__tmp_{int(time.time())}"

        if hidden or existed:
            add_cmd = [
                "connection", "add",
                "type", "wifi",
                "ifname", WIFI_IFACE,
                "con-name", tmp_name if existed else ssid,
                "ssid", ssid,
            ]
            if hidden:
                add_cmd += ["wifi.hidden", "yes"]
            if password:
                add_cmd += ["wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", password]
            add_res = _nmcli(add_cmd, timeout=10)
            if add_res.returncode != 0:
                raise RuntimeError(_translate_nm_error(add_res.stderr, add_res.stdout))

            target_con = tmp_name if existed else ssid
            up_res = _nmcli(["--wait", "22", "connection", "up", "id", target_con], timeout=28)
            if up_res.returncode != 0:
                _nmcli(["connection", "delete", "id", target_con], timeout=8)
                if prev_conn and prev_conn != target_con:
                    _nmcli(["connection", "up", "id", prev_conn], timeout=12)
                raise RuntimeError(_translate_nm_error(up_res.stderr, up_res.stdout))

            if existed:
                _nmcli(["connection", "delete", "id", ssid], timeout=8)
                _nmcli(["connection", "modify", "id", tmp_name, "connection.id", ssid], timeout=8)
        else:
            cmd = ["--wait", "22", "device", "wifi", "connect", ssid, "ifname", WIFI_IFACE, "name", ssid]
            if password:
                cmd += ["password", password]
            res = _nmcli(cmd, timeout=28)
            if res.returncode != 0:
                # Clean up invalid auto-created profile if present.
                _nmcli(["connection", "delete", "id", ssid], timeout=8)
                if prev_conn and prev_conn != ssid:
                    _nmcli(["connection", "up", "id", prev_conn], timeout=12)
                raise RuntimeError(_translate_nm_error(res.stderr, res.stdout))

        _scan_cache["ts"] = 0.0
        time.sleep(0.5)
        return {"ok": True, "message": f"Berhasil terhubung ke {ssid}.", "active": _get_active_wifi()}


def disconnect_wifi() -> dict[str, Any]:
    with _wifi_lock:
        res = _nmcli(["device", "disconnect", WIFI_IFACE], timeout=10)
        _scan_cache["ts"] = 0.0
        if res.returncode != 0:
            raise RuntimeError(res.stderr.strip() or "Gagal memutuskan koneksi Wi-Fi.")
        return {"ok": True, "message": "Koneksi Wi-Fi diputus.", "active": _get_active_wifi()}


def forget_wifi(name: str) -> dict[str, Any]:
    name = (name or "").strip()
    if not name:
        raise ValueError("Nama profil Wi-Fi kosong.")
    with _wifi_lock:
        saved = {p["name"] for p in _get_saved_wifi_profiles()}
        if name not in saved:
            raise ValueError("Profil Wi-Fi tidak ditemukan.")
        res = _nmcli(["connection", "delete", "id", name], timeout=10)
        _scan_cache["ts"] = 0.0
        if res.returncode != 0:
            raise RuntimeError(res.stderr.strip() or "Gagal menghapus profil Wi-Fi.")
        return {"ok": True, "message": f"Jaringan {name} dilupakan.", "active": _get_active_wifi(), "saved": _get_saved_wifi_profiles()}


def set_wifi_radio(enabled: bool) -> dict[str, Any]:
    with _wifi_lock:
        res = _nmcli(["radio", "wifi", "on" if enabled else "off"], timeout=8)
        _scan_cache["ts"] = 0.0
        if res.returncode != 0:
            raise RuntimeError(res.stderr.strip() or "Gagal mengubah status Wi-Fi.")
        if enabled:
            time.sleep(1.0)
        return {"ok": True, "radio_enabled": enabled, "active": _get_active_wifi()}


def get_system_status() -> dict[str, Any]:
    return {
        "hostname": socket.gethostname(),
        "uptime_sec": _read_uptime_sec(),
        "cpu_temp_c": _read_cpu_temp(),
        "memory": _read_mem_info(),
        "disk": _read_disk_info(),
        "throttled": _read_throttled(),
        "ros_distro": _detect_ros_distro(),
        "serial_devices": _detect_serial_devices(),
        "eth": {"iface": ETH_IFACE, "ip": _read_iface_ip(ETH_IFACE)},
        "wifi": _get_active_wifi(),
        "timestamp": int(time.time()),
    }


def _schedule_power(action: str) -> None:
    if action in ("reboot", "poweroff", "restart_ros"):
        # Belt-and-suspenders: cut servo torque immediately before shutdown/restart
        try:
            _ros_bridge.send_control_cmd({"cmd": "estop"}, wait_reply=False)
        except Exception:
            pass

    def _worker() -> None:
        time.sleep(0.6)
        if action == "reboot":
            _run(["/usr/bin/systemctl", "reboot"], sudo=True, timeout=10)
        elif action == "poweroff":
            _run(["/usr/bin/systemctl", "poweroff"], sudo=True, timeout=10)
        elif action == "restart_kiosk":
            _run(["/usr/bin/systemctl", "restart", "gamelanku-kiosk.service"], sudo=True, timeout=10)
        elif action == "restart_ros":
            _run(["/usr/bin/systemctl", "restart", "gamelanku-ros.service"], sudo=True, timeout=10)

    threading.Thread(target=_worker, daemon=True).start()


class KioskHandler(BaseHTTPRequestHandler):
    server_version = "GamelankuKiosk/1.0"

    def log_message(self, format: str, *args: Any) -> None:
        # Quiet normal polling logs to avoid SD card wear.
        path = getattr(self, "path", "")
        if (
            path.startswith("/api/status")
            or path.startswith("/api/robot/state")
            or path.startswith("/api/camera/status")
            or path.startswith("/api/camera/snapshot.jpg")
        ):
            return
        super().log_message(format, *args)

    def _send_json(self, code: int, payload: Any, download_name: str | None = None) -> None:
        body = json.dumps(payload, ensure_ascii=False, indent=2 if download_name else None).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if download_name:
            self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
        self.end_headers()
        self.wfile.write(body)

    def _is_local_client(self) -> bool:
        if os.environ.get("GAMELANKU_LAN_ADMIN") == "1":
            return True
        addr = self.client_address[0] if self.client_address else ""
        return addr in ("127.0.0.1", "::1", "::ffff:127.0.0.1")

    def _check_csrf(self, require_json_ct: bool = False) -> bool:
        origin = (self.headers.get("Origin") or "").strip()
        host = (self.headers.get("Host") or "").strip()
        if origin and host:
            orig_host = urlparse(origin).netloc
            if orig_host and orig_host.lower() != host.lower():
                self._send_json(HTTPStatus.FORBIDDEN, {"ok": False, "error": "Origin lintas-domain ditolak (CSRF protection)."})
                return False
        if require_json_ct:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length > 0:
                ct = (self.headers.get("Content-Type") or "").lower()
                if not ct.startswith("application/json"):
                    self._send_json(HTTPStatus.UNSUPPORTED_MEDIA_TYPE, {"ok": False, "error": "Content-Type harus application/json."})
                    return False
        return True

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0 or length > 524288:
            return {}
        raw = self.rfile.read(length)
        data = json.loads(raw.decode("utf-8"))
        return data if isinstance(data, dict) else {}

    def _serve_file(self, rel_path: str) -> None:
        norm = posixpath.normpath(unquote(rel_path)).lstrip("/")
        if norm in ("", "."):
            norm = "index.html"
        if norm.startswith("..") or "/../" in norm:
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        full_path = os.path.abspath(os.path.join(STATIC_DIR, norm))
        if not full_path.startswith(os.path.abspath(STATIC_DIR) + os.sep) or not os.path.isfile(full_path):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        ctype, _ = mimetypes.guess_type(full_path)
        if not ctype:
            ctype = "application/octet-stream"
        if ctype.startswith("text/") or ctype == "application/javascript":
            ctype += "; charset=utf-8"
        with open(full_path, "rb") as f:
            data = f.read()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def _serve_mesh(self, rel_name: str) -> None:
        decoded = unquote(rel_name)
        clean = os.path.basename(decoded)
        if not clean.lower().endswith(".stl") or "/" in decoded or "\\" in decoded or ".." in decoded:
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        desc_dir = _find_description_dir()
        if not desc_dir:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        meshes_dir = os.path.abspath(os.path.join(desc_dir, "meshes"))
        full_path = os.path.abspath(os.path.join(meshes_dir, clean))
        if not full_path.startswith(meshes_dir + os.sep) or not os.path.isfile(full_path):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        with open(full_path, "rb") as f:
            data = f.read()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "model/stl")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "public, max-age=86400")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        path = parsed.path
        qs = parse_qs(parsed.query)
        try:
            if path == "/":
                self._serve_file("index.html")
            elif path.startswith("/static/"):
                self._serve_file(path[len("/static/"):])
            elif path.startswith("/meshes/"):
                self._serve_mesh(path[len("/meshes/"):])
            elif path == "/favicon.ico":
                self.send_response(HTTPStatus.NO_CONTENT)
                self.end_headers()
            elif path == "/api/status":
                self._send_json(HTTPStatus.OK, get_system_status())
            elif path == "/api/devices":
                self._send_json(HTTPStatus.OK, get_devices_payload())
            elif path == "/api/robot/meta":
                self._send_json(HTTPStatus.OK, get_robot_meta())
            elif path == "/api/robot/state":
                self._send_json(HTTPStatus.OK, _ros_bridge.get_state())
            elif path == "/api/teach/programs":
                with _teach_lock:
                    self._send_json(HTTPStatus.OK, load_teach_data())
            elif path.startswith("/api/teach/export/"):
                prog_id = unquote(path[len("/api/teach/export/"):]).strip()
                if not prog_id or "/" in prog_id or "\\" in prog_id or ".." in prog_id:
                    self.send_error(HTTPStatus.FORBIDDEN)
                    return
                with _teach_lock:
                    try:
                        exported = teach_export_program(load_teach_data(), prog_id)
                    except ValueError:
                        self.send_error(HTTPStatus.NOT_FOUND)
                        return
                safe_fn = re.sub(r"[^a-zA-Z0-9_-]+", "_", prog_id)[:40] or "program"
                self._send_json(HTTPStatus.OK, exported, download_name=f"gamelanku_teach_{safe_fn}.json")
            elif path == "/api/camera/status":
                _camera_mgr.touch()
                self._send_json(HTTPStatus.OK, _camera_mgr.get_status())
            elif path == "/api/camera/snapshot.jpg":
                jpg = _camera_mgr.get_snapshot_jpeg()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
            elif path == "/api/camera/stream.mjpg":
                try:
                    self.connection.settimeout(5.0)
                except Exception:
                    pass
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.send_header("Pragma", "no-cache")
                self.end_headers()
                try:
                    for jpg in _camera_mgr.stream_frames():
                        part = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.write(part)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, TimeoutError, socket.timeout, OSError):
                    pass
            elif path == "/api/camera/photos":
                self._send_json(HTTPStatus.OK, {"photos": _camera_mgr.list_photos()})
            elif path == "/api/camera/photos/download_all.zip":
                tmp_zip, zsize = _camera_mgr.build_zip_tempfile()
                try:
                    ts = time.strftime("%Y%m%d_%H%M%S")
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "application/zip")
                    self.send_header("Content-Length", str(zsize))
                    self.send_header("Content-Disposition", f'attachment; filename="gamelanku_photos_{ts}.zip"')
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    while True:
                        chunk = tmp_zip.read(65536)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    tmp_zip.close()
            elif path.startswith("/api/camera/photos/"):
                fname = unquote(path[len("/api/camera/photos/"):])
                full = _camera_mgr.resolve_photo_path(fname)
                if not full:
                    self.send_error(HTTPStatus.FORBIDDEN if (".." in fname or "/" in fname or "\\" in fname) else HTTPStatus.NOT_FOUND)
                    return
                with open(full, "rb") as f:
                    data = f.read()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                if qs.get("download", ["0"])[0] in ("1", "true", "yes"):
                    self.send_header("Content-Disposition", f'attachment; filename="{os.path.basename(full)}"')
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                self.wfile.write(data)
            elif path == "/api/wifi/scan":
                rescan = qs.get("rescan", ["1"])[0] not in ("0", "false", "no")
                self._send_json(HTTPStatus.OK, scan_wifi(force_rescan=rescan))
            elif path == "/api/wifi/saved":
                self._send_json(HTTPStatus.OK, {"saved": _get_saved_wifi_profiles()})
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            if not getattr(self, "_headers_buffer", None):
                try:
                    self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": str(exc)})
                except OSError:
                    pass

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        try:
            if not self._check_csrf(require_json_ct=True):
                return
            body = self._read_json()
            if path == "/api/devices/save":
                self._send_json(HTTPStatus.OK, save_devices_config(body))
            elif path == "/api/robot/command":
                cmd = str(body.get("cmd", "")).strip()
                if cmd == "set_joints":
                    joints = body.get("joints")
                    if not isinstance(joints, dict) or not joints:
                        raise ValueError("Data target joint kosong.")
                    res = _ros_bridge.send_joint_cmd(joints)
                    self._send_json(HTTPStatus.OK if res.get("ok") else HTTPStatus.SERVICE_UNAVAILABLE, res)
                else:
                    timeout = 8.0 if cmd in ("connect_openrb", "scan_servos", "reboot_servo") else 3.0
                    res = _ros_bridge.send_control_cmd(body, wait_reply=True, timeout=timeout)
                    code = HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST
                    self._send_json(code, res)
            elif path == "/api/teach/programs":
                action = str(body.get("action", "save_points")).strip().lower()
                with _teach_lock:
                    data = load_teach_data()
                    if action == "create":
                        data, prog = teach_create_program(
                            data,
                            name=str(body.get("name", "")),
                            copy_from_id=body.get("copy_from_id"),
                        )
                        saved = save_teach_data(data)
                        self._send_json(HTTPStatus.OK, {"ok": True, "data": saved, "program": prog, "message": f"Program '{prog['name']}' dibuat."})
                    elif action == "save_points":
                        prog_id = str(body.get("program_id") or data["active_program_id"])
                        data, prog = teach_save_program_points(
                            data,
                            prog_id=prog_id,
                            points=body.get("points", []),
                            name=body.get("name"),
                        )
                        saved = save_teach_data(data)
                        self._send_json(HTTPStatus.OK, {"ok": True, "data": saved, "program": prog, "message": f"Program '{prog['name']}' tersimpan ({len(prog['points'])} titik)."})
                    elif action == "select":
                        prog_id = str(body.get("program_id") or "")
                        if any(p["id"] == prog_id for p in data["programs"]):
                            data["active_program_id"] = prog_id
                            saved = save_teach_data(data)
                            self._send_json(HTTPStatus.OK, {"ok": True, "data": saved})
                        else:
                            raise ValueError("Program tidak ditemukan.")
                    elif action == "delete":
                        prog_id = str(body.get("program_id") or "")
                        data = teach_delete_program(data, prog_id)
                        saved = save_teach_data(data)
                        self._send_json(HTTPStatus.OK, {"ok": True, "data": saved, "message": "Program teaching dihapus."})
                    else:
                        raise ValueError(f"Aksi teaching tidak dikenal: {action}")
            elif path == "/api/teach/import":
                with _teach_lock:
                    data, prog = teach_import_program(load_teach_data(), body)
                    saved = save_teach_data(data)
                self._send_json(HTTPStatus.OK, {"ok": True, "data": saved, "program": prog, "message": f"Berhasil impor program '{prog['name']}' ({len(prog['points'])} titik)."})
            elif path == "/api/camera/settings":
                st = _camera_mgr.update_settings(body)
                self._send_json(HTTPStatus.OK, {"ok": True, "status": st})
            elif path == "/api/camera/control":
                action = str(body.get("action", "")).strip().lower()
                if action == "start":
                    st = _camera_mgr.start()
                elif action == "stop":
                    st = _camera_mgr.stop()
                elif action == "rescan":
                    _camera_mgr.rescan_cameras()
                    if _camera_mgr.get_status()["running"]:
                        _camera_mgr.stop()
                        st = _camera_mgr.start()
                    else:
                        st = _camera_mgr.get_status()
                elif action == "reset_settings":
                    st = _camera_mgr.reset_settings()
                else:
                    raise ValueError(f"Aksi kamera tidak dikenal: {action}")
                self._send_json(HTTPStatus.OK, {"ok": True, "status": st})
            elif path == "/api/camera/capture":
                entry = _camera_mgr.capture_photo(label=str(body.get("label", "")))
                self._send_json(HTTPStatus.OK, {"ok": True, "photo": entry, "message": f"Foto tersimpan: {entry['filename']}"})
            elif path == "/api/camera/photos/delete":
                fname = str(body.get("filename", ""))
                ok = _camera_mgr.delete_photo(fname)
                if not ok:
                    raise ValueError("Foto tidak ditemukan atau nama tidak valid.")
                self._send_json(HTTPStatus.OK, {"ok": True, "message": f"Foto {os.path.basename(fname)} dihapus."})
            elif path in ("/api/wifi/connect", "/api/wifi/disconnect", "/api/wifi/forget", "/api/wifi/radio", "/api/system/power"):
                if not self._is_local_client():
                    self._send_json(
                        HTTPStatus.FORBIDDEN,
                        {"ok": False, "error": "Pengaturan Wi-Fi dan Daya hanya dapat diubah langsung dari layar LCD Raspberry Pi."},
                    )
                    return
                if path == "/api/wifi/connect":
                    result = connect_wifi(
                        ssid=str(body.get("ssid", "")),
                        password=body.get("password"),
                        hidden=bool(body.get("hidden", False)),
                    )
                    self._send_json(HTTPStatus.OK, result)
                elif path == "/api/wifi/disconnect":
                    self._send_json(HTTPStatus.OK, disconnect_wifi())
                elif path == "/api/wifi/forget":
                    self._send_json(HTTPStatus.OK, forget_wifi(str(body.get("name", ""))))
                elif path == "/api/wifi/radio":
                    self._send_json(HTTPStatus.OK, set_wifi_radio(bool(body.get("enabled", True))))
                elif path == "/api/system/power":
                    action = str(body.get("action", ""))
                    if action not in ("reboot", "poweroff", "restart_kiosk", "restart_ros"):
                        self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "Aksi tidak valid."})
                        return
                    _schedule_power(action)
                    self._send_json(HTTPStatus.OK, {"ok": True, "action": action})
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except ValueError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})
        except Exception as exc:
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": str(exc)})

    def do_DELETE(self) -> None:
        path = urlparse(self.path).path
        try:
            if not self._check_csrf(require_json_ct=False):
                return
            if path.startswith("/api/camera/photos/"):
                fname = unquote(path[len("/api/camera/photos/"):])
                if not _camera_mgr.delete_photo(fname):
                    self.send_error(HTTPStatus.NOT_FOUND)
                    return
                self._send_json(HTTPStatus.OK, {"ok": True, "message": f"Foto {os.path.basename(fname)} dihapus."})
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": str(exc)})


def main() -> None:
    _ros_bridge.start()
    ThreadingHTTPServer.allow_reuse_address = True
    httpd = ThreadingHTTPServer((HOST, PORT), KioskHandler)
    httpd.daemon_threads = True

    def _shutdown_async() -> None:
        _camera_mgr.shutdown()
        httpd.shutdown()

    def _on_term(_signum: int, _frame: Any) -> None:
        # Never acquire locks or join threads directly inside POSIX signal handler
        threading.Thread(target=_shutdown_async, daemon=True).start()

    try:
        signal.signal(signal.SIGTERM, _on_term)
        signal.signal(signal.SIGINT, _on_term)
    except Exception:
        pass

    print(f"Gamelanku Kiosk server listening on http://{HOST}:{PORT}", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        _camera_mgr.shutdown()
        _ros_bridge.shutdown()
        httpd.server_close()


if __name__ == "__main__":
    main()
