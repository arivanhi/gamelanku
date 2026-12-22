"""USB serial (OpenRB-150) and ALSA USB soundcard discovery helpers."""

from __future__ import annotations

import glob
import os
import re
import subprocess
from typing import Any


def _run_cmd(cmd: list[str], timeout: int = 5) -> str:
    try:
        env = os.environ.copy()
        env["LC_ALL"] = "C"
        env["LANG"] = "C"
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False, env=env)
        return res.stdout if res.returncode == 0 else ""
    except (OSError, subprocess.SubprocessError):
        return ""


def _udev_props(dev_path: str) -> dict[str, str]:
    out = _run_cmd(["udevadm", "info", "--query=property", f"--name={dev_path}"], timeout=4)
    props: dict[str, str] = {}
    for line in out.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            props[k.strip()] = v.strip()
    return props


def list_serial_ports() -> list[dict[str, Any]]:
    """List USB serial devices preferring stable `/dev/serial/by-id/*` symlinks."""
    by_real: dict[str, dict[str, Any]] = {}

    for link in sorted(glob.glob("/dev/serial/by-id/*")):
        real = os.path.realpath(link)
        by_real[real] = {
            "path": link,
            "real_path": real,
            "short_name": os.path.basename(real),
            "by_id": os.path.basename(link),
        }

    for dev in sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")):
        real = os.path.realpath(dev)
        if real not in by_real:
            by_real[real] = {
                "path": dev,
                "real_path": real,
                "short_name": os.path.basename(dev),
                "by_id": "",
            }

    results: list[dict[str, Any]] = []
    for real, entry in sorted(by_real.items()):
        props = _udev_props(real)
        vendor = props.get("ID_VENDOR_FROM_DATABASE") or props.get("ID_VENDOR") or ""
        model = props.get("ID_MODEL_FROM_DATABASE") or props.get("ID_MODEL") or ""
        vid = props.get("ID_VENDOR_ID", "")
        pid = props.get("ID_MODEL_ID", "")
        label_parts = [p for p in (vendor, model) if p]
        label = " ".join(label_parts).replace("_", " ").strip()
        if not label:
            label = entry["by_id"] or entry["short_name"]
        is_openrb = ("openrb" in label.lower()) or ("robotis" in label.lower()) or (vid.lower() == "2f5d")
        entry.update({
            "label": label,
            "vendor_id": vid,
            "product_id": pid,
            "is_openrb_hint": is_openrb,
        })
        results.append(entry)

    results.sort(key=lambda x: (not x["is_openrb_hint"], x["short_name"]))
    return results


def parse_proc_asound_cards(text: str) -> dict[int, dict[str, Any]]:
    """Parse `/proc/asound/cards` output into card index -> metadata."""
    cards: dict[int, dict[str, Any]] = {}
    lines = text.splitlines()
    i = 0
    while i < len(lines):
        m = re.match(r"^\s*(\d+)\s+\[([^\]]+)\]:\s*(.+?)\s*-\s*(.+)$", lines[i])
        if m:
            idx = int(m.group(1))
            short_id = m.group(2).strip()
            driver = m.group(3).strip()
            name = m.group(4).strip()
            desc = lines[i + 1].strip() if (i + 1 < len(lines) and lines[i + 1].startswith(" ")) else ""
            is_usb = ("usb" in driver.lower()) or ("usb-" in desc.lower())
            cards[idx] = {
                "card": idx,
                "short_id": short_id,
                "driver": driver,
                "name": name,
                "description": desc,
                "is_usb": is_usb,
            }
            i += 2
        else:
            i += 1
    return cards


def parse_alsa_list(output: str, cards: dict[int, dict[str, Any]]) -> list[dict[str, Any]]:
    """Parse `arecord -l` or `aplay -l` output into UI-ready device entries."""
    devices: list[dict[str, Any]] = []
    seen: set[str] = set()
    for line in output.splitlines():
        m = re.match(r"^card\s+(\d+):\s+([^\[]+)\[([^\]]+)\],\s*device\s+(\d+):\s+([^\[]+)\[([^\]]+)\]", line.strip())
        if not m:
            continue
        cidx = int(m.group(1))
        card_label = m.group(3).strip()
        didx = int(m.group(4))
        dev_label = m.group(6).strip()
        dev_id = f"plughw:{cidx},{didx}"
        if dev_id in seen:
            continue
        seen.add(dev_id)
        card_meta = cards.get(cidx, {})
        is_usb = bool(card_meta.get("is_usb") or ("usb" in card_label.lower()) or ("usb" in dev_label.lower()))
        devices.append({
            "device": dev_id,
            "hw_device": f"hw:{cidx},{didx}",
            "card": cidx,
            "subdevice": didx,
            "card_name": card_meta.get("name") or card_label,
            "label": f"{card_label} — {dev_label}" if dev_label != card_label else card_label,
            "description": card_meta.get("description", ""),
            "is_usb": is_usb,
        })
    devices.sort(key=lambda x: (not x["is_usb"], x["card"], x["subdevice"]))
    return devices


def list_audio_devices() -> dict[str, list[dict[str, Any]]]:
    cards_txt = ""
    try:
        with open("/proc/asound/cards", "r", encoding="utf-8") as f:
            cards_txt = f.read()
    except OSError:
        pass
    cards = parse_proc_asound_cards(cards_txt)

    capture_out = _run_cmd(["arecord", "-l"], timeout=5)
    playback_out = _run_cmd(["aplay", "-l"], timeout=5)

    capture = parse_alsa_list(capture_out, cards) if capture_out else []
    playback = parse_alsa_list(playback_out, cards) if playback_out else []

    # Fallback if alsa-utils not yet installed: expose USB cards from /proc/asound/cards
    if not capture and not playback and cards:
        for cidx, meta in sorted(cards.items()):
            entry = {
                "device": f"plughw:{cidx},0",
                "hw_device": f"hw:{cidx},0",
                "card": cidx,
                "subdevice": 0,
                "card_name": meta["name"],
                "label": meta["name"],
                "description": meta["description"],
                "is_usb": meta["is_usb"],
            }
            playback.append(entry)
            if meta["is_usb"]:
                capture.append(entry)

    return {"capture": capture, "playback": playback}
