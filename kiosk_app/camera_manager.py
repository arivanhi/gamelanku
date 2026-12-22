"""Sony IMX219 (libcamera RPi 5 PiSP), V4L2/OpenCV, and Test Pattern camera manager.

Designed for Raspberry Pi 5B (Ubuntu 24.04 + ros-jazzy-libcamera v0.8.0):
- Stays idle at boot (0% CPU, 0 extra RAM); starts on demand when viewed or captured.
- Auto-stops after 30 s with no active stream clients or API requests.
- Supports real-time WB (mode + manual R/B gains), Contrast, Cahaya (Brightness,
  Exposure EV, manual Exposure/Gain), Digital Zoom + Pan (ScalerCrop / ROI), and Gamma.
- Saves captured JPEG photos to `~/gamelanku_captures/` with single & streamed ZIP download.
"""

from __future__ import annotations

import copy
import glob
import io
import json
import math
import mmap
import os
import re
import select
import subprocess
import sys
import tempfile
import threading
import time
import zipfile
from typing import Any

import numpy as np

# Ensure ros-jazzy-libcamera Python bindings are discoverable even if PYTHONPATH omitted
_ROS_DIST_PKGS = "/opt/ros/jazzy/lib/python3/dist-packages"
if os.path.isdir(_ROS_DIST_PKGS) and _ROS_DIST_PKGS not in sys.path:
    sys.path.append(_ROS_DIST_PKGS)

try:
    import cv2  # type: ignore
except Exception:
    cv2 = None  # type: ignore

try:
    from PIL import Image, ImageDraw  # type: ignore
except Exception:
    Image = None  # type: ignore
    ImageDraw = None  # type: ignore

DEFAULT_CAMERA_CONFIG_PATH = os.environ.get(
    "GAMELANKU_CAMERA_CONFIG",
    os.path.expanduser("~/.config/gamelanku/camera.json"),
)
DEFAULT_CAPTURE_DIR = os.environ.get(
    "GAMELANKU_CAPTURE_DIR",
    os.path.expanduser("~/gamelanku_captures"),
)

VALID_RESOLUTIONS = {
    "640x480": (640, 480),
    "1280x720": (1280, 720),
    "1640x1232": (1640, 1232),
}

WB_PRESET_GAINS = {
    "auto": (1.0, 1.0, 1.0),
    "daylight": (1.02, 1.00, 0.98),
    "cloudy": (1.14, 1.00, 0.86),
    "tungsten": (0.80, 1.00, 1.34),
    "fluorescent": (0.94, 1.06, 1.14),
    "indoor": (0.88, 1.00, 1.22),
}

# Tuned linear Bayer R/B gains for Sony IMX219 raw sensor
IMX219_WB_PRESETS = {
    "daylight": (1.65, 1.35),
    "cloudy": (1.95, 1.15),
    "tungsten": (1.15, 2.05),
    "fluorescent": (1.45, 1.65),
    "indoor": (1.35, 1.75),
}

IMX219_CCM = np.array(
    [
        [1.55, -0.45, -0.10],
        [-0.22, 1.42, -0.20],
        [-0.08, -0.52, 1.60],
    ],
    dtype=np.float32,
)

# Precomputed sRGB 2.2 LUT for fast raw-linear -> sRGB conversion
_SRGB_GAMMA_LUT = np.clip(
    np.round(((np.arange(256, dtype=np.float32) / 255.0) ** (1.0 / 2.2)) * 255.0),
    0,
    255,
).astype(np.uint8)

DEFAULT_CAMERA_SETTINGS: dict[str, Any] = {
    "source": "auto",          # auto | libcamera | v4l2 | test_pattern
    "resolution": "1280x720",  # 640x480 | 1280x720 | 1640x1232
    "wb_mode": "auto",         # auto | daylight | cloudy | tungsten | fluorescent | indoor | custom
    "wb_red": 1.8,             # 0.5 .. 4.0 (used when wb_mode == custom)
    "wb_blue": 1.6,            # 0.5 .. 4.0 (used when wb_mode == custom)
    "contrast": 1.0,           # 0.0 .. 2.0
    "brightness": 0.0,         # -1.0 .. +1.0
    "exposure_ev": 0.0,        # -2.0 .. +2.0
    "ae_enable": True,         # True=Auto Exposure, False=Manual Exposure
    "exposure_us": 15000,      # 100 .. 200000 us
    "analogue_gain": 2.0,      # 1.0 .. 16.0
    "zoom": 1.0,               # 1.0 .. 4.0
    "pan_x": 0.0,              # -1.0 .. +1.0
    "pan_y": 0.0,              # -1.0 .. +1.0
    "gamma": 1.0,              # 0.4 .. 2.5 (1.0 = neutral)
    "jpeg_quality": 85,        # 50 .. 98
    "hflip": False,
    "vflip": False,
}

_SAFE_PHOTO_RE = re.compile(r"\A[a-zA-Z0-9._-]+\.jpg\Z")


def _clamp_float(val: Any, lo: float, hi: float, default: float) -> float:
    try:
        f = float(val)
        if not math.isfinite(f):
            return default
    except (TypeError, ValueError, OverflowError):
        return default
    return lo if f < lo else (hi if f > hi else f)


def _clamp_int(val: Any, lo: int, hi: int, default: int) -> int:
    try:
        f = float(val)
        if not math.isfinite(f):
            return default
        i = int(round(f))
    except (TypeError, ValueError, OverflowError):
        return default
    return lo if i < lo else (hi if i > hi else i)


def sanitize_camera_settings(raw: Any, base: dict[str, Any] | None = None) -> dict[str, Any]:
    out = copy.deepcopy(base if isinstance(base, dict) else DEFAULT_CAMERA_SETTINGS)
    if not isinstance(raw, dict):
        return out

    src = str(raw.get("source", out["source"])).strip().lower()
    if src in ("auto", "libcamera", "v4l2", "test_pattern"):
        out["source"] = src

    res = str(raw.get("resolution", out["resolution"])).strip().lower()
    if res in VALID_RESOLUTIONS:
        out["resolution"] = res

    wb = str(raw.get("wb_mode", out["wb_mode"])).strip().lower()
    if wb in (*WB_PRESET_GAINS.keys(), "custom"):
        out["wb_mode"] = wb

    out["wb_red"] = round(_clamp_float(raw.get("wb_red", out["wb_red"]), 0.5, 4.0, out["wb_red"]), 2)
    out["wb_blue"] = round(_clamp_float(raw.get("wb_blue", out["wb_blue"]), 0.5, 4.0, out["wb_blue"]), 2)
    out["contrast"] = round(_clamp_float(raw.get("contrast", out["contrast"]), 0.0, 2.0, out["contrast"]), 2)
    out["brightness"] = round(_clamp_float(raw.get("brightness", out["brightness"]), -1.0, 1.0, out["brightness"]), 2)
    out["exposure_ev"] = round(_clamp_float(raw.get("exposure_ev", out["exposure_ev"]), -2.0, 2.0, out["exposure_ev"]), 2)
    out["ae_enable"] = bool(raw.get("ae_enable", out["ae_enable"]))
    out["exposure_us"] = _clamp_int(raw.get("exposure_us", out["exposure_us"]), 100, 200000, out["exposure_us"])
    out["analogue_gain"] = round(_clamp_float(raw.get("analogue_gain", out["analogue_gain"]), 1.0, 16.0, out["analogue_gain"]), 2)
    out["zoom"] = round(_clamp_float(raw.get("zoom", out["zoom"]), 1.0, 4.0, out["zoom"]), 2)
    out["pan_x"] = round(_clamp_float(raw.get("pan_x", out["pan_x"]), -1.0, 1.0, out["pan_x"]), 2)
    out["pan_y"] = round(_clamp_float(raw.get("pan_y", out["pan_y"]), -1.0, 1.0, out["pan_y"]), 2)
    out["gamma"] = round(_clamp_float(raw.get("gamma", out["gamma"]), 0.4, 2.5, out["gamma"]), 2)
    out["jpeg_quality"] = _clamp_int(raw.get("jpeg_quality", out["jpeg_quality"]), 50, 98, out["jpeg_quality"])
    out["hflip"] = bool(raw.get("hflip", out["hflip"]))
    out["vflip"] = bool(raw.get("vflip", out["vflip"]))
    return out


def compute_crop_rect(
    full_w: int,
    full_h: int,
    zoom: float,
    pan_x: float,
    pan_y: float,
    origin_x: int = 0,
    origin_y: int = 0,
) -> tuple[int, int, int, int]:
    """Compute centered/panned ROI (x, y, w, h) for digital zoom in [1.0, 4.0]."""
    z = max(1.0, min(4.0, float(zoom)))
    cw = max(16, int(round(full_w / z)))
    ch = max(16, int(round(full_h / z)))
    cw -= cw % 2
    ch -= ch % 2
    max_x = max(0, full_w - cw)
    max_y = max(0, full_h - ch)
    px = max(-1.0, min(1.0, float(pan_x)))
    py = max(-1.0, min(1.0, float(pan_y)))
    x = int(round((max_x / 2.0) * (1.0 + px)))
    y = int(round((max_y / 2.0) * (1.0 + py)))
    x = max(0, min(max_x, x - (x % 2)))
    y = max(0, min(max_y, y - (y % 2)))
    return origin_x + x, origin_y + y, cw, ch


def _unpack_mmap_plane_to_rgb(
    fd: int,
    offset: int,
    length: int,
    width: int,
    height: int,
    stride: int,
    fmt_name: str,
) -> np.ndarray:
    """Safely mmap a DMA-BUF plane with page-aligned offset, copy RGB out, and release views before closing mmap."""
    pagesize = getattr(mmap, "PAGESIZE", 4096)
    aligned_off = (offset // pagesize) * pagesize
    delta = offset - aligned_off
    map_len = delta + length
    if hasattr(mmap, "MAP_SHARED"):
        mm = mmap.mmap(fd, map_len, flags=mmap.MAP_SHARED, prot=mmap.PROT_READ, offset=aligned_off)
    else:
        mm = mmap.mmap(fd, map_len, access=mmap.ACCESS_READ, offset=aligned_off)
    try:
        rgb = _extract_rgb_copy_from_buffer(mm, delta, length, width, height, stride, fmt_name)
    finally:
        mm.close()
    return rgb


def _extract_rgb_copy_from_buffer(
    buf: Any,
    delta: int,
    length: int,
    width: int,
    height: int,
    stride: int,
    fmt_name: str,
) -> np.ndarray:
    """Isolated scope so all NumPy memoryviews onto `buf` are freed upon return (prevents BufferError on mm.close)."""
    raw = np.frombuffer(buf, dtype=np.uint8, count=length, offset=delta)
    fmt = fmt_name.upper()
    if fmt == "YUV420" and cv2 is not None:
        # Tight planar YUV420 (I420) fallback
        yuv = raw[: int(height * 1.5 * width)].reshape((int(height * 1.5), width))
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2RGB_I420).copy()
    if fmt == "NV12" and cv2 is not None:
        yuv = raw[: int(height * 1.5 * width)].reshape((int(height * 1.5), width))
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2RGB_NV12).copy()

    bpp = 4 if any(tag in fmt for tag in ("XRGB", "XBGR", "ARGB", "ABGR", "RGBA", "BGRA")) else 3
    rows = raw[: height * stride].reshape((height, stride))
    packed = rows[:, : width * bpp].reshape((height, width, bpp))
    if fmt == "BGR888":
        # libcamera DRM_FORMAT_BGR888 stores R,G,B in memory on little-endian
        return np.array(packed[:, :, :3], copy=True, order="C")
    if fmt == "RGB888":
        return np.array(packed[:, :, ::-1], copy=True, order="C")
    if fmt in ("XRGB8888", "ARGB8888"):
        # Little-endian memory layout: B, G, R, X/A
        return np.array(packed[:, :, 2::-1], copy=True, order="C")
    if fmt in ("XBGR8888", "ABGR8888"):
        # Little-endian memory layout: R, G, B, X/A
        return np.array(packed[:, :, :3], copy=True, order="C")
    if fmt == "BGRA8888":
        return np.array(packed[:, :, 2::-1], copy=True, order="C")
    return np.array(packed[:, :, :3], copy=True, order="C")


def _resize_rgb(img: np.ndarray, out_w: int, out_h: int) -> np.ndarray:
    if img.shape[1] == out_w and img.shape[0] == out_h:
        return img
    if cv2 is not None:
        return cv2.resize(img, (out_w, out_h), interpolation=cv2.INTER_LINEAR)
    if Image is not None:
        return np.asarray(Image.fromarray(img).resize((out_w, out_h), Image.BILINEAR), dtype=np.uint8)
    ys = np.linspace(0, img.shape[0] - 1, out_h).astype(np.int32)
    xs = np.linspace(0, img.shape[1] - 1, out_w).astype(np.int32)
    return img[ys][:, xs]


def apply_software_adjustments(
    rgb_img: np.ndarray,
    settings: dict[str, Any],
    hw_applied: set[str] | None = None,
) -> np.ndarray:
    """Apply WB, Contrast, Brightness/EV, Zoom/Pan, Flip, and Gamma to an RGB uint8 image.

    Controls listed in `hw_applied` (already handled by libcamera PiSP hardware ISP) are skipped
    so adjustments are never double-applied.
    """
    applied = hw_applied or set()
    img = rgb_img
    h, w = img.shape[:2]

    if settings.get("hflip") and "hflip" not in applied:
        img = np.ascontiguousarray(img[:, ::-1, :])
    if settings.get("vflip") and "vflip" not in applied:
        img = np.ascontiguousarray(img[::-1, :, :])

    zoom = float(settings.get("zoom", 1.0))
    if zoom > 1.005 and "zoom" not in applied:
        x, y, cw, ch = compute_crop_rect(w, h, zoom, float(settings.get("pan_x", 0.0)), float(settings.get("pan_y", 0.0)))
        img = _resize_rgb(img[y:y + ch, x:x + cw], w, h)

    need_wb = "wb" not in applied and settings.get("wb_mode", "auto") != "auto"
    need_tone = (
        ("contrast" not in applied and abs(float(settings.get("contrast", 1.0)) - 1.0) > 0.005)
        or ("brightness" not in applied and abs(float(settings.get("brightness", 0.0))) > 0.005)
        or ("ev" not in applied and (abs(float(settings.get("exposure_ev", 0.0))) > 0.005 or not settings.get("ae_enable", True)))
    )

    if need_wb or need_tone:
        f = img.astype(np.float32)

        if need_wb:
            mode = settings.get("wb_mode", "auto")
            if mode == "custom":
                r_g = float(settings.get("wb_red", 1.8)) / 1.8
                g_g = 1.0
                b_g = float(settings.get("wb_blue", 1.6)) / 1.6
            else:
                r_g, g_g, b_g = WB_PRESET_GAINS.get(mode, (1.0, 1.0, 1.0))
            f[:, :, 0] *= r_g
            f[:, :, 1] *= g_g
            f[:, :, 2] *= b_g

        if "ev" not in applied:
            ev = float(settings.get("exposure_ev", 0.0))
            exp_mult = 2.0 ** (ev * 0.65)
            if not settings.get("ae_enable", True):
                shutter_rel = float(settings.get("exposure_us", 15000)) / 15000.0
                gain_rel = float(settings.get("analogue_gain", 2.0)) / 2.0
                exp_mult *= max(0.15, min(4.0, (shutter_rel * gain_rel) ** 0.5))
            if abs(exp_mult - 1.0) > 0.005:
                f *= exp_mult

        if "contrast" not in applied or "brightness" not in applied:
            contrast = float(settings.get("contrast", 1.0)) if "contrast" not in applied else 1.0
            bright_off = float(settings.get("brightness", 0.0)) * 110.0 if "brightness" not in applied else 0.0
            if abs(contrast - 1.0) > 0.005 or abs(bright_off) > 0.1:
                f = (f - 128.0) * contrast + 128.0 + bright_off

        np.clip(f, 0.0, 255.0, out=f)
        img = f.astype(np.uint8)

    gamma = float(settings.get("gamma", 1.0))
    if "gamma" not in applied and abs(gamma - 1.0) > 0.01:
        inv_g = 1.0 / max(0.2, gamma)
        lut = np.clip(np.round(((np.arange(256, dtype=np.float32) / 255.0) ** inv_g) * 255.0), 0, 255).astype(np.uint8)
        if cv2 is not None:
            img = cv2.LUT(img, lut)
        else:
            img = lut[img]

    return img


def encode_rgb_to_jpeg(rgb_img: np.ndarray, quality: int = 85) -> bytes:
    q = max(50, min(98, int(quality)))
    if cv2 is not None:
        bgr = cv2.cvtColor(rgb_img, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), q])
        if ok:
            return buf.tobytes()
    if Image is not None:
        bio = io.BytesIO()
        Image.fromarray(rgb_img, mode="RGB").save(bio, format="JPEG", quality=q)
        return bio.getvalue()
    raise RuntimeError("Tidak ada encoder JPEG (OpenCV atau Pillow) yang tersedia.")


def generate_test_pattern_rgb(width: int, height: int, frame_idx: int) -> np.ndarray:
    """Generate a high-clarity Gamelan + ColorChecker calibration test frame (RGB uint8)."""
    img = np.zeros((height, width, 3), dtype=np.uint8)
    bg_y = np.linspace(26, 14, height, dtype=np.uint8)[:, None, None]
    img[:, :, 0] = bg_y[:, :, 0] + 8
    img[:, :, 1] = bg_y[:, :, 0] + 4
    img[:, :, 2] = bg_y[:, :, 0]

    ramp_y0, ramp_y1 = int(height * 0.09), int(height * 0.17)
    ramp_x0, ramp_x1 = int(width * 0.05), int(width * 0.95)
    ramp = np.linspace(0, 255, ramp_x1 - ramp_x0, dtype=np.uint8)[None, :, None]
    img[ramp_y0:ramp_y1, ramp_x0:ramp_x1, :] = ramp

    patches = [
        (215, 55, 55),    # Red
        (55, 185, 75),    # Green
        (55, 95, 225),    # Blue
        (55, 195, 210),   # Cyan
        (205, 65, 185),   # Magenta
        (235, 205, 55),   # Yellow
        (195, 140, 95),   # Wood/Teak
        (242, 242, 242),  # Neutral White
        (128, 128, 128),  # Neutral 50% Gray
        (28, 28, 28),     # Neutral Black
    ]
    py0, py1 = int(height * 0.21), int(height * 0.34)
    pw = (ramp_x1 - ramp_x0) // len(patches)
    for i, col in enumerate(patches):
        x0 = ramp_x0 + i * pw + 4
        x1 = ramp_x0 + (i + 1) * pw - 4
        img[py0:py1, x0:x1] = col

    sy0, sy1 = int(height * 0.44), int(height * 0.84)
    bar_w = int((ramp_x1 - ramp_x0) / 7)
    for b in range(7):
        bx0 = ramp_x0 + b * bar_w + 8
        bx1 = ramp_x0 + (b + 1) * bar_w - 8
        bh_top = sy0 + b * 6
        img[bh_top:sy1, bx0:bx1] = (205 - b * 6, 158 - b * 5, 64)
        if (frame_idx // 8) % 7 == b:
            img[bh_top:sy1, bx0:bx1] = (242, 205, 110)

    cx, cy = width // 2, height // 2
    img[max(0, cy - 1):min(height, cy + 2), max(0, cx - 45):min(width, cx + 45)] = (255, 255, 255)
    img[max(0, cy - 45):min(height, cy + 45), max(0, cx - 1):min(width, cx + 2)] = (255, 255, 255)

    stamp = time.strftime("%H:%M:%S")
    header = f"GAMELANKU TEST PATTERN (SONY IMX219 BELUM TERDETEKSI)  {width}x{height}  {stamp}  #{frame_idx}"
    if Image is not None and ImageDraw is not None:
        pil_img = Image.fromarray(img, mode="RGB")
        draw = ImageDraw.Draw(pil_img)
        draw.text((ramp_x0, 12), header, fill=(245, 208, 122))
        for b in range(7):
            bx = ramp_x0 + b * bar_w + bar_w // 2 - 14
            zone = "L" if b < 3 else "R"
            draw.text((bx, sy1 + 8), f"B{b + 1} ({zone})", fill=(230, 225, 215))
        draw.text((ramp_x0, int(height * 0.91)), "Uji WB, Contrast, Cahaya, Zoom, Gamma, Capture & Download aktif secara real-time.", fill=(180, 185, 195))
        img = np.asarray(pil_img, dtype=np.uint8)
    elif cv2 is not None:
        cv2.putText(img, header, (ramp_x0, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (245, 208, 122), 1, cv2.LINE_AA)

    return img


def _detect_rp1_csi_imx219() -> list[dict[str, Any]]:
    """Detect Sony IMX219 CSI sensors on Raspberry Pi 5 rp1-cfe Media Controller (Ubuntu 24.04 kernel 6.8)."""
    found: list[dict[str, Any]] = []
    for mpath in sorted(glob.glob("/sys/bus/media/devices/media*")):
        mname = os.path.basename(mpath)
        try:
            with open(os.path.join(mpath, "model"), "r", encoding="utf-8") as f:
                model = f.read().strip()
        except OSError:
            continue
        if model != "rp1-cfe":
            continue
        mdev = f"/dev/{mname}"
        try:
            res = subprocess.run(
                ["media-ctl", "-d", mdev, "-p"],
                capture_output=True,
                text=True,
                timeout=4,
                check=False,
            )
        except (OSError, subprocess.SubprocessError):
            continue
        if res.returncode != 0 or "imx219" not in res.stdout.lower():
            continue

        sensor_entity = ""
        subdev = ""
        ch0_entity = ""
        video_dev = ""
        cur_entity = ""
        for line in res.stdout.splitlines():
            em = re.match(r"^- entity \d+:\s+(.+?)\s+\(", line.strip())
            if em:
                cur_entity = em.group(1).strip()
                continue
            dm = re.search(r"device node name\s+(/dev/\S+)", line)
            if dm and cur_entity:
                node = dm.group(1).strip()
                if "imx219" in cur_entity.lower():
                    sensor_entity = cur_entity
                    subdev = node
                elif cur_entity in ("rp1-cfe-csi2_ch0", "rp1-cfe-csi2-ch0"):
                    ch0_entity = cur_entity
                    video_dev = node

        if sensor_entity and subdev and ch0_entity and video_dev:
            vm = re.search(r"video(\d+)$", video_dev)
            if vm:
                slot = "CAM0" if "10-0010" in sensor_entity else ("CAM1" if "11-0010" in sensor_entity else "CSI")
                found.append({
                    "media": mdev,
                    "sensor_entity": sensor_entity,
                    "subdev": subdev,
                    "ch0_entity": ch0_entity,
                    "video_dev": video_dev,
                    "video_index": int(vm.group(1)),
                    "model": f"Sony IMX219 ({slot})",
                })
    return found


def _detect_v4l2_usb_devices() -> list[dict[str, Any]]:
    """Detect real USB/capture V4L2 video nodes sorted numerically, skipping RPi 5 internal nodes."""
    found: list[dict[str, Any]] = []
    skip_prefixes = ("pispbe", "rpivid", "bcm2835-codec", "bcm2835-isp", "unicam", "rp1-cfe")
    for path in glob.glob("/sys/class/video4linux/video*"):
        vname = os.path.basename(path)
        try:
            idx = int(vname[len("video"):])
        except ValueError:
            continue
        try:
            with open(os.path.join(path, "name"), "r", encoding="utf-8") as f:
                label = f.read().strip()
        except OSError:
            label = vname
        low = label.lower()
        if any(low.startswith(p) for p in skip_prefixes):
            continue
        found.append({"index": idx, "path": f"/dev/{vname}", "name": label})
    found.sort(key=lambda x: x["index"])
    return found


class CameraManager:
    """Thread-safe on-demand camera manager for Sony IMX219 (libcamera), V4L2, and Test Pattern."""

    IDLE_STOP_SEC = 30.0

    def __init__(
        self,
        config_path: str | None = None,
        capture_dir: str | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self._frame_cond = threading.Condition(self._lock)
        self._config_path = config_path or DEFAULT_CAMERA_CONFIG_PATH
        self._capture_dir = capture_dir or DEFAULT_CAPTURE_DIR
        self._settings = self._load_settings()

        self._running = False
        self._stop_evt: threading.Event | None = None
        self._thread: threading.Thread | None = None
        self._active_backend = "idle"
        self._active_camera_name = ""
        self._last_error = ""
        self._fps = 0.0
        self._frame_seq = 0
        self._latest_rgb: np.ndarray | None = None
        self._latest_jpeg: bytes = b""
        self._latest_hw_applied: set[str] = set()
        self._last_activity = time.time()
        self._stream_clients = 0
        self._detected: dict[str, Any] = {"libcamera": [], "csi_imx219": [], "v4l2": []}
        self._libcamera_cm: Any = None
        self.rescan_cameras()

    def _load_settings(self) -> dict[str, Any]:
        try:
            with open(self._config_path, "r", encoding="utf-8") as f:
                return sanitize_camera_settings(json.load(f))
        except (OSError, ValueError, TypeError):
            return copy.deepcopy(DEFAULT_CAMERA_SETTINGS)

    def _save_settings(self, cfg: dict[str, Any]) -> None:
        parent = os.path.dirname(os.path.abspath(self._config_path))
        os.makedirs(parent, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".camcfg_", suffix=".tmp", dir=parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(cfg, f, indent=2, ensure_ascii=False)
                f.write("\n")
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self._config_path)
        except Exception:
            if os.path.exists(tmp):
                try:
                    os.unlink(tmp)
                except OSError:
                    pass
            raise

    def _get_libcamera_module(self) -> Any:
        try:
            import libcamera  # type: ignore
            return libcamera
        except Exception:
            return None

    def rescan_cameras(self) -> dict[str, Any]:
        lc_list: list[dict[str, Any]] = []
        lc = self._get_libcamera_module()
        if lc is not None:
            try:
                if self._libcamera_cm is None:
                    self._libcamera_cm = lc.CameraManager.singleton()
                for idx, cam in enumerate(self._libcamera_cm.cameras):
                    cid = str(getattr(cam, "id", f"cam{idx}"))
                    model = ""
                    try:
                        props = cam.properties
                        model = str(props.get(lc.properties.Model, ""))
                    except Exception:
                        pass
                    lc_list.append({"index": idx, "id": cid, "model": model or cid})
            except Exception as exc:
                with self._lock:
                    self._last_error = f"libcamera scan: {exc}"

        csi_list = _detect_rp1_csi_imx219()
        v4l_list = _detect_v4l2_usb_devices()
        with self._lock:
            self._detected = {"libcamera": lc_list, "csi_imx219": csi_list, "v4l2": v4l_list}
            return copy.deepcopy(self._detected)

    def _resolve_backend(self) -> tuple[str, str]:
        src = self._settings.get("source", "auto")
        if src == "test_pattern":
            return "test_pattern", "Pola Uji Kalibrasi (Simulasi)"
        if src == "libcamera":
            if self._detected["libcamera"]:
                return "libcamera", self._detected["libcamera"][0]["model"]
            if self._detected.get("csi_imx219") and cv2 is not None:
                return "csi_imx219", self._detected["csi_imx219"][0]["model"]
            return "test_pattern", "Pola Uji (IMX219 CSI belum terdeteksi)"
        if src == "v4l2":
            if self._detected["v4l2"] and cv2 is not None:
                return "v4l2", self._detected["v4l2"][0]["name"]
            return "test_pattern", "Pola Uji (Kamera USB belum terdeteksi)"
        # auto priority: libcamera -> csi_imx219 (RPi 5 Ubuntu 24.04 native CSI) -> v4l2 USB -> test_pattern
        if self._detected["libcamera"]:
            return "libcamera", self._detected["libcamera"][0]["model"]
        if self._detected.get("csi_imx219") and cv2 is not None:
            return "csi_imx219", self._detected["csi_imx219"][0]["model"]
        if self._detected["v4l2"] and cv2 is not None:
            return "v4l2", self._detected["v4l2"][0]["name"]
        return "test_pattern", "Pola Uji (Colok Sony IMX219 CSI / USB)"

    def touch(self) -> None:
        with self._lock:
            self._last_activity = time.time()

    def start(self) -> dict[str, Any]:
        with self._lock:
            self._last_activity = time.time()
            if self._running and self._thread is not None and self._thread.is_alive():
                return self.get_status()
            backend, cam_name = self._resolve_backend()
            stop_evt = threading.Event()
            self._stop_evt = stop_evt
            self._running = True
            self._active_backend = backend
            self._active_camera_name = cam_name
            self._last_error = ""
            t = threading.Thread(
                target=self._capture_loop,
                args=(backend, stop_evt),
                name=f"gamelanku-cam-{backend}",
                daemon=True,
            )
            self._thread = t
            t.start()
        return self.get_status()

    def stop(self) -> dict[str, Any]:
        with self._lock:
            stop_evt = self._stop_evt
            thread = self._thread
            self._running = False
            self._stop_evt = None
            self._thread = None
            self._frame_cond.notify_all()
        if stop_evt is not None:
            stop_evt.set()
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=3.0)
        with self._lock:
            self._active_backend = "idle"
            self._fps = 0.0
            self._latest_rgb = None
            self._latest_jpeg = b""
        return self.get_status()

    def shutdown(self) -> None:
        self.stop()

    def update_settings(self, partial: dict[str, Any]) -> dict[str, Any]:
        restart_needed = False
        with self._lock:
            old_src = self._settings["source"]
            old_res = self._settings["resolution"]
            new_cfg = sanitize_camera_settings(partial, base=self._settings)
            self._settings = new_cfg
            self._save_settings(new_cfg)
            self._last_activity = time.time()
            restart_needed = self._running and (new_cfg["source"] != old_src or new_cfg["resolution"] != old_res)
        if restart_needed:
            self.stop()
            self.start()
        return self.get_status()

    def reset_settings(self) -> dict[str, Any]:
        return self.update_settings(copy.deepcopy(DEFAULT_CAMERA_SETTINGS))

    def _publish_frame(self, rgb_img: np.ndarray, hw_applied: set[str]) -> None:
        with self._lock:
            cfg = copy.deepcopy(self._settings)
        processed = apply_software_adjustments(rgb_img, cfg, hw_applied=hw_applied)
        jpg = encode_rgb_to_jpeg(processed, quality=int(cfg.get("jpeg_quality", 85)))
        with self._lock:
            self._latest_rgb = processed
            self._latest_jpeg = jpg
            self._latest_hw_applied = set(hw_applied)
            self._frame_seq += 1
            self._frame_cond.notify_all()

    def _should_idle_stop(self) -> bool:
        with self._lock:
            return self._stream_clients <= 0 and (time.time() - self._last_activity) > self.IDLE_STOP_SEC

    def _capture_loop(self, backend: str, stop_evt: threading.Event) -> None:
        try:
            if backend == "libcamera":
                self._run_libcamera_loop(stop_evt)
            elif backend == "csi_imx219":
                self._run_csi_imx219_loop(stop_evt)
            elif backend == "v4l2":
                self._run_v4l2_loop(stop_evt)
            else:
                self._run_test_pattern_loop(stop_evt)
        except Exception as exc:
            with self._lock:
                self._last_error = f"Kamera ({backend}) berhenti: {exc}"
        finally:
            with self._lock:
                if self._stop_evt is stop_evt:
                    self._running = False
                    self._active_backend = "idle"
                    self._fps = 0.0
                    self._latest_rgb = None
                    self._latest_jpeg = b""
                    self._frame_cond.notify_all()

    def _run_test_pattern_loop(self, stop_evt: threading.Event) -> None:
        frame_idx = 0
        t_prev = time.time()
        while not stop_evt.is_set():
            if self._should_idle_stop():
                break
            with self._lock:
                w, h = VALID_RESOLUTIONS.get(self._settings["resolution"], (1280, 720))
            t0 = time.time()
            rgb = generate_test_pattern_rgb(w, h, frame_idx)
            self._publish_frame(rgb, hw_applied=set())
            frame_idx += 1
            now = time.time()
            dt = max(0.001, now - t_prev)
            t_prev = now
            with self._lock:
                self._fps = round(0.7 * self._fps + 0.3 * (1.0 / dt), 1) if self._fps > 0 else round(1.0 / dt, 1)
            wait = max(0.02, 0.1 - (time.time() - t0))
            stop_evt.wait(wait)

    def _set_imx219_hw_exposure(self, subdev: str, exp_lines: int, ag_reg: int, dg_reg: int) -> None:
        exp_c = max(4, min(3500, int(exp_lines)))
        ag_c = max(0, min(232, int(ag_reg)))
        dg_c = max(256, min(2048, int(dg_reg)))
        try:
            subprocess.run(
                ["v4l2-ctl", "-d", subdev, f"--set-ctrl=exposure={exp_c},analogue_gain={ag_c},digital_gain={dg_c}"],
                capture_output=True,
                timeout=2,
                check=False,
            )
        except (OSError, subprocess.SubprocessError):
            pass

    def _run_csi_imx219_loop(self, stop_evt: threading.Event) -> None:
        """Native RPi 5 rp1-cfe raw SRGGB8 Sony IMX219 capture + real-time ISP (AE, AWB, CCM, sRGB)."""
        if cv2 is None or not self._detected.get("csi_imx219"):
            self._run_test_pattern_loop(stop_evt)
            return

        cam_info = self._detected["csi_imx219"][0]
        with self._lock:
            res_key = self._settings["resolution"]
        # Pick native distortion-free IMX219 sensor mode for each target output resolution
        if res_key == "640x480":
            sw, sh, out_w, out_h = 640, 480, 640, 480
        elif res_key == "1640x1232":
            sw, sh, out_w, out_h = 1640, 1232, 1640, 1232
        else:
            sw, sh, out_w, out_h = 1920, 1080, 1280, 720

        media_dev = cam_info["media"]
        sensor = cam_info["sensor_entity"]
        subdev = cam_info["subdev"]
        ch0 = cam_info["ch0_entity"]
        vdev = cam_info["video_dev"]
        vidx = int(cam_info["video_index"])

        # Configure Media Controller links & raw Bayer SRGGB8 format
        setup_cmds = [
            ["media-ctl", "-d", media_dev, "-r"],
            ["media-ctl", "-d", media_dev, "-l", f"'{sensor}':0 -> 'csi2':0 [1]"],
            ["media-ctl", "-d", media_dev, "-l", f"'csi2':4 -> '{ch0}':0 [1]"],
            ["media-ctl", "-d", media_dev, "-V", f"'{sensor}':0 [fmt:SRGGB8_1X8/{sw}x{sh} field:none]"],
            ["media-ctl", "-d", media_dev, "-V", f"'csi2':0 [fmt:SRGGB8_1X8/{sw}x{sh} field:none]"],
            ["media-ctl", "-d", media_dev, "-V", f"'csi2':4 [fmt:SRGGB8_1X8/{sw}x{sh} field:none]"],
            ["v4l2-ctl", "-d", vdev, f"--set-fmt-video=width={sw},height={sh},pixelformat=RGGB"],
        ]
        for cmd in setup_cmds:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=4, check=False)
            if res.returncode != 0:
                raise RuntimeError(f"Setup pipeline IMX219 gagal ({' '.join(cmd[:3])}): {res.stderr.strip()}")

        # Initial exposure state (comfortable indoor default)
        exp_lines = 1200.0
        ag_reg = 180.0
        dg_reg = 320.0
        last_hw = (-1, -1, -1)
        self._set_imx219_hw_exposure(subdev, int(exp_lines), int(ag_reg), int(dg_reg))
        last_hw = (int(exp_lines), int(ag_reg), int(dg_reg))

        awb_r, awb_b = 1.55, 1.35

        cap = cv2.VideoCapture(vidx, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError(f"Gagal membuka {vdev} untuk Sony IMX219.")
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"RGGB"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, sw)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, sh)

        try:
            frame_count = 0
            t_prev = time.time()
            while not stop_evt.is_set():
                if self._should_idle_stop():
                    break
                ok, frame = cap.read()
                if not ok or frame is None:
                    stop_evt.wait(0.03)
                    continue

                raw = frame.reshape(-1)
                stride = len(raw) // sh
                if stride < sw:
                    continue
                bayer = raw[: sh * stride].reshape((sh, stride))[:, :sw]

                with self._lock:
                    cfg = copy.deepcopy(self._settings)

                # 1. Subtract Sony IMX219 8-bit black level (16) & demosaic V4L2 SRGGB8 -> RGB
                bl = np.clip(bayer.astype(np.int16) - 16, 0, 239).astype(np.uint8)
                rgb_u8 = cv2.cvtColor(bl, cv2.COLOR_BayerBG2RGB)
                if (sw, sh) != (out_w, out_h):
                    rgb_u8 = cv2.resize(rgb_u8, (out_w, out_h), interpolation=cv2.INTER_AREA)

                # 2. Hardware Exposure Control (Auto Exposure closed-loop OR Manual Shutter/Gain)
                frame_count += 1
                if frame_count % 3 == 1:
                    if cfg.get("ae_enable", True):
                        ev = float(cfg.get("exposure_ev", 0.0))
                        target_lin = max(14.0, min(145.0, 52.0 * (2.0 ** (ev * 0.65))))
                        # Measure green channel luma on central 70% region
                        cy0, cy1 = int(out_h * 0.15), int(out_h * 0.85)
                        cx0, cx1 = int(out_w * 0.15), int(out_w * 0.85)
                        cur_lin = float(rgb_u8[cy0:cy1, cx0:cx1, 1].mean()) * (255.0 / 239.0) + 1.0
                        ratio = target_lin / cur_lin
                        if abs(ratio - 1.0) > 0.10:
                            # Damped step for smooth flicker-free AE
                            step = max(0.70, min(1.45, 1.0 + (ratio - 1.0) * 0.45))
                            # Total exposure proxy = exp_lines * analog_gain * digital_gain
                            cur_ag_mult = 256.0 / max(24.0, 256.0 - ag_reg)
                            cur_dg_mult = dg_reg / 256.0
                            total = max(20.0, min(42000.0, exp_lines * cur_ag_mult * cur_dg_mult * step))
                            # Allocate to exposure first (up to 1650 lines ~31 ms), then analogue gain, then digital gain
                            if total <= 1650.0:
                                exp_lines = max(20.0, total)
                                ag_reg = 0.0
                                dg_reg = 256.0
                            elif total <= 1650.0 * 9.5:
                                exp_lines = 1650.0
                                need_ag = total / 1650.0
                                ag_reg = max(0.0, min(232.0, 256.0 - (256.0 / need_ag)))
                                dg_reg = 256.0
                            else:
                                exp_lines = 1650.0
                                ag_reg = 232.0
                                need_dg = total / (1650.0 * (256.0 / 24.0))
                                dg_reg = max(256.0, min(1536.0, 256.0 * need_dg))
                        want = (int(round(exp_lines)), int(round(ag_reg)), int(round(dg_reg)))
                    else:
                        # Manual shutter & ISO gain directly on IMX219 sensor!
                        exp_us = float(cfg.get("exposure_us", 15000))
                        man_exp = max(4, min(3500, int(round(exp_us / 18.9))))
                        gain = max(1.0, min(16.0, float(cfg.get("analogue_gain", 2.0))))
                        ag_part = min(gain, 10.5)
                        dg_part = max(1.0, gain / 10.5)
                        man_ag = max(0, min(232, int(round(256.0 - (256.0 / ag_part)))))
                        man_dg = max(256, min(1536, int(round(256.0 * dg_part))))
                        want = (man_exp, man_ag, man_dg)

                    if (
                        abs(want[0] - last_hw[0]) >= max(8, int(last_hw[0] * 0.04))
                        or abs(want[1] - last_hw[1]) >= 4
                        or abs(want[2] - last_hw[2]) >= 16
                    ):
                        self._set_imx219_hw_exposure(subdev, want[0], want[1], want[2])
                        last_hw = want

                # 3. White Balance (Auto Gray-World / Presets / Custom R & B Gain) + CCM + sRGB 2.2
                rgb_f = rgb_u8.astype(np.float32) * (255.0 / 239.0)
                wb_mode = cfg.get("wb_mode", "auto")
                if wb_mode == "custom":
                    r_g = float(cfg.get("wb_red", 1.8))
                    b_g = float(cfg.get("wb_blue", 1.6))
                elif wb_mode in IMX219_WB_PRESETS:
                    r_g, b_g = IMX219_WB_PRESETS[wb_mode]
                else:
                    # Auto Gray-World damped AWB (using non-saturated pixels for stability)
                    sub = rgb_f[::4, ::4, :]
                    mask = (sub[:, :, 1] > 12.0) & (sub[:, :, 1] < 235.0)
                    if int(mask.sum()) > 100:
                        rm = float(sub[:, :, 0][mask].mean()) + 1.0
                        gm = float(sub[:, :, 1][mask].mean()) + 1.0
                        bm = float(sub[:, :, 2][mask].mean()) + 1.0
                        tr = max(0.95, min(2.6, gm / rm))
                        tb = max(0.95, min(2.6, gm / bm))
                        awb_r = 0.85 * awb_r + 0.15 * tr
                        awb_b = 0.85 * awb_b + 0.15 * tb
                    r_g, b_g = awb_r, awb_b

                rgb_f[:, :, 0] *= r_g
                rgb_f[:, :, 2] *= b_g
                rgb_f = np.tensordot(rgb_f, IMX219_CCM.T, axes=1)
                np.clip(rgb_f, 0.0, 255.0, out=rgb_f)
                srgb = cv2.LUT(rgb_f.astype(np.uint8), _SRGB_GAMMA_LUT)

                # Publish through standard Contrast / Brightness / Zoom / Pan / Flip / Gamma pipeline
                self._publish_frame(srgb, hw_applied={"wb", "ev"})

                now = time.time()
                dt = max(0.001, now - t_prev)
                t_prev = now
                with self._lock:
                    self._fps = round(0.75 * self._fps + 0.25 * (1.0 / dt), 1) if self._fps > 0 else round(1.0 / dt, 1)
                stop_evt.wait(0.015)
        finally:
            cap.release()

    def _run_v4l2_loop(self, stop_evt: threading.Event) -> None:
        if cv2 is None or not self._detected["v4l2"]:
            self._run_test_pattern_loop(stop_evt)
            return
        with self._lock:
            w, h = VALID_RESOLUTIONS.get(self._settings["resolution"], (1280, 720))
            candidates = list(self._detected["v4l2"])

        cap = None
        first_bgr = None
        chosen_name = ""
        for entry in candidates:
            c = cv2.VideoCapture(entry["index"], cv2.CAP_V4L2)
            if not c.isOpened():
                c.release()
                continue
            c.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            c.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            c.set(cv2.CAP_PROP_FPS, 15)
            ok, bgr = c.read()
            if ok and bgr is not None:
                cap = c
                first_bgr = bgr
                chosen_name = entry["name"]
                break
            c.release()

        if cap is None:
            with self._lock:
                self._last_error = "Gagal membuka perangkat kamera USB V4L2, beralih ke Pola Uji."
                self._active_backend = "test_pattern"
            self._run_test_pattern_loop(stop_evt)
            return

        with self._lock:
            self._active_camera_name = chosen_name
        try:
            t_prev = time.time()
            if first_bgr is not None:
                self._publish_frame(cv2.cvtColor(first_bgr, cv2.COLOR_BGR2RGB), hw_applied=set())
            while not stop_evt.is_set():
                if self._should_idle_stop():
                    break
                ok, bgr = cap.read()
                if not ok or bgr is None:
                    stop_evt.wait(0.05)
                    continue
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                self._publish_frame(rgb, hw_applied=set())
                now = time.time()
                dt = max(0.001, now - t_prev)
                t_prev = now
                with self._lock:
                    self._fps = round(0.7 * self._fps + 0.3 * (1.0 / dt), 1)
                stop_evt.wait(0.04)
        finally:
            cap.release()

    def _set_clamped_ctrl(self, req: Any, ctrl_map: dict[str, tuple[Any, Any]], name: str, value: Any) -> bool:
        entry = ctrl_map.get(name)
        if entry is None:
            return False
        cid, info = entry
        val = value
        try:
            if isinstance(val, (int, float)) and not isinstance(val, bool):
                lo = getattr(info, "min", None)
                hi = getattr(info, "max", None)
                if isinstance(lo, (int, float)) and val < lo:
                    val = type(val)(lo)
                if isinstance(hi, (int, float)) and val > hi:
                    val = type(val)(hi)
            req.set_control(cid, val)
            return True
        except Exception:
            return False

    def _apply_libcamera_controls(
        self,
        lc: Any,
        ctrl_map: dict[str, tuple[Any, Any]],
        req: Any,
        cfg: dict[str, Any],
        crop_bounds: tuple[int, int, int, int],
    ) -> set[str]:
        """Set native Raspberry Pi 5 PiSP controls on a libcamera Request using cached name-keyed ctrl_map.

        Relative UI Gamma (1.0 = neutral) is intentionally left to fast software cv2.LUT so it
        never conflicts with libcamera's sRGB 2.2 Gamma scale and behaves identically across backends.
        """
        hw: set[str] = set()
        ctrls = lc.controls

        # White Balance
        wb = cfg.get("wb_mode", "auto")
        if wb == "custom":
            self._set_clamped_ctrl(req, ctrl_map, "AwbEnable", False)
            if self._set_clamped_ctrl(req, ctrl_map, "ColourGains", (float(cfg["wb_red"]), float(cfg["wb_blue"]))):
                hw.add("wb")
        else:
            self._set_clamped_ctrl(req, ctrl_map, "AwbEnable", True)
            mode_map = {
                "auto": ctrls.AwbModeEnum.Auto,
                "daylight": ctrls.AwbModeEnum.Daylight,
                "cloudy": ctrls.AwbModeEnum.Cloudy,
                "tungsten": ctrls.AwbModeEnum.Tungsten,
                "fluorescent": ctrls.AwbModeEnum.Fluorescent,
                "indoor": ctrls.AwbModeEnum.Indoor,
            }
            if wb in mode_map and self._set_clamped_ctrl(req, ctrl_map, "AwbMode", mode_map[wb]):
                hw.add("wb")

        # Contrast & Brightness
        if self._set_clamped_ctrl(req, ctrl_map, "Contrast", float(cfg["contrast"])):
            hw.add("contrast")
        if self._set_clamped_ctrl(req, ctrl_map, "Brightness", float(cfg["brightness"])):
            hw.add("brightness")

        # Exposure (Auto + EV or Manual Shutter + Gain supporting libcamera 0.8 ExposureTimeMode/AnalogueGainMode)
        if cfg.get("ae_enable", True):
            ae_ok = self._set_clamped_ctrl(req, ctrl_map, "AeEnable", True)
            if hasattr(ctrls, "ExposureTimeModeEnum"):
                ae_ok = self._set_clamped_ctrl(req, ctrl_map, "ExposureTimeMode", ctrls.ExposureTimeModeEnum.Auto) or ae_ok
            if hasattr(ctrls, "AnalogueGainModeEnum"):
                ae_ok = self._set_clamped_ctrl(req, ctrl_map, "AnalogueGainMode", ctrls.AnalogueGainModeEnum.Auto) or ae_ok
            ev_ok = self._set_clamped_ctrl(req, ctrl_map, "ExposureValue", float(cfg["exposure_ev"]))
            if ev_ok or ae_ok:
                hw.add("ev")
        else:
            self._set_clamped_ctrl(req, ctrl_map, "AeEnable", False)
            if hasattr(ctrls, "ExposureTimeModeEnum"):
                self._set_clamped_ctrl(req, ctrl_map, "ExposureTimeMode", ctrls.ExposureTimeModeEnum.Manual)
            if hasattr(ctrls, "AnalogueGainModeEnum"):
                self._set_clamped_ctrl(req, ctrl_map, "AnalogueGainMode", ctrls.AnalogueGainModeEnum.Manual)
            e1 = self._set_clamped_ctrl(req, ctrl_map, "ExposureTime", int(cfg["exposure_us"]))
            e2 = self._set_clamped_ctrl(req, ctrl_map, "AnalogueGain", float(cfg["analogue_gain"]))
            if e1 or e2:
                hw.add("ev")

        # Digital Zoom + Pan via hardware ScalerCrop within valid sensor bounds
        if "ScalerCrop" in ctrl_map:
            ox, oy, bw, bh = crop_bounds
            x, y, cw, ch = compute_crop_rect(
                bw, bh, float(cfg["zoom"]), float(cfg["pan_x"]), float(cfg["pan_y"]), origin_x=ox, origin_y=oy
            )
            if self._set_clamped_ctrl(req, ctrl_map, "ScalerCrop", lc.Rectangle(x, y, cw, ch)):
                hw.add("zoom")

        return hw

    def _run_libcamera_loop(self, stop_evt: threading.Event) -> None:
        lc = self._get_libcamera_module()
        if lc is None or self._libcamera_cm is None or not self._libcamera_cm.cameras:
            self._run_test_pattern_loop(stop_evt)
            return

        cam = self._libcamera_cm.cameras[0]
        with self._lock:
            w, h = VALID_RESOLUTIONS.get(self._settings["resolution"], (1280, 720))

        acquired = False
        started = False
        allocator = None
        stream = None
        reqs: list[Any] = []
        try:
            # ros-jazzy-libcamera 0.8 returns None on success and raises on failure
            ret = cam.acquire()
            if ret is not None and ret != 0:
                raise RuntimeError("Kamera IMX219 sedang dipakai proses lain.")
            acquired = True

            cam_cfg = cam.generate_configuration([lc.StreamRole.Viewfinder])
            sc = cam_cfg.at(0)
            sc.size = lc.Size(w, h)
            sc.pixel_format = lc.PixelFormat("BGR888")
            sc.buffer_count = 3
            cam_cfg.validate()
            ret = cam.configure(cam_cfg)
            if ret is not None and ret != 0:
                raise RuntimeError("Gagal mengonfigurasi stream libcamera.")

            stream = sc.stream
            actual_w = int(sc.size.width)
            actual_h = int(sc.size.height)
            stride = int(sc.stride)
            fmt_name = str(sc.pixel_format)

            # Cache control map once after configure()
            ctrl_map: dict[str, tuple[Any, Any]] = {}
            try:
                for cid, info in cam.controls.items():
                    ctrl_map[cid.name] = (cid, info)
            except Exception:
                pass

            # Determine valid ScalerCrop sensor bounds (prefer ScalerCrop.max over PixelArrayActiveAreas)
            crop_bounds = (0, 0, 3280, 2464)
            try:
                if "ScalerCrop" in ctrl_map and getattr(ctrl_map["ScalerCrop"][1], "max", None) is not None:
                    r = ctrl_map["ScalerCrop"][1].max
                    if int(r.width) > 0 and int(r.height) > 0:
                        crop_bounds = (int(r.x), int(r.y), int(r.width), int(r.height))
                else:
                    areas = cam.properties.get(lc.properties.PixelArrayActiveAreas)
                    if areas and len(areas) > 0:
                        r = areas[0]
                        crop_bounds = (int(r.x), int(r.y), int(r.width), int(r.height))
            except Exception:
                pass

            allocator = lc.FrameBufferAllocator(cam)
            alloc_ret = allocator.allocate(stream)
            if alloc_ret is not None and alloc_ret < 0:
                raise RuntimeError("Gagal mengalokasikan buffer frame libcamera.")

            with self._lock:
                cur_cfg = copy.deepcopy(self._settings)
            for buf in allocator.buffers(stream):
                req = cam.create_request()
                req.add_buffer(stream, buf)
                self._apply_libcamera_controls(lc, ctrl_map, req, cur_cfg, crop_bounds)
                reqs.append(req)

            ret = cam.start()
            if ret is not None and ret != 0:
                raise RuntimeError("Gagal memulai stream kamera IMX219.")
            started = True

            for req in reqs:
                cam.queue_request(req)

            complete_status = lc.Request.Status.Complete
            t_prev = time.time()
            while not stop_evt.is_set():
                if self._should_idle_stop():
                    break
                rlist, _, _ = select.select([self._libcamera_cm.event_fd], [], [], 0.2)
                if not rlist:
                    continue
                ready = self._libcamera_cm.get_ready_requests()
                for req in ready:
                    if stop_evt.is_set():
                        break
                    if req.status != complete_status:
                        continue
                    fb = req.buffers.get(stream)
                    if fb is not None and len(fb.planes) > 0:
                        plane = fb.planes[0]
                        rgb = _unpack_mmap_plane_to_rgb(
                            plane.fd,
                            plane.offset,
                            plane.length,
                            actual_w,
                            actual_h,
                            stride,
                            fmt_name,
                        )
                        with self._lock:
                            cur_cfg = copy.deepcopy(self._settings)
                        # libcamera Python reuse() takes 0 arguments (reuses buffers automatically)
                        req.reuse()
                        hw_applied = self._apply_libcamera_controls(lc, ctrl_map, req, cur_cfg, crop_bounds)
                        cam.queue_request(req)

                        self._publish_frame(rgb, hw_applied=hw_applied)
                        now = time.time()
                        dt = max(0.001, now - t_prev)
                        t_prev = now
                        with self._lock:
                            self._fps = round(0.7 * self._fps + 0.3 * (1.0 / dt), 1)
        finally:
            if started:
                try:
                    cam.stop()
                except Exception:
                    pass
                # Drain any cancelled requests left in event_fd before releasing buffers
                try:
                    self._libcamera_cm.get_ready_requests()
                except Exception:
                    pass
            # Release Request -> FrameBuffer references BEFORE freeing allocator
            reqs.clear()
            if allocator is not None and stream is not None:
                try:
                    allocator.free(stream)
                except Exception:
                    pass
            if acquired:
                try:
                    cam.release()
                except Exception:
                    pass

    def get_snapshot_jpeg(self, timeout: float = 3.0) -> bytes:
        self.start()
        deadline = time.time() + timeout
        with self._lock:
            self._last_activity = time.time()
            while not self._latest_jpeg and self._running:
                rem = deadline - time.time()
                if rem <= 0:
                    break
                self._frame_cond.wait(timeout=min(0.25, rem))
            if not self._latest_jpeg:
                raise RuntimeError(self._last_error or "Timeout menunggu frame kamera.")
            return self._latest_jpeg

    def stream_frames(self):
        """Generator yielding JPEG byte frames for HTTP MJPEG streaming."""
        self.start()
        with self._lock:
            self._stream_clients += 1
        last_seq = -1
        try:
            while True:
                with self._lock:
                    self._last_activity = time.time()
                    if not self._running:
                        break
                    if self._frame_seq == last_seq:
                        self._frame_cond.wait(timeout=0.5)
                    if not self._running:
                        break
                    if self._frame_seq != last_seq and self._latest_jpeg:
                        last_seq = self._frame_seq
                        jpg = self._latest_jpeg
                    else:
                        jpg = None
                if jpg is not None:
                    yield jpg
        finally:
            with self._lock:
                self._stream_clients = max(0, self._stream_clients - 1)
                self._last_activity = time.time()

    # ---------- Photo Capture, Gallery & Streamed Download ----------

    def _index_path(self) -> str:
        return os.path.join(self._capture_dir, "index.json")

    def _load_photo_index(self) -> dict[str, Any]:
        try:
            with open(self._index_path(), "r", encoding="utf-8") as f:
                d = json.load(f)
            return d if isinstance(d, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save_photo_index(self, idx: dict[str, Any]) -> None:
        os.makedirs(self._capture_dir, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".idx_", suffix=".tmp", dir=self._capture_dir)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(idx, f, indent=2, ensure_ascii=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self._index_path())
        except Exception:
            if os.path.exists(tmp):
                try:
                    os.unlink(tmp)
                except OSError:
                    pass
            raise

    def capture_photo(self, label: str = "") -> dict[str, Any]:
        self.start()
        deadline = time.time() + 3.5
        with self._lock:
            self._last_activity = time.time()
            while self._latest_rgb is None and self._running:
                rem = deadline - time.time()
                if rem <= 0:
                    break
                self._frame_cond.wait(timeout=min(0.25, rem))
            if self._latest_rgb is None:
                raise RuntimeError(self._last_error or "Belum ada frame kamera untuk ditangkap.")
            rgb_copy = self._latest_rgb.copy()
            cfg_copy = copy.deepcopy(self._settings)
            backend = self._active_backend
            cam_name = self._active_camera_name

        jpg_bytes = encode_rgb_to_jpeg(rgb_copy, quality=95)
        os.makedirs(self._capture_dir, exist_ok=True)
        now = time.time()
        ms = int((now - int(now)) * 1000)
        ts_str = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        clean_lbl = re.sub(r"[^a-zA-Z0-9_-]+", "_", (label or "").strip())[:24].strip("_")
        fname = f"img_{ts_str}_{ms:03d}" + (f"_{clean_lbl}" if clean_lbl else "") + ".jpg"
        full_path = os.path.join(self._capture_dir, fname)

        fd, tmp = tempfile.mkstemp(prefix=".cap_", suffix=".tmp", dir=self._capture_dir)
        try:
            with os.fdopen(fd, "wb") as f:
                f.write(jpg_bytes)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, full_path)
        except Exception:
            if os.path.exists(tmp):
                try:
                    os.unlink(tmp)
                except OSError:
                    pass
            raise

        h, w = rgb_copy.shape[:2]
        entry = {
            "filename": fname,
            "size_bytes": len(jpg_bytes),
            "width": int(w),
            "height": int(h),
            "captured_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
            "backend": backend,
            "camera": cam_name,
            "settings": cfg_copy,
        }
        with self._lock:
            idx = self._load_photo_index()
            idx[fname] = entry
            self._save_photo_index(idx)
        return entry

    def resolve_photo_path(self, filename: str) -> str | None:
        raw = str(filename or "")
        if "/" in raw or "\\" in raw or ".." in raw or "\n" in raw or "\r" in raw:
            return None
        clean = os.path.basename(raw)
        if not _SAFE_PHOTO_RE.match(clean):
            return None
        base_dir = os.path.realpath(self._capture_dir)
        full = os.path.realpath(os.path.join(base_dir, clean))
        if not full.startswith(base_dir + os.sep) or not os.path.isfile(full):
            return None
        return full

    def _quick_photo_count(self) -> int:
        try:
            return sum(1 for fn in os.listdir(self._capture_dir) if _SAFE_PHOTO_RE.match(fn))
        except OSError:
            return 0

    def list_photos(self) -> list[dict[str, Any]]:
        os.makedirs(self._capture_dir, exist_ok=True)
        with self._lock:
            idx = self._load_photo_index()
        items: list[dict[str, Any]] = []
        try:
            names = sorted(os.listdir(self._capture_dir), reverse=True)
        except OSError:
            return []
        for fn in names:
            if not _SAFE_PHOTO_RE.match(fn):
                continue
            full = os.path.join(self._capture_dir, fn)
            try:
                st = os.stat(full)
            except OSError:
                continue
            if not os.path.isfile(full):
                continue
            meta = idx.get(fn, {})
            items.append({
                "filename": fn,
                "size_bytes": int(st.st_size),
                "width": meta.get("width"),
                "height": meta.get("height"),
                "captured_at": meta.get("captured_at") or time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(st.st_mtime)),
                "backend": meta.get("backend", ""),
                "camera": meta.get("camera", ""),
                "settings": meta.get("settings", {}),
            })
        return items

    def delete_photo(self, filename: str) -> bool:
        full = self.resolve_photo_path(filename)
        if not full:
            return False
        try:
            os.unlink(full)
        except FileNotFoundError:
            return False
        clean = os.path.basename(full)
        with self._lock:
            idx = self._load_photo_index()
            if clean in idx:
                idx.pop(clean, None)
                self._save_photo_index(idx)
        return True

    def build_zip_tempfile(self) -> tuple[Any, int]:
        """Build a ZIP archive on a TemporaryFile so large photo sets never spike RPi 5 RAM."""
        photos = self.list_photos()
        tmp = tempfile.TemporaryFile()
        with zipfile.ZipFile(tmp, mode="w", compression=zipfile.ZIP_STORED) as zf:
            for item in photos:
                full = self.resolve_photo_path(item["filename"])
                if full:
                    try:
                        zf.write(full, arcname=item["filename"])
                    except OSError:
                        pass
            zf.writestr("metadata.json", json.dumps(photos, indent=2, ensure_ascii=False))
        size = tmp.tell()
        tmp.seek(0)
        return tmp, size

    def get_status(self) -> dict[str, Any]:
        photo_count = self._quick_photo_count()
        lc_avail = self._get_libcamera_module() is not None
        with self._lock:
            has_csi = bool(self._detected["libcamera"] or self._detected.get("csi_imx219"))
            csi_label = (
                self._detected["libcamera"][0]["model"]
                if self._detected["libcamera"]
                else (self._detected["csi_imx219"][0]["model"] if self._detected.get("csi_imx219") else "")
            )
            return {
                "running": self._running,
                "active_backend": self._active_backend,
                "active_camera": self._active_camera_name,
                "fps": self._fps,
                "stream_clients": self._stream_clients,
                "libcamera_python_ok": lc_avail,
                "detected": copy.deepcopy(self._detected),
                "settings": copy.deepcopy(self._settings),
                "capture_dir": self._capture_dir,
                "photo_count": photo_count,
                "last_error": self._last_error,
                "csi_hint": (
                    f"Kamera {csi_label} terdeteksi & siap untuk live preview, pengaturan WB/Contrast/Cahaya/Zoom/Gamma, dan tangkap foto!"
                    if has_csi
                    else "Belum ada kamera IMX219 terdeteksi. Saat kabel pita CSI dicolok (matikan RPi dulu), tambahkan 'dtoverlay=imx219,cam0' (CAM0) atau 'dtoverlay=imx219' (CAM1) di /boot/firmware/config.txt lalu reboot."
                ),
            }
