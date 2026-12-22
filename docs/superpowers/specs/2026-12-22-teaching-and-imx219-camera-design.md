# Design Spec: Dobot-Style Teach Pendant & Sony IMX219 Camera Dashboard

**Date:** 2026-12-22  
**Target:** Raspberry Pi 5B (4 GB RAM, Ubuntu 24.04 ARM64, ROS 2 Jazzy) + LAN Desktop Browser (`http://10.196.88.191:8080`) + 7" LCD (`1024×600`)  
**Status:** Proposed for User Approval

---

## 1. Goals & User Decisions

1. **Integrated LAN-Accessible Dashboard (`0.0.0.0:8080`):**
   - Extend the existing Kiosk web app (`kiosk_app/`) with two new top-level tabs: **`Teaching`** and **`Kamera`**.
   - Bind `gamelanku-web.service` to `0.0.0.0:8080` so the user can open `http://10.196.88.191:8080` directly from a laptop/PC on the same network to teach poses, preview the camera, adjust image settings, capture photos, and download them.
   - Keep `E-STOP` permanently visible in the top bar across all tabs on both the 7" LCD and desktop browsers.
   - Responsive layout: compact touch-friendly layout at `1024×600` (7" LCD) and expanded desktop layout at `>= 1200px`.

2. **Dobot-Style Robot Teaching Program (`Teaching` Tab + ROS 2 Engine):**
   - **Dual Teaching Workflow:**
     - **Hand-Guiding (*Free-Drive*):** In Live mode, toggle `Torque OFF (Tangan Bebas)`, physically move the left/right arms to exact saron bar positions while watching real-time encoder angles & 3D preview, and click **Rekam Titik (`+ Rekam`)**.
     - **Precision Jog:** Fine-tune any joint (`ID 1–8`) with `−5° / −1° / +1° / +5°` step buttons (works in both Simulation and Live `Torque ON`).
   - **Multi-Program Waypoint Library (`~/.config/gamelanku/teach_programs.json`):**
     - Create, rename, duplicate, delete programs (seeded with default `"Kalibrasi Bilah Saron"`).
     - Each waypoint stores `{id, name, joints_rad[8], speed (10–120), delay_ms (0–30000)}`.
     - Quick 1-tap label chips (`Home`, `B1 Hover`, `B1 Pukul` .. `B7 Hover`, `B7 Pukul`) for fast touchscreen entry.
     - Per-point actions: **Move To**, **Update (overwrite with current pose)**, **Reorder (↑/↓)**, **Delete**.
     - **Export / Import JSON** directly from browser for backup and future gending sequencer integration.
   - **Safe ROS 2 Playback Engine (`controller_core.py`):**
     - Runs at 20 Hz inside `gamelanku_hardware_node` (independent of browser tab lifecycle).
     - Supports **Step Prev / Step Next** (single-step calibration) and **Play / Pause / Stop / Loop**.
     - In `live` mode: requires confirmation, `Torque ON`, `!estop_active`, strictly enforces `live_min_deg`/`live_max_deg` (including inward mast clearance `ID 4,6 ≤ +10°`), waits for online servos to reach target tolerance (`±0.035 rad` or 6 s timeout) + `delay_ms` before advancing.
     - Any `E-Stop`, `Torque OFF`, mode change, or USB fault immediately aborts playback.
   - **Zero-Extra-RAM 3D Preview:** Re-parents the single existing Three.js `#robot-3d-viewport` container between `tab-home` and `tab-teaching` (no second WebGL context).

3. **Sony IMX219 Camera Test Dashboard (`Kamera` Tab + Capture/Download):**
   - **Verified RPi 5 Ubuntu 24.04 Camera Stack:**
     - Uses `ros-jazzy-libcamera` (`v0.8.0`), already installed with **`ipa_rpi_pisp.so`**, **`imx219.json`**, and Python 3.12 bindings at `/opt/ros/jazzy/lib/python3/dist-packages/libcamera`.
     - 3-tier automatic backend selection in `kiosk_app/camera_manager.py`:
       1. **`libcamera` (Native RPi 5 PiSP — Sony IMX219 CSI):** Uses `CameraManager.singleton()`, `StreamRole.Viewfinder`, POSIX `mmap` on DMA-BUF `plane.fd` with stride handling. Native ISP controls (`AwbEnable`, `AwbMode`, `ColourGains`, `Contrast`, `Brightness`, `ExposureValue`, `AeEnable`, `ExposureTime`, `AnalogueGain`, `ScalerCrop`, `Gamma`).
       2. **`v4l2` (OpenCV `VideoCapture`):** Automatic fallback for USB webcams or USB-adapted IMX219 modules, with software WB/Contrast/Brightness/Zoom/Gamma LUT processing.
       3. **`test_pattern` (Built-in Calibration Pattern):** Available whenever no physical camera is plugged in yet — renders a live 1280×720 Gamelan/ColorChecker test frame through the exact same WB/Contrast/Brightness/Zoom/Gamma pipeline so all controls, Capture, Gallery, and Download can be verified immediately.
   - **Image Controls (All Live + Persistent in `~/.config/gamelanku/camera.json`):**
     - **White Balance (WB):** `Auto`, `Daylight`, `Cloudy`, `Tungsten`, `Fluorescent`, `Indoor`, `Custom` + manual `WB Red Gain` (`0.5–4.0`) & `WB Blue Gain` (`0.5–4.0`).
     - **Contrast:** `0.0 – 2.0` (default `1.0`).
     - **Cahaya (Brightness & Exposure):** `Brightness` (`-1.0 .. +1.0`, default `0.0`), `Exposure EV` (`-2.0 .. +2.0`, default `0.0`), plus optional Manual Exposure (`ae_enable`, `exposure_us`, `analogue_gain`).
     - **Zoom (+ Pan):** Digital zoom `1.0× – 4.0×` + `Pan X / Pan Y` (`-1.0 .. +1.0`) mapped to `ScalerCrop` on IMX219 active array (`3280×2464`) or centered ROI crop in software.
     - **Gamma:** `0.40 – 2.50` (default `1.00`), applied via native `libcamera` Gamma control when supported or fast 256-entry `cv2.LUT` (tracked so never double-applied).
   - **Capture, Gallery & Download (`~/gamelanku_captures/`):**
     - On-demand MJPEG stream (`/api/camera/stream.mjpg`) at 10–15 FPS; auto-idles after 30 s with no active viewers so boot RAM stays low.
     - `Tangkap Foto` saves high-quality JPEG (`img_YYYYMMDD_HHMMSS_mmm.jpg`) with metadata record.
     - Gallery supports preview lightbox, **Download JPG** (single file), **Download Semua (.ZIP)**, and **Hapus** (strict filename validation, zero path traversal).
   - **IMX219 Plug-In Readiness:**
     - `gamelanku-web.service` adds `PYTHONPATH=/opt/ros/jazzy/lib/python3/dist-packages` and `SupplementaryGroups=dialout audio video render`.
     - Dashboard displays live detected camera state and a clear setup card showing how to enable `dtoverlay=imx219,cam0` or `dtoverlay=imx219,cam1` in `/boot/firmware/config.txt` once the CSI ribbon is plugged in.

---

## 2. Architecture & File Map

### ROS 2 Package (`ros2/gamelanku_control/`)
- `gamelanku_control/teach_store.py` (new): Atomic load/save/validate for `~/.config/gamelanku/teach_programs.json` + export/import helpers.
- `gamelanku_control/controller_core.py` (update): Add waypoint move & playback state machine (`teach_move_to`, `teach_play`, `teach_pause`, `teach_resume`, `teach_stop`) with E-Stop/Live safety interlocks and `playback` telemetry in `get_status_dict()`.
- `tests/test_teach_playback.py` (new): Unit tests for Teach store CRUD/export/import, playback progression, Live clamping, E-Stop abort, and Torque OFF abort.

### Kiosk App (`kiosk_app/`)
- `camera_manager.py` (new): 3-tier camera controller (`libcamera` PiSP IMX219 + `v4l2` OpenCV + `test_pattern`), live WB/Contrast/Brightness/EV/Zoom/Pan/Gamma processing, idle auto-stop, photo capture/gallery/ZIP download.
- `server.py` (update): Add Teaching endpoints (`/api/teach/*`), Camera endpoints (`/api/camera/*`), streaming MJPEG handler, and strict input/path validation.
- `deploy/gamelanku-web.service` (update): Bind `GAMELANKU_WEB_HOST=0.0.0.0`, add `PYTHONPATH=/opt/ros/jazzy/lib/python3/dist-packages`, add `render` supplementary group.
- `static/index.html`, `static/style.css`, `static/app.js`, `static/robot_ui.js` (update): Add `Teaching` & `Kamera` nav rail tabs, shared 3D viewport slot switching, LAN URL display, desktop responsive layout (`>= 1200px`).
- `static/teach_ui.js` (new): Dobot-style Teach Pendant UI (Free-Drive toggle, precision jog, 1-tap saron label chips, waypoint table, Step/Play/Pause/Stop/Loop, JSON Export/Import).
- `static/camera_ui.js` (new): Live MJPEG viewer, WB/Contrast/Cahaya/Zoom/Pan/Gamma controls, Capture button, Photo gallery with Download JPG / Download ZIP / Delete.
- `tests/test_camera_and_teach_api.py` (new): Unit tests for image pipeline (WB/Contrast/Brightness/Zoom/Gamma), photo capture/download/ZIP/traversal protection, and Teaching REST API.

---

## 3. Verification Plan
1. **Local & RPi 5 Unit Tests:** All existing 21 tests + new Teach playback & Camera manager/API tests pass (`0` failures).
2. **JS Syntax & Code/Safety Audit:** `node --check` on all JS files + independent security/safety review pass (checking LAN exposure safety, path traversal, finite math, playback E-Stop abort, camera thread/FD leaks).
3. **Live Verification on Raspberry Pi 5B (`10.196.88.191`):**
   - Reachable over LAN from Windows host at `http://10.196.88.191:8080`!
   - End-to-end Teaching round-trip: save 3-point program → `teach_play` in Sim → verify joints progress through waypoints → `E-Stop` aborts playback immediately → export JSON returns valid downloadable file.
   - End-to-end Camera round-trip: start preview (`test_pattern` while CSI cable unplugged) → tweak WB, Contrast, Brightness, Zoom, Gamma → verify `/api/camera/snapshot.jpg` & `/api/camera/stream.mjpg` return valid JPEG frames → `POST /api/camera/capture` → download single JPG & `download_all.zip` → delete test photo cleanly.
   - Verify RAM stays `< 1.1 GB` on RPi 5B with idle camera auto-stop active.
