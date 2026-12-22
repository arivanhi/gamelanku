# Gamelanku Kiosk v2 + ROS 2 Jazzy 8-DOF Control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans (or subagent-driven-development) to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build and deploy the ROS 2 Jazzy `gamelanku_control` hardware/simulation stack and updated offline `kiosk_app` (USB OpenRB-150 & ALSA Sound Card settings, offline Three.js 3D URDF viewer, and safe 8-servo control) to Raspberry Pi 5 (`10.196.88.191`).

**Architecture:** One systemd-managed ROS 2 Jazzy service (`gamelanku-ros.service`) runs `robot_state_publisher` (`gamelanku.urdf`) and `gamelanku_hardware_node` (`rclpy` + `dynamixel_sdk`) using built-in ROS 2 message types (`sensor_msgs/JointState`, `std_msgs/String`) to avoid C++ `rosidl` builds on RPi 5. `kiosk_app/server.py` hosts a lightweight background `rclpy` client thread alongside its existing Wi-Fi/System REST APIs, serves local STL meshes + offline Three.js, and persists shared USB/audio/calibration settings to `/home/gamelanku/.config/gamelanku/hardware.json`.

**Tech Stack:** ROS 2 Jazzy (`rclpy`, `robot_state_publisher`, `ros-jazzy-dynamixel-sdk`), Python 3.12 stdlib HTTP server, ALSA (`alsa-utils` / `/proc/asound`), Three.js (UMD local offline bundle) + custom binary/ASCII STL loader, Chromium + `cage` Wayland kiosk (`1024×600`).

**Spec:** [2026-12-22-kiosk-ros2-3d-control-design.md](../specs/2026-12-22-kiosk-ros2-3d-control-design.md)

## Global Constraints

- Target platform: Raspberry Pi 5B 4 GB RAM, Ubuntu 24.04 ARM64, ROS 2 Jazzy, LCD 7" `1024×600`, `gamelanku@10.196.88.191`.
- 100% offline runtime: zero CDN links in `kiosk_app`; all JS/CSS/STL served locally from `127.0.0.1:8080`.
- Total runtime RAM budget: `< 1,000 MB` of 4 GB (currently ~603 MB idle with kiosk running).
- Startup safety invariant: always boot into `mode = "sim"`, `torque_enabled = false`, `estop_active = false`.
- `MX-106(2.0)` (`ID 1,4,5,6`) Mode `5` (`Goal Current = 750`), `MX-64(2.0)` (`ID 2,7`) Mode `5` (`Goal Current = 600`), `MX-28(2.0)` (`ID 3,8`) Mode `3`; auto-provisioned on connect while `Torque OFF`.
- Partial bus allowed: operate on whichever subset of `ID 1–8` is online; offline joints disabled in UI.
- Soft E-Stop cuts torque (`Torque Enable = 0` on IDs 1–8) + latches `estop_active = true`; `clear_estop` keeps `Torque OFF`.
- `demo` (`demo_motion.json`) and `ready` pose strictly rejected in `live` mode; `home` allowed in `live` with confirmation.
- Separate limits: Simulation uses URDF `<limit>`; Live uses conservative `live_min_deg`/`live_max_deg` (inward roll `ID 4, 6` capped at `<= +10°` for mast clearance) and raw clamp `[100, 3995]`.
- Never log or commit SSH passwords in repository files or systemd units.

## Review Focus

1. **Multi-turn wrap on Mode 5 (`Present Position` outside `[0, 4095]`):** Signed 32-bit position like `-500` or `5000` must reject `Torque ON` for that servo with a clear status warning instead of wrapping or spinning 360°.
2. **Stale/corrupt `hardware.json` or missing directory:** Malformed JSON or missing keys must fall back cleanly to calibrated defaults without crashing `gamelanku_hardware_node` or `server.py`.
3. **ROS 2 node offline while Kiosk runs:** `server.py` must still serve `/api/status`, Wi-Fi, Power, and `/api/devices` without raising 500 or blocking HTTP threads if `gamelanku-ros.service` is stopped.
4. **Live-mode safety rejection of `demo`, `ready`, and `live→sim` torque drop:** Sending `demo` or `ready` in `live` must be rejected by the ROS 2 state machine (not just UI); switching `live→sim` while `Torque ON` must cut torque before switching.
5. **USB hot-unplug mid-Live session:** Serial I/O errors during `SyncRead`/`SyncWrite` must cleanly mark OpenRB disconnected, drop live torque state, and report error status without crashing the node.

---

### Task 1: Shared Calibration & Config Store (`gamelanku_control/config_store.py`)

**Files:**
- Create: `ros2/gamelanku_control/package.xml`
- Create: `ros2/gamelanku_control/setup.py`
- Create: `ros2/gamelanku_control/setup.cfg`
- Create: `ros2/gamelanku_control/resource/gamelanku_control`
- Create: `ros2/gamelanku_control/gamelanku_control/__init__.py`
- Create: `ros2/gamelanku_control/gamelanku_control/config_store.py`
- Test: `ros2/gamelanku_control/tests/test_config_store.py`

**Interfaces:**
- Produces:
  - `DEFAULT_CONFIG_PATH: str` (`~/.config/gamelanku/hardware.json`)
  - `default_hardware_config() -> dict`
  - `load_hardware_config(path: str | None = None) -> dict`
  - `save_hardware_config(cfg: dict, path: str | None = None) -> dict` (atomic temp-file + `os.replace`)
  - `urdf_rad_to_servo_raw(joint_cfg: dict, urdf_rad: float, live: bool = True) -> tuple[int, float, float]` returning `(raw_0_4095, clamped_urdf_rad, servo_deg)`
  - `servo_raw_to_urdf_rad(joint_cfg: dict, raw_signed: int) -> tuple[float, float]` returning `(urdf_rad, servo_deg)`
  - `is_raw_in_single_turn(raw_signed: int) -> bool`

- [ ] **Step 1: Write unit tests in `ros2/gamelanku_control/tests/test_config_store.py`**
  - Verify all 8 joints' `home_deg`, `id`, `model`, `mode`, `urdf_sign`, and `live_min_deg`/`live_max_deg` match Spec Section 5.2 exactly.
  - Verify `urdf_rad_to_servo_raw` for all 8 joints at `0 rad` (`ID 5→1479`, `ID 6→1980`, `ID 7→1286`, `ID 8→2048`, `ID 1→2048`, `ID 4→2048`, `ID 2→2389`, `ID 3→2048`) and signed `+10°` checks (`ID 4/6` inward clamped at `+10°` in `live=True`, unconstrained up to URDF limits in `live=False`).
  - Verify round-trip `urdf_rad_to_servo_raw` → `servo_raw_to_urdf_rad` within `< 0.1°`.
  - Verify corrupt JSON file fallback (Review Focus #2) and atomic save/reload.
  - Verify `is_raw_in_single_turn(-10)` is `False`, `is_raw_in_single_turn(4100)` is `False`, `is_raw_in_single_turn(2048)` is `True` (Review Focus #1).
- [ ] **Step 2: Create ROS 2 `ament_python` skeleton & implement `config_store.py`**
- [ ] **Step 3: Run unit tests locally with `python -m unittest discover -s ros2/gamelanku_control/tests -v`**
  - Expected: ALL PASS.

---

### Task 2: Dynamixel Protocol 2.0 Driver & Safe State Machine (`dxl_driver.py`, `audio_monitor.py`, `hardware_node.py`)

**Files:**
- Create: `ros2/gamelanku_control/gamelanku_control/dxl_driver.py`
- Create: `ros2/gamelanku_control/gamelanku_control/audio_monitor.py`
- Create: `ros2/gamelanku_control/gamelanku_control/hardware_node.py`
- Create: `ros2/gamelanku_control/launch/gamelanku_bringup.launch.py`
- Test: `ros2/gamelanku_control/tests/test_controller_core.py`

**Interfaces:**
- Consumes: `config_store.*`
- Produces:
  - `DynamixelBusDriver` (`connect`, `disconnect`, `scan_servos`, `sync_read_state`, `sync_write_goals`, `set_torque`, `estop`, `reboot_servo`, `set_profile_velocity`)
  - `AlsaLevelMonitor` (`start(device)`, `stop()`, `get_level() -> dict`)
  - `RobotControllerCore` (pure-Python state machine testable without ROS 2 runtime!) with methods: `step(dt_s) -> None`, `handle_control_cmd(payload: dict) -> dict`, `handle_joint_cmd(names: list[str], positions: list[float]) -> None`, `get_joint_state() -> tuple[list[str], list[float]]`, `get_status_dict() -> dict`
  - ROS 2 entrypoint `gamelanku_hardware_node` wrapping `RobotControllerCore` on `/joint_states`, `/gamelanku/status`, `/gamelanku/joint_cmd`, `/gamelanku/control_cmd`.

- [ ] **Step 1: Write unit tests in `ros2/gamelanku_control/tests/test_controller_core.py`** using a fake `DynamixelBusDriver`:
  - Startup defaults: `mode == "sim"`, `torque_enabled == False`, `estop_active == False`.
  - Partial bus (`ID 1,2,3,4` online, `5,6,7,8` offline): `connect` succeeds, `set_torque(True)` succeeds on online subset only, syncs target to `Present Position` before enabling torque.
  - Multi-turn wrap guard (Review Focus #1): servo with `raw = -200` or `raw = 5000` is blocked from `Torque ON` with clear error message.
  - Auto-provisioning Mode 5 on `MX-106`/`MX-64` and Mode 3 on `MX-28` on connect while `Torque OFF`.
  - E-Stop cuts torque (`torque=False`, `estop_active=True`), blocks motion, and `clear_estop` leaves `torque_enabled=False`.
  - `demo` and `go_pose("ready")` rejected in `live` mode; `live→sim` while `Torque ON` automatically cuts torque (Review Focus #4).
  - `reboot_servo` allowed only when `Torque OFF`, rejected when `Torque ON`.
  - Simulated serial disconnect error during `step()` cleanly marks OpenRB disconnected without raising (Review Focus #5).
- [ ] **Step 2: Implement `dxl_driver.py`, `audio_monitor.py`, `hardware_node.py`, and `gamelanku_bringup.launch.py`**
- [ ] **Step 3: Run all unit tests locally**
  - Expected: ALL PASS.

---

### Task 3: Offline Three.js Bundle, URDF Parser, Device Discovery & ROS 2 Bridge in `kiosk_app`

**Files:**
- Create: `kiosk_app/static/vendor/three.min.js` (official Three.js UMD r147 offline bundle)
- Create: `kiosk_app/static/stl_loader.js` (compact binary + ASCII STL parser returning `THREE.BufferGeometry`)
- Create: `kiosk_app/static/viewer3d.js` (offline WebGL URDF kinematic tree viewer with touch orbit/zoom, camera presets, 30 FPS throttled render, and real-time 8-joint update)
- Create: `kiosk_app/device_discovery.py` (USB serial `/dev/serial/by-id/*` + `udevadm` & ALSA `/proc/asound/cards` + `arecord -l`/`aplay -l`)
- Create: `kiosk_app/urdf_parser.py` (parses `gamelanku.urdf` + `ready_pose.yaml` into JSON kinematic tree + STL mesh list)
- Create: `kiosk_app/ros_bridge.py` (non-blocking `rclpy` background client with graceful offline degradation — Review Focus #3)
- Modify: `kiosk_app/server.py` (wire new endpoints `/api/devices`, `/api/devices/save`, `/api/robot/meta`, `/api/robot/state`, `/api/robot/command`, `/meshes/<file>.stl`)
- Test: `kiosk_app/tests/test_kiosk_backend.py`

**Interfaces:**
- Consumes: `gamelanku_control.config_store`, `gamelanku.urdf`, ROS 2 topics `/joint_states`, `/gamelanku/status`, `/gamelanku/joint_cmd`, `/gamelanku/control_cmd`.
- Produces: REST JSON contract per Spec Section 5.4 and `window.GamelankuViewer3D` class (`init(container, meta)`, `setJointPositions(map)`, `setCameraPreset(name)`, `resize()`).

- [ ] **Step 1: Fetch official offline `three.min.js` (r147 UMD) into `kiosk_app/static/vendor/three.min.js` and verify non-empty valid JS**
- [ ] **Step 2: Implement `device_discovery.py`, `urdf_parser.py`, `ros_bridge.py`, and update `server.py`**
- [ ] **Step 3: Write and run `kiosk_app/tests/test_kiosk_backend.py`**
  - Verify `urdf_parser.py` parses actual `ros2/gamelanku_description/urdf/gamelanku.urdf` with all 8 joints and 11 STL meshes.
  - Verify `device_discovery.py` parses mock `arecord -l` / `aplay -l` / `/proc/asound/cards` output cleanly.
  - Verify `server.py` handles `/api/robot/meta`, `/api/robot/state`, `/api/devices`, and path-traversal rejection on `/meshes/../server.py` gracefully even when `rclpy` is unavailable (Review Focus #3).
- [ ] **Step 4: Implement `kiosk_app/static/stl_loader.js` and `kiosk_app/static/viewer3d.js`**

---

### Task 4: Kiosk Touchscreen UI (`1024×600`) — Robot 3D, 8-Servo Sliders & USB/Audio Settings

**Files:**
- Modify: `kiosk_app/static/index.html`
- Modify: `kiosk_app/static/app.js`
- Modify: `kiosk_app/static/style.css`
- Create: `kiosk_app/deploy/gamelanku-ros.service`
- Modify: `kiosk_app/deploy/gamelanku-web.service` (source ROS 2 Jazzy + `~/gamelanku_ws/install/setup.bash`)
- Modify: `kiosk_app/deploy/gamelanku-kiosk.sudoers` (allow `restart gamelanku-ros.service`)
- Modify: `kiosk_app/README.md`

- [ ] **Step 1: Update `index.html`, `style.css`, and `app.js`**
  - Topbar: add persistent red **`E-STOP`** button (and `Reset E-Stop` state badge when latched).
  - Left rail: 4 tabs (`Robot 3D`, `Perangkat`, `Wi-Fi`, `Sistem`).
  - Tab `Robot 3D`: split layout (`52%` 3D Three.js viewport with `Depan`/`Iso`/`Samping` camera buttons + Saron 7-bar map `Kiri 1–3 | Kanan 4–7`; `48%` control panel with `Simulasi`/`Live` switch, `Torque ON/OFF` with confirm modal, `Home`/`Ready`/`Demo 3D`, speed selector `Pelan`/`Sedang`/`Cepat`, sub-tabs `Kiri (ID 1–4)` / `Kanan (ID 5–8)` / `Status Servo` with `Reboot` button per servo).
  - Tab `Perangkat`: OpenRB-150 USB port selector + baudrate + `Simpan & Hubungkan` + `Scan Servo ID 1–8` badges; USB Sound Card ALSA capture/playback selector + `Simpan` + live VU meter toggle.
  - Enforce slider throttling (~15 Hz) and dynamically update slider min/max bounds between `sim` (URDF limits) and `live` (`hardware.json` limits) and disable offline sliders in `live`.
- [ ] **Step 2: Validate JS syntax (`node --check kiosk_app/static/app.js`, `viewer3d.js`, `stl_loader.js`) and local smoke test of `server.py`**

---

### Task 5: Sync Project Docs & 8-Servo Wiring Diagram

**Files:**
- Modify: `KALIBRASI_DAN_RUMUS_SERVO.md` (add verified URDF ↔ ID 1–8 mapping & live soft limits table)
- Modify: `WIRING_TEGANGAN_ROBOT_GAMELAN.png` (update Zone 4 & totals to 8 servos: `ID 1,4,2,3` Left & `ID 5,6,7,8` Right, `4× MX-106 + 2× MX-64 + 2× MX-28`, with Mode 5 current limit note)

- [ ] **Step 1: Update `KALIBRASI_DAN_RUMUS_SERVO.md` and regenerate + visually verify `WIRING_TEGANGAN_ROBOT_GAMELAN.png`**

---

### Task 6: Deploy to Raspberry Pi 5 (`10.196.88.191`) & End-to-End Live Verification

**Files (Remote `/home/gamelanku/`):**
- `/home/gamelanku/gamelanku_ws/src/gamelanku_description`
- `/home/gamelanku/gamelanku_ws/src/gamelanku_control`
- `/home/gamelanku/kiosk_app`
- `/etc/systemd/system/gamelanku-ros.service`
- `/etc/systemd/system/gamelanku-web.service`
- `/etc/sudoers.d/gamelanku-kiosk`

- [ ] **Step 1: Install RPi 5 prerequisites (`ros-jazzy-dynamixel-sdk`, `alsa-utils`, add `gamelanku` to `audio` group)**
- [ ] **Step 2: Transfer `gamelanku_description`, `gamelanku_control`, and `kiosk_app` via tar-over-SSH**
- [ ] **Step 3: Build `~/gamelanku_ws` with `colcon build --parallel-workers 1` and run unit tests on RPi 5**
- [ ] **Step 4: Install & enable `gamelanku-ros.service`, reload `gamelanku-web.service` & `gamelanku-kiosk.service`**
- [ ] **Step 5: End-to-end live verification on RPi 5:**
  - Verify `systemctl is-active gamelanku-ros gamelanku-web gamelanku-kiosk` are all `active`.
  - Verify `ros2 topic list` shows `/joint_states`, `/gamelanku/status`, `/gamelanku/joint_cmd`, `/gamelanku/control_cmd`.
  - Verify `curl http://127.0.0.1:8080/api/robot/meta`, `/api/robot/state`, `/api/devices`, `/meshes/base_link.stl`, and `POST /api/robot/command` (`demo` start/stop & `go_pose ready/home` in Sim mode updates `/joint_states`!).
  - Verify RAM usage (`free -m` < 1,000 MB used) and zero errors in `journalctl -u gamelanku-ros -u gamelanku-web`.
