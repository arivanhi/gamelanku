# GAMELANKU — Robot Gamelan Dua Lengan 8-DOF (ROS 2 Jazzy + Raspberry Pi 5B)

Repositori proyek **Robot Gamelan Dua Lengan 8-DOF** (`4× MX-106(2.0)`, `2× MX-64(2.0)`, `2× MX-28(2.0)`, kontroler **ROBOTIS OpenRB-150**, komputer **Raspberry Pi 5B 4 GB** + **Ubuntu 24.04 / ROS 2 Jazzy**, dan panel sentuh LCD 7 inci + akses LAN).

## Struktur Direktori
- `ros2/gamelanku_control/` — Paket ROS 2 Jazzy (`gamelanku_hardware_node`) untuk kendali 8-DOF DYNAMIXEL Protocol 2.0 (Mode 5 *Current-Based Position Control*, Soft E-Stop, *multi-turn wrap guard*, *Teach Playback*, dan VU meter audio ALSA).
- `ros2/gamelanku_description/` — Model URDF 8-DOF (`gamelanku.urdf`), 11 mesh STL/DAE, konfigurasi *ready pose* & animasi demo.
- `kiosk_app/` — Aplikasi web Kiosk 100% offline & LAN (`http://<IP_RASPI>:8080`):
  - **Tab Robot 3D:** Viewer Three.js offline + kontrol 8 servo Live/Simulasi + E-Stop.
  - **Tab Teaching:** Teach Pendant ala Dobot (*Free-Drive / Tangan Bebas*, Jog presisi, daftar *waypoint*, playback Step/Play/Loop, Ekspor/Impor JSON).
  - **Tab Kamera:** Dashboard uji coba **Sony IMX219** (`ros-jazzy-libcamera` RPi 5 PiSP + V4L2 + Pola Uji) lengkap dengan setting WB, Contrast, Cahaya, Zoom, Gamma, tangkap foto, dan download JPG / ZIP.
  - **Tab Perangkat, Wi-Fi & Sistem:** Pemilih port USB OpenRB-150 & Soundcard ALSA (Teyun Q12), pengatur Wi-Fi layar sentuh, dan monitor sistem RPi 5.
- `openRB/` — Sketch uji & konfigurasi untuk OpenRB-150.
- `cad/` & `foto/` — Aset desain mekanis dan dokumentasi foto perangkat keras.
- `docs/` — Spesifikasi desain & rencana implementasi.
- Dokumentasi teknis:
  - `ANALISA_TEKNIS_ROBOT_GAMELAN.md`
  - `BOM_ROBOT_GAMELAN.md`
  - `SKEMATIK_KELISTRIKAN_DAN_DAYA.md`
  - `WIRING_TEGANGAN_ROBOT_GAMELAN.png`
  - `KALIBRASI_DAN_RUMUS_SERVO.md`

## Sinkronisasi & Build Cepat di Raspberry Pi 5B

```bash
cd ~/gamelanku
git pull --ff-only

cd ~/gamelanku_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 1

sudo systemctl restart gamelanku-ros.service gamelanku-web.service gamelanku-kiosk.service
```
