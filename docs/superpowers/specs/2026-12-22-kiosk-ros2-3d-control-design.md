# Desain Sistem: Kiosk App v2 + Node ROS 2 Jazzy + Viewer 3D & Kendali 8 Servo

**Tanggal:** 2026-12-22  
**Target Deploy:** Raspberry Pi 5B (4 GB RAM, Ubuntu 24.04 ARM64, ROS 2 Jazzy, LCD 7" `1024×600`, IP `10.196.88.191`, user `gamelanku`)  
**Cakupan:** Langkah 1 — Fondasi kendali hardware 8-DOF melalui ROS 2 Jazzy, pengaturan perangkat USB (OpenRB-150 & USB Sound Card), dan visualisasi 3D interaktif offline di Kiosk App.

---

## 1. Tujuan & Latar Belakang (*Intent & Why*)

Saat ini di Raspberry Pi 5B sudah berjalan `kiosk_app` (pengatur Wi-Fi layar sentuh + monitor sistem), sementara di folder proyek sudah tersedia model CAD/URDF 8-DOF (`ros2/gamelanku_description`) dan hasil kalibrasi fisik 8 servo (`KALIBRASI_DAN_RUMUS_SERVO.md`). Namun ketiganya belum saling terhubung.

Pembaruan ini menyatukan ketiganya sebagai **Langkah 1** agar operator bisa langsung dari layar sentuh 7 inci (100% offline):
1. Memilih dan menyimpan secara permanen port USB **OpenRB-150** dan **USB Sound Card** (`Teyun Q12`), lengkap dengan *refresh* untuk *hot-plug* dan tes koneksi/level audio.
2. Melihat **gambaran 3D robot 8-DOF** dari model CAD v3 secara *real-time* (bisa diputar & di-zoom dengan jari).
3. Menggerakkan 8 servo (`ID 1–8`) lewat **node ROS 2 Jazzy** di belakang layar secara aman (Mode Simulasi vs Live Hardware, `Torque ON/OFF`, batas kecepatan/arus, dan *Soft E-Stop*), sekaligus mempersiapkan fondasi topik ROS 2 untuk fase pemutar gending dan audio adaptif berikutnya.

---

## 2. Goals, Non-Goals & Anti-Goals

### Goals
- Deploy paket `gamelanku_description` dan paket ROS 2 Jazzy baru **`gamelanku_control`** ke `/home/gamelanku/gamelanku_ws` di RPi 5, berjalan otomatis via systemd (`gamelanku-ros.service`).
- Pengaturan perangkat USB permanen (`/home/gamelanku/.config/gamelanku/hardware.json`) untuk:
  - **OpenRB-150:** pilih port serial (`/dev/serial/by-id/*` dan `/dev/ttyACM*`/`/dev/ttyUSB*` dengan keterangan nama perangkat), pilih baudrate (`1000000` / `57600`), simpan, hubungkan/putuskan, dan *Scan Servo ID 1–8*.
  - **USB Sound Card:** pilih perangkat ALSA input (*capture*) dan output (*playback*) dengan nama asli kartu suara, simpan, dan tampilkan *Audio Level Meter* (VU meter live) untuk uji mikrofon piezo `Korg CM-300 → Teyun Q12`.
- Visualisasi **3D interaktif offline** di tab **Robot** (Three.js + STLLoader lokal, memuat 11 mesh `.stl` + pohon transformasi langsung dari `gamelanku.urdf`).
- Kendali **8 sendi** (`ID 1–8`) melalui node ROS 2 Jazzy menggunakan pemetaan eksak **URDF ↔ Servo Fisik** yang sudah diverifikasi terhadap [KALIBRASI_DAN_RUMUS_SERVO.md](../../../KALIBRASI_DAN_RUMUS_SERVO.md).
- Pembaruan label bilah saron pada Kiosk mengikuti standar pemain gamelan: **Kiri = Bilah 1–3**, **Kanan = Bilah 4–7**, dan label perangkat diperbarui menjadi **8 Servo (`4× MX-106`, `2× MX-64`, `2× MX-28`)**.
- Sinkronisasi kode terbaru di folder lokal proyek (`kiosk_app/`, `ros2/gamelanku_control/`) sekaligus deploy dan verifikasi layanan aktif di RPi 5 (`10.196.88.191`).

### Non-Goals (Ditunda ke Tahap Berikutnya)
- Sequencer notasi gending Kepatihan, deteksi *buka* Goertzel, dan pelacakan tempo kendang adaptif.
- Menjalankan *demo tapping* (`demo_motion.json`) pada servo fisik (demo animasi dikunci **khusus untuk Mode Simulasi** agar lengan fisik tidak menabrak saron sebelum dimensi fisik & posisi saron terkalibrasi).
- Pengubahan firmware pada papan OpenRB-150 (menggunakan sketch `usb_to_dynamixel` standar yang sudah teruji di 1 Mbps / 57600 bps).

### Anti-Goals (Kegagalan Kritis yang Harus Dicegah)
- **Gerakan liar saat boot / connect / nyalakan Torque:** Saat RPi menyala atau node ROS 2 mulai, sistem **wajib masuk Mode Simulasi dengan `Torque OFF`**. Ketika operator beralih ke Mode Live dan menyalakan `Torque ON`, target awal harus disinkronkan terlebih dahulu ke **posisi aktual encoder** masing-masing servo sebelum torsi diaktifkan agar lengan tidak menyentak.
- **Tab Wi-Fi / Sistem ikut mati jika ROS 2 atau OpenRB bermasalah:** Backend `kiosk_app/server.py` harus tetap responsif untuk Wi-Fi dan kontrol daya walau `gamelanku-ros.service` berhenti atau OpenRB tidak tercolok.
- **Konsumsi RAM berlebih atau gagal offline:** Total pemakaian RAM RPi 5 harus tetap **< 1.000 MB** dari 4 GB (saat ini ~603 MB). Semua aset JS/CSS/STL dimuat 100% lokal tanpa akses internet.

---

## 3. Batasan Lingkungan (*Constraints*)

Hasil pengecekan langsung pada RPi 5 (`10.196.88.191`):
- **OS & Hardware:** Ubuntu 24.04 ARM64, RAM 3.982 MB (3.379 MB tersedia + ZRAM 1.990 MB), Disk 20 GB bebas, LCD 7" aktif pada resolusi **`1024×600`** (`card1-HDMI-A-1`) dengan layar sentuh USB.
- **ROS 2 & Dependensi:** ROS 2 Jazzy (`rclpy`, `robot_state_publisher`, `sensor_msgs`, `std_srvs`, `colcon`, `pyserial`, `numpy`, `yaml`) sudah terpasang. Perlu instalasi via `apt`:
  - `ros-jazzy-dynamixel-sdk` (tersedia `4.1.0`)
  - `alsa-utils` (`arecord` / `aplay` untuk deteksi PCM & VU meter live)
  - Menambahkan user `gamelanku` ke grup `audio` (`dialout` sudah dimiliki).
- **Keamanan Jaringan:** `kiosk_app/server.py` tetap terikat ketat ke `127.0.0.1:8080` (tetap bisa diakses dari laptop lewat `ssh -L 8080:127.0.0.1:8080 gamelanku@10.196.88.191`).
- **Keterbatasan Arus & Mode Servo (8 Servo pada PSU 12V 25A & Fuse 15A/lengan) — *Keputusan Pengguna*:**
  - Saat *connect* OpenRB-150 (dalam keadaan `Torque OFF`), `gamelanku_hardware_node` otomatis memeriksa & menyetel EEPROM servo yang terdeteksi online:
    - `MX-106(2.0)` (`ID 1, 4, 5, 6`): Operating Mode **`5`** (*Current-Based Position Control*), `Current Limit` (Addr `38`) & `Goal Current` (Addr `102`) = `750` (~`2,52 A`), `Profile Velocity = 30` (~`6,9 RPM`).
    - `MX-64(2.0)` (`ID 2, 7`): Operating Mode **`5`**, `Current Limit` & `Goal Current` = `600` (~`2,02 A`), `Profile Velocity = 30`.
    - `MX-28(2.0)` (`ID 3, 8`): Operating Mode **`3`** (*Position Control*, tidak memiliki sensor arus), `Profile Velocity = 35`.
  - **Pengaman *multi-turn wrap* Mode 5 (*keputusan teknis*):** Karena Mode 5 memakai posisi `int32` *multi-turn* dan menonaktifkan limit posisi EEPROM, sebelum `Torque ON` node memeriksa `Present Position` (signed `int32`). Jika ada servo online berada di luar rentang satu putaran `[0, 4095]`, `Torque ON` ditolak pada servo tersebut disertai peringatan di UI.
- **Operasi Sebagian Servo (*Partial Bus*) — *Keputusan Pengguna*:**
  - Mode Live mengizinkan operasi pada **subset servo mana saja yang terdeteksi online** (mis. saat menguji 1 servo atau 1 lengan saja). `GroupSyncRead` dan `GroupSyncWrite` disusun dinamis hanya dari daftar ID yang online, dan slider servo yang *offline* otomatis terkunci/abu-abu di UI Kiosk.
- **Kebijakan E-Stop, Pose, Batas Sudut & Pemulihan Error — *Keputusan Keamanan (Our Call)*:**
  - **Soft E-Stop (`estop`):** Langsung mengirim `Torque Enable = 0` ke seluruh ID `1–8` (Sync Write + fallback individual write), mengaktifkan latch `estop_active = true`, dan menghentikan semua perintah gerak/demo.
  - **Reset E-Stop (`clear_estop`):** Hanya melepas latch `estop_active = false` sementara **torsi tetap `Torque OFF`** (tidak pernah aktif otomatis). Operator harus menekan `Torque ON` ulang secara eksplisit (yang otomatis menyinkronkan target awal ke `Present Position` aktual).
  - **Beralih `live → sim` saat `Torque ON`:** UI menampilkan konfirmasi dan node otomatis menurunkan `Torque OFF` sebelum pindah ke Simulasi.
  - **Pemulihan *Hardware Error* (`hw_error != 0`):** Disediakan perintah `reboot_servo` dan tombol **`Reboot`** per servo di sub-tab `Status Servo` (hanya aktif saat `Torque OFF`) untuk membersihkan status *latched shutdown* (Overload/Overheat/Input Voltage) tanpa mematikan seluruh PSU 12V.
  - **Pembatasan Pose di Mode Live:** `Demo 3D` (`demo_motion.json`) dan pose `Ready` (`ready_pose_visual_only`) **dikunci khusus Mode Simulasi** (ditolak node ROS 2 saat `mode == "live"`). Pose **`Home`** ($\theta_0$) diizinkan di Mode Live dengan dialog konfirmasi dan kecepatan pelan.
  - **Pemisahan Batas Sudut Simulasi vs Live:** Mode Simulasi memakai batas `<limit>` penuh dari `gamelanku.urdf` agar animasi `Ready`/`Demo 3D` tidak terpotong; Mode Live memakai batas fisik konservatif terpisah (`live_min_deg` / `live_max_deg` di `hardware.json`), dengan arah ayun **ke dalam badan** (`ID 4` & `ID 6`) dibatasi **`10°`** agar tabuh/sikut tidak membentur tiang tengah aluminium (jarak geometris ~13°–18°). Slider UI otomatis menyesuaikan rentang sesuai mode aktif.

---

## 4. Pendekatan yang Dipertimbangkan (*Approaches*)

1. **Pendekatan A *(Dipilih)* — Node ROS 2 Jazzy (`gamelanku_control`) + Klien `rclpy` Langsung di `kiosk_app/server.py` + Three.js STL Offline**
   - Satu layanan ROS 2 (`gamelanku-ros.service`) menjalankan `gamelanku_hardware_node` + `robot_state_publisher`. `server.py` menjalankan klien `rclpy` ringan di thread latar belakang untuk menjembatani UI Kiosk ↔ ROS 2 tanpa butuh `rosbridge_server`.
   - *Kelebihan:* Hemat RAM (~+80 MB), minim dependensi, 100% offline, dan kontrak topik ROS 2 langsung siap dipakai untuk sequencer gending & audio adaptif di fase berikutnya.
2. **Pendekatan B — `rosbridge_suite` (WebSocket) + `roslibjs` + Three.js**
   - Browser bicara langsung ke ROS 2 lewat server WebSocket terpisah, sementara `server.py` khusus Wi-Fi/sistem.
   - *Alasan tidak dipilih:* Menambah proses & dependensi (`ros-jazzy-rosbridge-suite`, `tornado`, `roslibjs`), konsumsi RAM lebih besar, dan pengaturan USB/ALSA tetap membutuhkan REST API Python sendiri.
3. **Pendekatan C — Kanvas 2D (Tampak Depan & Samping) + Node ROS 2**
   - *Alasan tidak dipilih:* Tidak memenuhi kebutuhan visualisasi model 3D interaktif dari CAD v3 yang sudah tersedia.

---

## 5. Rancangan Arsitektur & Antarmuka

### 5.1 Aliran Data Sistem

```text
[Chromium Kiosk 1024x600 (Three.js 3D + UI Sentuh)]
          │  HTTP REST (127.0.0.1:8080) + Polling ringan
          ▼
[kiosk_app/server.py (Python stdlib + thread rclpy bridge)]
   ├── Wi-Fi (nmcli) & Sistem (vcgencmd / systemctl)
   ├── Deteksi USB Serial (/dev/serial/by-id, /dev/ttyACM*) & ALSA (/proc/asound, arecord -l)
   ├── Simpan config: ~/.config/gamelanku/hardware.json
   ├── Sajikan mesh STL & metadata URDF dari gamelanku_description
   └── ROS 2 Bridge (rclpy):
         pub  /gamelanku/joint_cmd   (sensor_msgs/JointState)
         pub  /gamelanku/control_cmd (std_msgs/String JSON)
         sub  /joint_states          (sensor_msgs/JointState)
         sub  /gamelanku/status      (std_msgs/String JSON)
          │
          ▼  (ROS 2 Jazzy — localhost)
[gamelanku-ros.service]
   ├── robot_state_publisher (memuat gamelanku.urdf)
   └── gamelanku_hardware_node (paket gamelanku_control)
         ├── DynamixelSDK Protocol 2.0 (Sync Read / Sync Write via OpenRB-150)
         ├── Pemetaan URDF (rad) <-> Servo Fisik ID 1..8 (raw 0..4095)
         ├── Mode Simulasi (interpolasi halus + pemutar demo_motion.json)
         └── Monitor Level Audio ALSA (arecord singkat saat uji mikrofon aktif)
```

### 5.2 Pemetaan Eksak URDF ↔ Servo Fisik (`ID 1–8`)

Divalidasi langsung dari FK `gamelanku.urdf` dan percobaan servo 22 Desember 2026:

$$\theta_{\text{servo}} = \theta_0 + s_{\text{urdf}} \cdot \operatorname{deg}(q_{\text{urdf}}), \qquad \text{raw} = \operatorname{round}\!\left(\theta_{\text{servo}} \times \frac{4096}{360}\right)$$
$$q_{\text{urdf}} = \operatorname{rad}\!\left(s_{\text{urdf}} \cdot (\theta_{\text{servo}} - \theta_0)\right)$$

| Joint URDF | Label UI | ID | Model | Mode | $\theta_0$ | $s_{\text{urdf}}$ | Batas Sim (URDF) | Batas Live Awal (`live_min/max`, `deg`) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `left_shoulder_swing_joint` | Bahu Kiri (Depan/Blkg) | **1** | MX-106 | 5 | `180°` | **`-1`** | `[-90°, +90°]` | `[-45°, +30°]` *(depan ≤ 45°, blkg ≤ 30°)* |
| `left_shoulder_pitch_joint` | Bahu Kiri (Luar/Dalam) | **4** | MX-106 | 5 | `180°` | **`+1`** | `[-86°, +69°]` | `[-35°, +10°]` *(luar ≤ 35°, dalam ≤ 10° anti-tiang)* |
| `left_elbow_pitch_joint` | Sikut Kiri | **2** | MX-64 | 5 | `210°` | **`+1`** | `[-92°, +92°]` | `[-45°, +30°]` *(depan ≤ 45°, blkg ≤ 30°)* |
| `left_wrist_pitch_joint` | Pergelangan Kiri | **3** | MX-28 | 3 | `180°` | **`-1`** | `[-86°, +86°]` | `[-35°, +35°]` |
| `right_shoulder_swing_joint` | Bahu Kanan (Depan/Blkg) | **5** | MX-106 | 5 | `130°` | **`-1`** | `[-90°, +90°]` | `[-30°, +45°]` *(blkg ≤ 30°, depan ≤ 45°)* |
| `right_shoulder_pitch_joint` | Bahu Kanan (Luar/Dalam) | **6** | MX-106 | 5 | `174°` | **`-1`** | `[-86°, +69°]` | `[-35°, +10°]` *(luar ≤ 35°, dalam ≤ 10° anti-tiang)* |
| `right_elbow_pitch_joint` | Sikut Kanan | **7** | MX-64 | 5 | `113°` | **`-1`** | `[-92°, +92°]` | `[-45°, +30°]` *(depan ≤ 45°, blkg ≤ 30°)* |
| `right_wrist_pitch_joint` | Pergelangan Kanan | **8** | MX-28 | 3 | `180°` | **`+1`** | `[-86°, +86°]` | `[-35°, +35°]` |

> **Catatan keamanan:** Nilai `live_min_deg`/`live_max_deg` awal di atas sengaja konservatif (khususnya arah ke dalam badan `≤ 10°` agar aman dari tiang tengah) dan dapat disesuaikan langsung di `hardware.json` setelah batas mentok fisik diukur manual. Setiap perintah raw juga dipastikan berada dalam rentang `[100, 3995]`.

### 5.3 File Konfigurasi Permanen (`/home/gamelanku/.config/gamelanku/hardware.json`)

Disimpan bersama agar dibaca baik oleh `kiosk_app` maupun node ROS 2 (dan node gending/audio di fase mendatang):
- `openrb`: `{ "port": "", "baudrate": 1000000, "protocol": 2.0, "auto_connect": false }`
- `audio`: `{ "capture_device": "", "playback_device": "", "sample_rate": 48000 }`
- `motion`: `{ "profile_velocity": 30, "mx106_goal_current": 750, "mx64_goal_current": 600 }`
- `joints`: daftar konfigurasi 8 joint (`urdf_name`, `label`, `arm`, `id`, `model`, `mode`, `home_deg`, `urdf_sign`, `live_min_deg`, `live_max_deg`).
- `poses`: objek pose kustom dalam radian URDF (`home`: semua `0.0`, serta slot opsional `ready_live` jika sudah dikalibrasi fisik).

### 5.4 Kontrak ROS 2 & API Kiosk

**Topik ROS 2 (semua memakai tipe pesan bawaan ROS 2 Jazzy, tanpa custom C++ `rosidl`):**
- `/joint_states` (`sensor_msgs/JointState`, 20 Hz): sumber tunggal posisi 8 joint (encoder aktual saat Live, atau pose simulasi saat Simulasi).
- `/gamelanku/joint_cmd` (`sensor_msgs/JointState`): target posisi 1 atau 8 joint dari Kiosk (atau nanti dari node sequencer gending).
- `/gamelanku/control_cmd` (`std_msgs/String`, JSON): perintah terstruktur:
  - `{"cmd": "set_mode", "mode": "sim" | "live"}`
  - `{"cmd": "set_torque", "enabled": true | false}`
  - `{"cmd": "estop"}` (cut torque `Torque Enable = 0` ke semua ID 1–8 + latch) dan `{"cmd": "clear_estop"}` (buka latch, tetap `Torque OFF`)
  - `{"cmd": "reboot_servo", "id": 1..8}` (khusus saat `Torque OFF` untuk reset error *latched* `hw_error != 0`)
  - `{"cmd": "connect_openrb", "port": "...", "baudrate": 1000000}` / `{"cmd": "disconnect_openrb"}`
  - `{"cmd": "scan_servos"}` (ping ID 1–8 + laporkan model/tegangan)
  - `{"cmd": "go_pose", "pose": "home" | "ready"}` (`ready` ditolak otomatis jika `mode == "live"`!)
  - `{"cmd": "set_speed", "profile_velocity": 30}`
  - `{"cmd": "demo", "action": "start" | "stop"}` *(ditolak otomatis jika `mode == "live"`!)*
  - `{"cmd": "audio_monitor", "enabled": true | false, "device": "hw:X,Y"}`
- `/gamelanku/status` (`std_msgs/String`, JSON, 5 Hz): status ROS 2 node, mode aktif, status koneksi OpenRB, `torque_enabled`, `estop_active`, `demo_running`, telemetri tiap servo `ID 1–8` (`online`, `deg`, `urdf_deg`, `voltage_v`, `temp_c`, `current_ma`, `hw_error`), dan level audio live (`rms_db`, `peak_pct`, `clipping`, `active`).

**Endpoint HTTP Baru di `kiosk_app/server.py`:**
- `GET /api/devices` — memindai serial USB (`/dev/serial/by-id/*` + `/dev/ttyACM*`/`/dev/ttyUSB*` + metadata `udevadm`) dan perangkat ALSA (`capture` & `playback` dari `/proc/asound/cards` + `arecord -l`/`aplay -l`) serta mengembalikan isi `hardware.json`.
- `POST /api/devices/save` — validasi & simpan `hardware.json` (atomic write) lalu kirim perintah reload ke node ROS 2.
- `GET /api/robot/meta` — mengembalikan struktur kinematika dari `gamelanku.urdf` (link, origin xyz/rpy, axis, nama mesh STL), tabel 8 joint + batas sudut, dan daftar preset pose.
- `GET /api/robot/state` — mengembalikan gabungan state terbaru dari `/joint_states` + `/gamelanku/status` + status hidup-tidaknya node ROS 2.
- `POST /api/robot/command` — meneruskan perintah gerak / mode / torque / E-Stop / scan / demo / audio monitor ke ROS 2 node.
- `GET /meshes/<file>.stl` — menyajikan 11 mesh STL aktif dari `gamelanku_description/meshes/` (tervalidasi *path traversal* + cache header).

### 5.5 Tata Letak Layar Sentuh `1024×600`

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│ [GAMELANKU]         [Wi-Fi] [IP: 10.196.88.191] [48°C·18%] [E-STOP] [14:35] │ 50px
├──────┬───────────────────────────────────────────────────────────────────────┤
│Robot │  ┌─ VIEWPORT 3D (Three.js STL ~52%) ─┐ ┌─ KENDALI 8 SERVO (~48%) ───┐ │
│3D    │  │ [SIMULASI / LIVE] [Depan][Iso][Smp]│ │ [Simulasi|Live] [Torque]   │ │
│      │  │                                    │ │ [Home] [Ready] [Demo 3D]   │ │
│Perang│  │      Model 3D Robot 8-DOF          │ │ Speed: [Pelan|Sedang|Cepat]│ │
│kat   │  │      + Saron 7 Bilah               │ │ ─────────────────────────  │ │
│      │  │      (Putar/Zoom dengan jari)      │ │ [Kiri 1-4] [Kanan 5-8] [St]│ │
│Wi-Fi │  │                                    │ │ ID 1 Bahu Dpn  [-][═══][+] │ │
│      │  │                                    │ │ ID 4 Bahu Smp  [-][═══][+] │ │
│Sistem│  │                                    │ │ ID 2 Sikut     [-][═══][+] │ │
│      │  │ Kiri: 1-2-3  |  Kanan: 4-5-6-7     │ │ ID 3 Prglngn   [-][═══][+] │ │
│[Sgr] │  └────────────────────────────────────┘ └────────────────────────────┘ │
└──────┴───────────────────────────────────────────────────────────────────────┘
```

- **Tab `Perangkat` (2 Kartu Sejajar):**
  - **Kartu Kiri — Koneksi OpenRB-150 (USB Serial):** tombol `Pindai USB`, daftar port terdeteksi (tap pilih), pilihan baudrate (`1.000.000 bps` / `57.600 bps`), tombol `Simpan & Hubungkan` / `Putuskan`, tombol `Scan Servo (ID 1–8)` dengan 8 lencana indikator status ID.
  - **Kartu Kanan — USB Sound Card (Audio ALSA):** tombol `Pindai Audio`, pemilih **Input (Mikrofon/Piezo)** dan **Output**, tombol `Simpan`, saklar `Uji Level Input` dengan **VU Meter real-time** + indikator *clipping*.

---

## 6. Yang Diserahkan ke Implementor (*Left to the Builder*)

- Detail pembungkusan *offline bundle* Three.js + STLLoader (versi minimal yang mendukung Chromium Wayland RPi 5 tanpa modul eksternal).
- Pemilihan palet warna material tiap mesh STL (tiang aluminium, servo hitam, tabuh & bilah saron emas/kayu) agar kontras dan selaras dengan tema gelap/emas `kiosk_app`.
- Strategi *throttling* input slider (~15 Hz) agar pergerakan jari terasa responsif tanpa membanjiri HTTP/serial, serta peredaman (*smoothing*) di sisi node ROS 2.
- Detil unit systemd `gamelanku-ros.service` (termasuk `ROS_LOCALHOST_ONLY=1` atau `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` untuk ROS 2 Jazzy) dan penyesuaian `gamelanku-web.service` agar me-source `/opt/ros/jazzy/setup.bash`.
- Penanganan *graceful reconnect* saat kabel USB OpenRB-150 atau Teyun Q12 dicabut-pasang di tengah jalan.
