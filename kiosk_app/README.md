# Gamelanku Kiosk App (Raspberry Pi 5B — 4 GB RAM)

Aplikasi web kiosk berbasis **Chromium + Wayland (`cage`)** yang berjalan otomatis di layar LCD 7 inci saat Raspberry Pi 5B menyala—tanpa desktop GNOME, tanpa snap, dan **100% bisa berjalan offline** (tidak butuh internet untuk membuka antarmuka).

## Fitur Utama
- **Tab Robot 3D (Bawaan saat Boot):**
  - Penampil **3D robot gamelan interaktif 100% offline** (Three.js r147 lokal + mesh STL dari `gamelanku_description`, lengkap dengan kontrol sentuh putar/zoom dan tombol *Reset Kamera*).
  - Kendali **8-DOF servo** (*Lengan Kiri* `ID 1,4,2,3` & *Lengan Kanan* `ID 5,6,7,8`), preset pose (`Home`, `Ready` khusus Simulasi, `Demo 3D` khusus Simulasi), saklar mode **`SIMULASI`** vs **`LIVE`**, serta tombol **`TORQUE ON/OFF`** dan **`E-STOP`** permanen di bilah atas.
  - Terhubung langsung ke node ROS 2 Jazzy (`gamelanku_hardware_node` + `robot_state_publisher`) di latar belakang; otomatis menerapkan **Mode 5 (*Current-Based Position Control*)** untuk `MX-106`/`MX-64`, proteksi *multi-turn wrap*, batas aman tiang tengah (`<= +10°`), dan tombol **`Reboot`** servo per ID saat *Torque OFF*.
  - Sub-tab **Status Servo** & peta zona 7 bilah saron (*Kiri* `1–3`, *Kanan* `4–7`).
- **Tab Teaching (ala Dobot / Robot Industri):**
  - Mendukung **Tangan Bebas (*Free-Drive*, `Torque OFF`)** untuk menggerakkan lengan langsung ke posisi bilah saron lalu merekam titik, serta **Jog Presisi (`±1° / ±5°`)** dengan tampilan 3D *real-time*.
  - Menyimpan banyak program & daftar *waypoint* di `~/.config/gamelanku/teach_programs.json` (preset label cepat `B1–B7 Hover/Pukul`, *Move To*, *Timpa/Update*, urutkan `↑/↓`, *Step Prev/Next*, *Play/Pause/Stop/Loop* di node ROS 2, serta **Ekspor & Impor JSON**).
- **Tab Kamera (Uji Coba Sony IMX219 + Download Foto):**
  - Mendukung **Sony IMX219 CSI** secara *native* lewat `ros-jazzy-libcamera v0.8.0` (RPi 5 PiSP), *fallback* USB Webcam (V4L2), dan **Mode Pola Uji Kalibrasi** saat kamera belum terpasang.
  - Pengaturan *real-time* **WB (mode & R/B gain manual)**, **Contrast**, **Cahaya (Brightness, Exposure EV, Shutter & Gain manual)**, **Zoom Digital + Pan (`ScalerCrop`)**, dan **Gamma**, tersimpan di `~/.config/gamelanku/camera.json`.
  - Tangkap foto JPG ke `~/gamelanku_captures/`, lihat galeri, **Download JPG** satuan, atau **Download Semua (.ZIP)** langsung dari browser komputer/laptop.
- **Tab Perangkat (USB OpenRB-150 & Soundcard):**
  - Deteksi otomatis port serial OpenRB-150 (`/dev/serial/by-id/...` & `/dev/ttyACM*`), pilihan *baudrate* (`57600` / `1000000` bps), tombol **Simpan & Hubungkan** dan **Scan Servo ID 1–8**.
  - Deteksi otomatis soundcard USB ALSA (mis. Teyun Q12) untuk perangkat *Capture* & *Playback*, beserta **VU Meter live** dan indikator *clipping* (`>92%`).
  - Pengaturan disimpan persisten dan atomik di `~/.config/gamelanku/hardware.json`.
- **Tab Wi-Fi Layar Sentuh:**
  - Pindai jaringan Wi-Fi sekitar (2.4 GHz & 5 GHz), keyboard layar sentuh bawaan untuk LCD 7 inci (`800×480` & `1024×600`), jaringan tersimpan/tersembunyi, *rollback* otomatis jika sandi salah, dan alamat IP aktif di bilah atas.
- **Tab Sistem:** Monitor suhu CPU, RAM, ZRAM, penyimpanan, status *undervoltage* (`vcgencmd get_throttled`), status ROS 2 & SSH, serta tombol **Mulai Ulang ROS / Kiosk / Reboot / Matikan** dengan konfirmasi.
- **Hemat RAM & Siap Headless:**
  - Backend Python 3 (`http.server` + klien `rclpy` ringan tanpa `rosbridge_server`), terikat hanya ke `127.0.0.1:8080`.
  - Saat LCD tidak terpasang, `start-kiosk.sh` menunggu dengan tenang tanpa memakan CPU/RAM.

## Perintah Berguna di Raspberry Pi 5B

```bash
# Cek status service ROS 2, web & kiosk
sudo systemctl status gamelanku-ros gamelanku-web gamelanku-kiosk

# Lihat log real-time
journalctl -u gamelanku-ros -u gamelanku-web -u gamelanku-kiosk -f

# Mulai ulang node ROS 2 atau tampilan kiosk
sudo systemctl restart gamelanku-ros
sudo systemctl restart gamelanku-kiosk

# Cek konfigurasi perangkat persisten
cat ~/.config/gamelanku/hardware.json

# Cek koneksi Wi-Fi via terminal
nmcli device status
nmcli connection show
```

### Akses Dashboard dari Komputer / Laptop (LAN)
Server web mendengarkan di **`0.0.0.0:8080`** sehingga Anda bisa langsung membuka dashboard **Robot 3D, Teaching, dan Kamera (tangkap & download gambar)** dari browser komputer/laptop pada jaringan Wi-Fi/LAN yang sama:
```text
http://<IP_RASPI>:8080
```
*(Contoh: `http://10.196.88.191:8080` — alamat IP aktif juga tampil di bilah atas layar 7 inci.)*

### Mengaktifkan Kamera CSI Sony IMX219 saat Pertama Dipasang
1. Matikan Raspberry Pi 5 lewat tombol **Sistem → Matikan** sebelum mencolok kabel pita CSI (konektor biru menghadap port USB/Ethernet).
2. Setelah menyala, tambahkan overlay sesuai slot CSI yang dipakai di `/boot/firmware/config.txt` (dan set `camera_auto_detect=0`):
   - Slot `CAM/DISP 0` (dekat USB/Ethernet): `dtoverlay=imx219,cam0`
   - Slot `CAM/DISP 1` (tengah dekat HDMI): `dtoverlay=imx219`
3. Reboot Raspberry Pi 5, lalu buka tab **Kamera** → tekan **Rescan**.

### Keluar ke Terminal dengan Keyboard Fisik
Tekan **`Ctrl + Alt + F2`** untuk berpindah ke console login (kembali ke kiosk dengan **`Ctrl + Alt + F1`**).
