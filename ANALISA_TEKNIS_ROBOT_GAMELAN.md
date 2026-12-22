# Analisa Teknis & Arsitektur Pengembangan: Robot Gamelan Dua Lengan (Optimasi Raspberry Pi 5 4GB)

> **Sumber Dokumen Acuan:** `rangkuman_sistem_robot_gamelan_dua_lengan.md`  
> **Target Platform Utama:** Raspberry Pi 5B (**4 GB RAM**) + ROBOTIS OpenRB-150 + Dynamixel MX-106T (TTL)  
> **Tujuan Dokumen:** Evaluasi kritis terhadap desain awal, identifikasi risiko kelistrikan/mekanika/musikalisasi, serta rancangan arsitektur perangkat lunak ROS 2 yang memaksimalkan performa dan determinisme pada RAM 4 GB.

---

## 1. Ringkasan Eksekutif

Secara garis besar, fondasi perangkat keras pada dokumen acuan (**RPi 5 + OpenRB-150 + Dynamixel MX-106T + PSU 12V 25A + tanpa kamera visi + mikrofon kontak piezo**) sudah berada di jalur yang sangat tepat.

Namun, terdapat **empat temuan kritis** yang wajib disesuaikan sebelum perakitan dan penulisan kode dimulai—terutama karena SBC yang digunakan adalah **Raspberry Pi 5 dengan RAM 4 GB**:

1. **MoveIt 2 di Runtime + Desktop GUI = Risiko OOM & Jitter Tempo:** Menjalankan Ubuntu Desktop + MoveIt 2 (`move_group`) + audio Python berat + browser GUI pada RAM 4 GB berisiko besar menyentuh batas RAM (~3,4–4,0 GB), memicu *swap thrashing* dan merusak presisi ketukan gamelan. **Kabar baiknya:** karena posisi bilah gamelan statis (terkunci pada satu rangka), robot **tidak memerlukan MoveIt 2 saat pentas**. Penggantian dengan *Analytical IK / Waypoint Lookup + Deterministic Trajectory Generator* (C++) memangkas penggunaan RAM hingga **< 800 MB total** sekaligus meningkatkan presisi ritme ke level **±5–10 ms**.
2. **Keamanan Kelistrikan & Distribusi Arus MX-106T:** Kabel 21–22 AWG dan rantai *daisy-chain* daya lewat pin Molex 3-pin (rating kontinu ~3A) berisiko panas atau *voltage drop* jika satu lengan menarik >10A saat akselerasi serentak. Diperlukan kabel utama **16–18 AWG**, *power injection* paralel, *bulk capacitor* penahan *back-EMF*, sekring per cabang, dan tombol **E-Stop fisik** yang hanya memutus daya servo (tidak mematikan RPi 5).
3. **Batas Kecepatan MX-106T (45 RPM) terhadap Tempo Gamelan:** Dengan kecepatan puncak 270°/detik, ayunan sudut besar tidak akan mengejar tempo cepat (*seseg* / *peking* / *imbal*). Mekanika dan lintasan harus dirancang dengan **sudut ayun kecil (10°–18°)**, **pre-positioning (look-ahead)**, dan **tap-and-retract** menggunakan *Current-Based Position Control (Protocol 2.0 Mode 5)*.
4. **Karakteristik Akustik & *Irama* Karawitan Jawa:** *Beat tracker* musik Barat gagal mengikuti perubahan *irama* dinamis gamelan (*lancar → tanggung → dados → suwuk*), dan setiap perangkat gamelan memiliki *embat* (frekuensi nada) unik. Sistem audio perlu *causal onset detector* + *adaptive tempo tracker* serta fitur **kalibrasi *embat* bilah**.

---

## 2. Audit Perangkat Keras, Kelistrikan & Keselamatan

### 2.1 Evaluasi Komponen Utama

| Komponen | Evaluasi Desain Awal | Temuan Kritis & Penyesuaian Wajib |
| :--- | :--- | :--- |
| **Raspberry Pi 5B (4 GB RAM)** | Sangat mumpuni dari sisi CPU (4× Cortex-A76 @ 2,4 GHz), tetapi RAM 4 GB tidak cocok untuk stack Desktop + MoveIt 2 + RViz2. | Wajib pakai OS **headless** (Ubuntu Server 24.04 LTS), GUI kiosk ringan, dan node ROS 2 C++ *composable*. Wajib pasang **Active Cooler** resmi agar tidak *thermal throttling* saat pentas. |
| **ROBOTIS OpenRB-150** | Tepat sebagai jembatan TTL; pemisahan daya servo dari jalur 3A papan sudah benar. | Batas baudrate resmi port DYNAMIXEL OpenRB-150 adalah **maksimal 1 Mbps** (margin error 0,000%). Pastikan **jumper daya** sesuai konfigurasi (logic disuplai USB-C 5V dari RPi 5, pin VDD DXL tidak disambung ke +12V servo). |
| **Dynamixel MX-106T** | Torsi besar (8,4 Nm), mendukung pembacaan & kendali arus di Protocol 2.0. | Wajib upgrade firmware ke **MX (2.0)** via *DYNAMIXEL Wizard 2.0* untuk mengaktifkan **Operating Mode 5 (Current-Based Position Control)** serta **Sync Read/Write** cepat. |
| **PSU Switching 12V 25A (300W)** | Cukup untuk operasi normal 4–6 servo, tetapi ketat jika 6 servo akselerasi keras serentak + RPi 5 + LCD. | Worst-case 6× MX-106T *stall* = 31,2A + RPi 5/LCD (~2,5A sisi 12V) ≈ **34A**. PSU 25A rawan *OCP shutdown* mendadak yang ikut mematikan RPi 5. Wajib tambahkan **Bulk Capacitor Bank**, **sekring terpisah**, dan pembatasan *Goal Current* di firmware servo. |
| **LCD 7 Inci** | Disarankan DSI atau HDMI. | Jika memungkinkan pilih **HDMI + USB Touch** (lebih fleksibel dan minim konflik driver di Ubuntu Server/Wayland). Perhitungkan daya LCD (~3–5W) agar tidak menyebabkan *undervoltage* pada RPi 5. |

### 2.2 Perbaikan Kritis Jalur Kelistrikan & Pengkabelan

1. **Koreksi Ukuran Kabel & *Power Injection* Paralel:**
   - Dokumen awal menyarankan kabel **21–22 AWG** untuk mencabang ke servo pertama per lengan lalu *daisy-chain* ke servo berikutnya.
   - **Risiko:** Rating arus aman 22 AWG hanya ~5–7A, dan konektor Molex SPOX 3-pin (50-37-5033) bawaan MX-106T memiliki batas arus kontinu sekitar **~3A per pin**. Mengalirkan arus puncak 2–3 servo MX-106T (10–15A) melalui satu konektor Molex pertama akan menyebabkan *voltage drop*, reset servo (*Input Voltage Error*), atau konektor meleleh.
   - **Solusi:**
     - Gunakan kabel **16–18 AWG** dari PSU/Terminal Blok menuju pangkal masing-masing lengan.
     - Lakukan **Power Injection Paralel (+12V dan GND)** langsung dari *distribution hub* lokal di lengan ke setiap servo (atau maksimal 2 servo per cabang Molex), sementara jalur **DATA (Pin 3)** tetap berantai (*daisy-chain*) rapi tanpa percabangan panjang.
2. **Proteksi *Back-EMF* & Arsitektur Dual-PSU AC 220V (Final):**
   - Karena robot dicolok langsung ke **PLN AC 220V** dan Raspberry Pi 5B sudah memiliki **adaptor 27W USB-C paket lengkap**, **modul step-down 12V→5V tidak diperlukan!**
   - Cabangkan jalur **AC 220V** di boks kontrol ke dua PSU terpisah: **Adaptor RPi 5B** (khusus RPi 5B + LCD 7" + OpenRB-150 logic + USB Mic) dan **PSU 12V 25A** (khusus daya servo MX-106T). Ini memberikan **isolasi kelistrikan 100%** sehingga lonjakan *back-EMF* atau *drop* tegangan servo tidak pernah membuat RPi 5B *restart*.
   - Tetap pasang **Bulk Electrolytic Capacitor** (2× **4700 µF – 10.000 µF / 25V Low-ESR**) + dioda TVS 15V–16V (`1.5KE15A`/`1.5KE16A`) pada terminal blok 12V untuk melindungi servo & PSU 12V dari *back-EMF* pengereman, serta **Single-Point Common Ground** antara Pin 1 (GND) OpenRB-150 dan GND (-12V) PSU. Detail skematik lengkap ada di `SKEMATIK_KELISTRIKAN_DAN_DAYA.md`.
3. **Skema Sekring & Tombol E-Stop Fisik (WAJIB):**
   - Pasang kotak sekring otomotif (*blade fuse*) setelah terminal blok 40A pada jalur servo:
     - **Cabang Lengan Kanan:** Fuse 15A (fast/medium blow)
     - **Cabang Lengan Kiri:** Fuse 15A
   - Pasang **Emergency Stop (E-Stop) NC Pushbutton + Kontaktor/Relay DC 30A** pada jalur **+12V menuju servo** (bukan memutus daya RPi 5!). Saat E-Stop ditekan, kedua lengan langsung berhenti aman tanpa merusak filesystem SD/NVMe RPi 5.
4. **Topologi Bus TTL Half-Duplex (1 Mbps):**
   - Hindari percabangan kabel DATA model bintang (*star*) yang panjang karena sinyal TTL 1 Mbps rentan pantulan (*signal reflection*).
   - Gunakan **Port 1 OpenRB-150 → Lengan Kanan** dan **Port 2 OpenRB-150 → Lengan Kiri** (catatan: port 1–4 OpenRB-150 terhubung paralel ke satu bus UART internal, jadi jaga panjang total kabel sependek mungkin, idealnya < 1,2 m per cabang, dan pisahkan rute kabel DATA dari kabel daya PSU switching).
   - Seragamkan seluruh MX-106T pada **Protocol 2.0**, **Baudrate 1.000.000 bps (nilai `3`)**, dan **Return Delay Time = `0`–`10` µs** (default pabrik 500 µs terlalu lambat untuk kontrol ritmis!).

---

## 3. Strategi Maksimalisasi Raspberry Pi 5 (4 GB RAM)

### 3.1 Mengapa Arsitektur MoveIt 2 Onboard Tidak Disarankan untuk RPi 5 4GB

| Aspek | MoveIt 2 Onboard (Dokumen Awal) | Arsitektur Deterministik Ringan (Rekomendasi) |
| :--- | :--- | :--- |
| **Konsumsi RAM** | ~700 MB – 1,2 GB (belum termasuk Desktop & RViz2) | **~30 – 50 MB** |
| **Waktu Komputasi** | Non-deterministik (20 – 300+ ms, bervariasi tiap rencana) | **Deterministik (< 0,2 ms per siklus)** |
| **Kesesuaian Tempo Musik** | Rawan meleset saat irama cepat/berubah mendadak | Presisi sinkronisasi ketukan **±5–10 ms** |
| **Collision Avoidance** | OMPL + FCL 3D mesh check berulang setiap gerakan | **Zone-Lock & Swept-Volume Interlock** berbasis geometri statis bilah |
| **Kegunaan Akademik / Visualisasi** | Tetap bisa! URDF/SRDF + MoveIt 2 + RViz2 dijalankan **offboard di PC/Laptop** via jaringan ROS 2 untuk simulasi, desain, dan verifikasi lintasan. |

> **Prinsip Kunci:** *Berat saat desain (di PC), super ringan & deterministik saat pentas (di RPi 5 4GB).*

### 3.2 Anggaran Memori (RAM Budget Target: < 20% dari 4 GB)

Kapasitas RAM efektif RPi 5 4 GB adalah **~3.850 MB**. Target penggunaan saat sistem berjalan penuh adalah **< 800 MB**, menyisakan **> 3 GB headroom** untuk OS page cache, buffer audio, dan perekaman *rosbag2*.

| Lapisan Sistem | Pendekatan Berat (Berisiko OOM) | Pendekatan Teroptimasi (RPi 5 4GB) | Estimasi RAM |
| :--- | :--- | :--- | :---: |
| **OS & Kernel** | Ubuntu 24.04 Desktop (GNOME) (~1.300 MB) | **Ubuntu Server 24.04 LTS 64-bit** (tanpa GNOME) | ~260 MB |
| **Display Server (LCD 7")** | GNOME Shell / Xorg penuh | **Wayland `cage`** (single-app kiosk compositor) | ~50 MB |
| **ROS 2 Middleware (RMW)** | FastDDS multi-process (~250 MB) | **CycloneDDS** (`rmw_cyclonedds_cpp`) + **Composable Nodes** (1 container) | ~75 MB |
| **Motion Planner & IK** | MoveIt 2 `move_group` (~800 MB) | C++ **Analytical IK / Calibration LUT + Ruckig/Quintic Generator** | ~35 MB |
| **Hardware Interface** | Python SDK terpisah (~120 MB) | C++ Composable Node (`DynamixelSDK` Sync R/W @ 150–200 Hz) | ~25 MB |
| **Audio DSP (Tempo & Pitch)** | Python + `librosa` + `scipy` (~350 MB) | **C++** (`ALSA`/`PortAudio` + `FFTW3`/Goertzel + Onset PLL) | ~45 MB |
| **Gending Sequencer** | Python framework berat (~150 MB) | C++ / Python minimal (JSON Kepatihan parser + state machine) | ~40 MB |
| **Antarmuka Layar 7"** | Chromium / Electron / RViz2 (~600 MB) | **Qt6 / PySide6 QML** (atau **Slint / Dear ImGui**) native | ~95 MB |
| **TOTAL RUNTIME** | **~3.570 – 4.000+ MB (KRITIS / OOM!)** | **~625 – 750 MB (Sangat Lega & Stabil!)** | **~18% RAM** |

### 3.3 Optimasi Sistem Linux & ROS 2 untuk RPi 5 4GB

1. **OS & Distro ROS 2:**
   - Install **Ubuntu Server 24.04 LTS (arm64)** + **ROS 2 Jazzy Jalisco** melalui paket biner `apt` (`ros-jazzy-ros-base`, bukan `ros-jazzy-desktop-full`!).
   - Nonaktifkan layanan sistem yang tidak perlu saat pentas (`snapd`, `cloud-init`, `ModemManager`, `bluetooth` jika tidak dipakai) untuk menghemat ~100–150 MB RAM dan mencegah *background CPU spike*.
2. **Komunikasi Zero-Copy & RMW Ringan:**
   - Jalankan node inti (`audio_analyzer`, `gending_sequencer`, `motion_executor`, `dxl_hardware_interface`) sebagai **`rclcpp_components` Composable Nodes** di dalam satu proses `component_container_mt` dengan `use_intra_process_comms: true`. Ini menghilangkan overhead serialisasi & alokasi memori antar proses.
   - Setel `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` dan batasi interface jaringan pada `localhost` saat pentas mandiri (kecuali saat debugging dari PC).
3. **Alokasi Core CPU (4× Cortex-A76 @ 2,4 GHz):**
   - **Core 0:** OS, sistem logging, dan jaringan.
   - **Core 1:** Antarmuka layar 7 inci (`cage` + GUI kiosk).
   - **Core 2:** Audio DSP real-time (`SCHED_FIFO` prioritas 70) — latensi stabil < 10 ms.
   - **Core 3 (`isolcpus=3`):** **Control Loop Servo & Motion Executor** (`SCHED_FIFO` prioritas 85, 150–200 Hz) — terisolasi penuh agar ketukan tidak pernah telat karena aktivitas layar atau disk!
4. **Manajemen Memori & Strategi Kompilasi:**
   - Aktifkan **ZRAM** (`systemd-zram-generator`, ukuran 2 GB, kompresi `zstd` atau `lz4`) sebagai penyangga aman tanpa mengorbankan umur microSD.
   - **Strategi Build:** Hindari kompilasi C++ paralel berat langsung di RPi 5 4GB.
     - *Terbaik:* Cross-compile / Docker buildx (`linux/arm64`) di PC/laptop pengembangan, lalu sinkronisasi biner (`rsync`/deb) ke RPi 5.
     - *Jika build lokal di RPi 5:* Wajib gunakan `colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release` dengan `MAKEFLAGS="-j2"` agar compiler `g++` tidak memicu OOM.
5. **Storage & Pendinginan:**
   - Sangat disarankan memakai **NVMe SSD via PCIe HAT** (RPi 5 sudah memiliki port PCIe bawaan) atau minimal **microSD A2 High-Endurance**.
   - Wajib pasang **Active Cooler** agar suhu SoC terjaga < 65°C pada beban kontinu.

---

## 4. Analisa Mekanika, Kinematika & Dinamika Gamelan

### 4.1 Batasan Kecepatan MX-106T (45 RPM) & Cara Mengatasinya

Kecepatan tanpa beban MX-106T pada 12V adalah **45 RPM = 270°/detik (4,71 rad/s)**.

- **Realitas Tempo Gamelan:**
  - *Irama Tanggung / Lancar*: interval ketukan balungan ~300–500 ms.
  - *Irama Seseg / Imbal / Saron Penerus (Peking)*: interval pukulan cepat bisa mencapai **150–220 ms** (4,5–6,5 pukulan/detik).
- **Kalkulasi Ayunan:**
  - Jika sendi harus mengayun turun 30° lalu naik 30° (total 60°), waktu minimum teoretis tanpa inersia sudah `60° / 270°/s = 222 ms`—secara riil dengan akselerasi/deselerasi menjadi **~300–360 ms** (terlalu lambat untuk pukulan cepat!).
  - **Solusi Rekayasa:**
    1. **Ayunan Sudut Kecil (10°–18°):** Dengan panjang lengan tabuh efektif ~18–22 cm, ayunan pergelangan hanya **12°–15°** sudah menghasilkan ketinggian angkat ujung tabuh **~4–5,5 cm** di atas bilah dengan waktu tempuh penuh (turun + pantul) hanya **~90–130 ms**.
    2. **Pre-Positioning (*Look-Ahead Scheduler*):** Karena sistem membaca partitur gending ke depan, segera setelah satu lengan selesai memukul (atau saat lengan lain sedang bertugas), lengan tersebut langsung bergerak halus ke atas posisi nada berikutnya *sebelum* ketukan tiba (*hover-ready*).
    3. **Kompliansi Tabuh & Profil *Tap-and-Retract*:** Jika tabuh kaku menempel terlalu lama pada bilah perunggu/besi, getaran akan teredam (*choked*). Berikan dudukan gagang tabuh yang sedikit elastis (karet/pegas mikro) dan gunakan profil lintasan *ballistic tap* (pukul lalu segera angkat dalam < 25 ms).

### 4.2 Pemanfaatan Fitur Protocol 2.0 MX-106T untuk Ekspresi Karawitan

> **Catatan Terminologi Karawitan:** Pada dokumen acuan tertulis *"peredaman bilah (pathetan)"*. Secara istilah karawitan Jawa, *pathetan* adalah bentuk vokal/instrumen pengantar suasana (laras/pathet), sedangkan teknik menahan/meredam getaran bilah sebelumnya saat memukul bilah baru disebut ***mathet* / *mithet* / *pemathet*** (*nyekel wilah*).

Dengan **Operating Mode 5 (Current-Based Position Control)** pada MX-106T Protocol 2.0:
- **Dinamika *Sora* (Keras) vs *Lirih* (Lembut):** Diatur melalui kombinasi kecepatan pukulan (*Profile Velocity*) dan batas arus (*Goal Current*), tanpa perlu mengubah sudut target bilah.
- **Teknik *Mathet* (Peredaman Bilah):** Tangan peredam (pada Saron/Demung: tangan kiri) dapat diarahkan menyentuh bilah sebelumnya dengan **Goal Current rendah (mis. 150–300 mA)** sehingga mampu meredam getaran logam dengan lembut tanpa membentur keras atau membuat motor *overload*.
- **Proteksi Benturan Otomatis:** Pembacaan `Present Current` di setiap siklus (150–200 Hz) berfungsi sebagai *soft collision detector* jika terjadi pergeseran mekanis atau hambatan fisik.

### 4.3 Dua Opsi Peran OpenRB-150

| Mode | Cara Kerja | Kelebihan | Kekurangan |
| :--- | :--- | :--- | :--- |
| **Opsi A: Transparent Bridge (`usb_to_dynamixel`)** *(Rekomendasi Fase Awal)* | OpenRB-150 menjadi jembatan serial 1 Mbps; RPi 5 menjalankan `DynamixelSDK` Sync Read/Write langsung. | 100% kompatibel dengan *DYNAMIXEL Wizard 2.0* & ekosistem ROS 2 standar; seluruh logika berada di satu bahasa/repo di RPi 5. | Timing kontrol bergantung pada USB latency RPi 5 (tetap sangat cukup di 150–200 Hz dengan `isolcpus` + `SCHED_FIFO`). |
| **Opsi B: Smart Sub-Controller** *(Opsional Optimasi Lanjut)* | RPi 5 mengirim perintah terjadwal tingkat tinggi (`[lengan, target_pos, waktu_eksekusi_us, goal_current]`), OpenRB-150 melakukan interpolasi mikro-detik lokal. | Jitter timing sub-milidetik (< 1 ms); beban CPU RPi 5 nyaris nol. | Memerlukan pengembangan & perawatan firmware C++ khusus di OpenRB-150 (SAMD21). |

### 4.4 Arsitektur 3-Lapis Abstraksi Gending (Modular & Mudah Dikembangkan)

Agar penambahan gending baru tidak perlu mengulang *teach & playback*, pisahkan sistem ke 3 lapisan independen:

1. **Lapisan 1 — Notasi Gending (Format Kepatihan JSON/YAML):**
   - Menyimpan notasi angka (`1, 2, 3, 4, 5, 6, 7`), titik jeda (`.`), oktaf, tanda *mathet*, dinamika (`lirih`/`sedang`/`sora`), dan struktur *gatra/kenongan/gongan* (contoh: Lancaran, Ladrang, Ketawang).
2. **Lapisan 2 — Profil Kalibrasi Instrumen (`instrument_calibration.yaml`):**
   - Menyimpan hasil kalibrasi posisi sendi (*hover*, *strike*, *mathet*) untuk setiap bilah (`Slendro`/`Pelog`) + frekuensi *embat* bilah dalam Hz hasil pengukuran langsung.
3. **Lapisan 3 — Dual-Arm Motion Scheduler & Safety Interlock:**
   - Menerjemahkan antrean nada menjadi lintasan *Minimum-Jerk / Quintic*, memastikan kedua lengan tidak pernah memasuki zona bilah yang saling tumpang tindih (*zone locking*), dan memantau temperatur/tegangan/arus MX-106T secara kontinu.

---

## 5. Analisa Pemrosesan Audio Adaptif (Irama Kendang & Laras)

### 5.1 Pemilihan & Rekayasa Sensor Audio

- **Pilihan Utama (Sangat Direkomendasikan): Mikrofon Kontak / Piezo pada Kendang + USB Sound Card**
  - Lingkungan gamelan memiliki tingkat kebisingan logam sangat tinggi (90–105 dB) dengan *decay* resonansi panjang. Piezo yang ditempel langsung pada bodi/tepi kendang pemandu memberikan isolasi akustik alami terbaik terhadap suara bilah robot sendiri.
  - **Catatan Elektronik Piezo:** Elemen piezo memiliki impedansi tinggi (*high-Z*) dan lonjakan tegangan besar saat kendang dipukul keras. Pastikan input *USB Sound Card* memiliki *gain control* rendah (atau pasang *attenuator/resistor shunt* sederhana ~100 kΩ–1 MΩ / *pad* -10 dB) agar sinyal tidak mengalami *hard clipping* yang merusak deteksi *onset*.
- **Opsi Cadangan: Mikrofon USB Ruangan**
  - Jika terpaksa memakai mikrofon udara, jangan hanya mengandalkan *temporal gating* saat robot memukul. Tambahkan **Bandpass Filter frekuensi rendah (60–350 Hz)** khusus untuk menangkap pukulan *Dhah/Dhang/Thung* kendang (sebab spektrum dominan bilah saron/bonang berada di atas 450 Hz).

### 5.2 Tantangan Khusus DSP Karawitan Jawa

1. **Tracking Tempo Adaptif untuk Perubahan *Irama*:**
   - Hindari library beat-tracking batch/musik Barat (`librosa`) karena lambat, boros RAM, dan mengasumsikan tempo konstan.
   - Rancang pipeline **C++ real-time** (ALSA/PortAudio, buffer 256–512 sample @ 48 kHz → latensi ~5–10 ms):
     - *High-Frequency Content (HFC) / Spectral Flux Onset Detector* (berfokus di pita frekuensi kendang 60–350 Hz).
     - *Adaptive Tempo & Phase Estimator* (berbasis **Phase-Locked Loop [PLL]** atau **Kalman Filter** terhadap *Inter-Onset Interval [IOI]*) yang sanggup mengikuti akselerasi (*seseg*) dan perlambatan (*suwuk*) secara halus dengan *bounds* yang aman agar tidak melompat liar karena noise.
2. **Deteksi *Buka* & Frekuensi Laras (*Kalibrasi Embat*):**
   - Setiap set gamelan Jawa memiliki tangga nada (*embat*) yang unik dan **tidak identik dengan standar A=440 Hz**.
   - Sediakan mode **"Rekam Kalibrasi Embat"** di awal: masing-masing bilah ditabuh sekali, sistem menyimpan frekuensi fundamental (Hz) ke `instrument_calibration.yaml`, lalu saat pentas menggunakan **Bank Filter Goertzel** (sangat ringan, beban CPU < 1%!) yang ditargetkan persis ke frekuensi bilah terkalibrasi untuk mengenali pola *buka* (tanda masuk gending).

---

## 6. Arsitektur Sistem ROS 2 yang Direkomendasikan

```mermaid
flowchart TB
    subgraph PC["PC Pengembangan (Offboard / Opsional)"]
        SIM["MoveIt 2 / RViz2 / Gazebo\n(Validasi URDF & Simulasi)"]
        BUILD["Docker ARM64 Cross-Build\n& Deployment"]
    end

    subgraph RPI["Raspberry Pi 5B — 4 GB RAM (Ubuntu Server 24.04 + ROS 2 Jazzy + CycloneDDS)"]
        direction TB
        subgraph CORE2["Core 2 — Audio RT (SCHED_FIFO 70)"]
            AUDIO["Composable Node: audio_analyzer (C++)\nALSA/PortAudio • Onset PLL • Goertzel Embat"]
        end

        subgraph CORE3["Core 3 (isolcpus=3) — Motion RT (SCHED_FIFO 85, 200 Hz)"]
            SEQ["Composable Node: gending_sequencer\nNotasi Kepatihan • State Machine • Look-Ahead"]
            MOT["Composable Node: motion_executor\nAnalytical IK / LUT • Quintic/Ruckig • Zone Guard"]
            HW["Composable Node: dxl_hardware_interface\nDynamixelSDK Protocol 2.0 • Sync R/W • Mode 5"]
        end

        subgraph CORE1["Core 1 — UI Kiosk"]
            GUI["Wayland cage + Qt6/Slint GUI\nPilih Gending • Kalibrasi • Monitor Servo"]
        end

        AUDIO -->|"/gamelan/tempo_clock\n/gamelan/buka_event"| SEQ
        SEQ -->|"/gamelan/strike_queue"| MOT
        MOT -->|"Intra-Process Zero-Copy"| HW
        GUI <-->|"/gamelan/cmd & /gamelan/telemetry"| SEQ
        HW -->|"/gamelan/servo_health"| GUI
    end

    subgraph HW_EXT["Perangkat Keras Eksternal"]
        MIC["Piezo Kendang +\nUSB Sound Card"]
        LCD["LCD 7 Inci\n(HDMI + USB Touch)"]
        OPENRB["OpenRB-150\n(USB-C Logic 5V, TTL 1 Mbps)"]
        ARMS["MX-106T Lengan Kanan & Kiri\n(Daya 12V Terpisah + Fuse + E-Stop + Cap Bank)"]
    end

    MIC -->|"USB Audio"| AUDIO
    GUI -->|"HDMI / Touch"| LCD
    HW <-->|"USB CDC 1 Mbps"| OPENRB
    OPENRB <-->|"DATA + Common GND"| ARMS
    PC -.->|"ROS 2 LAN (Dev Only)"| RPI
```

### Topik & Kontrak Antarmuka Utama ROS 2

| Topik / Service | Frekuensi Target | Keterangan |
| :--- | :---: | :--- |
| `/gamelan/tempo_clock` | Event / 50 Hz | Estimasi BPM adaptif, fase ketukan (`0.0–1.0`), status *irama*, dan confidence score dari kendang. |
| `/gamelan/buka_event` | Event | Pemicu masuk gending berdasarkan deteksi nada *buka* atau tombol manual. |
| `/gamelan/strike_queue` | Event / 20 Hz | Antrean perintah pukul/peredaman bertanda waktu (*timestamped*): `[arm, bilah_id, action, strike_time, dynamics]`. |
| `/gamelan/servo_health` | 5–10 Hz | Telemetri suhu (°C), tegangan (V), arus puncak (mA), dan *hardware error flags* tiap MX-106T. |
| `/gamelan/safety_estop` | Event (QoS Reliable) | Penghentian lunak (*torque disable* atau kembali ke posisi aman *home*) dari tombol layar/watchdog. |

---

## 7. Revisi Daftar Belanja & Roadmap Pengembangan

### 7.1 Daftar Belanja Tambahan (Disempurnakan — Arsitektur Dual-PSU AC 220V)

- [x] ~~Buck Converter 12V→5V 5A~~ *(**TIDAK DIPERLUKAN** — memakai adaptor bawaan paket RPi 5B langsung dari jalur AC 220V terpisah dari PSU servo)*.
- [x] ~~U2D2 Set Power Hub Board (PHB)~~ *(**TIDAK DIPERLUKAN** — digantikan OpenRB-150 + Terminal Blok 40A)*.
- [ ] **Soket AC IEC C14 + Saklar Utama + Sekring AC** (untuk mencabang 1 kabel PLN ke Adaptor RPi 5B dan PSU 12V 25A secara rapi di boks kontrol).
- [ ] **Terminal Blok Kuningan 40A / Busbar 12V** + **Fuse Box otomotif** (sekring 15A ×2 untuk Lengan Kanan & Kiri).
- [ ] **Tombol Emergency Stop (E-Stop) NC + Relay/Kontaktor DC 30A** khusus pemutus jalur +12V servo.
- [ ] **Bulk Electrolytic Capacitor** (2× 4700µF–10000µF 25V Low-ESR) + **TVS Diode 15V/16V** (`1.5KE15A`/`1.5KE16A`) penahan *back-EMF*.
- [ ] **Kabel silikon 16–18 AWG** (jalur daya utama & *power injection*) + **22 AWG** (jalur sinyal DATA & Common GND) + soket **JST EHR-3** & **Molex 50-37-5033**.
- [ ] **Mikrofon Kontak Piezo (Korg CM-300 / piezo pickup) + USB Sound Card** (+ komponen attenuator sederhana jika sinyal terlalu besar).
- [ ] *(Cek paket RPi 5B)* Pastikan **Active Cooler** sudah terpasang dan adaptor paketnya bertuliskan **5.1V 5A (27W)**.
- [ ] *(Opsional sangat disarankan)* **NVMe SSD + PCIe HAT** untuk RPi 5 (pengganti microSD agar boot cepat dan tahan korupsi daya).

### 7.2 Roadmap Pengembangan Bertahap

| Fase | Fokus Utama | Target Keluaran (*Acceptance Criteria*) |
| :--- | :--- | :--- |
| **Fase 0: Bench Test Kelistrikan & Servo** | Rakit boks Dual-PSU AC 220V (Adaptor RPi 5B + PSU 12V 25A), terminal blok 40A, fuse 15A ×2, E-Stop, cap bank + TVS, dan *Single-Point Common GND* ke OpenRB-150. Update semua MX-106T ke **Protocol 2.0**, 1 Mbps, `Return Delay Time` rendah, ID unik. | Seluruh servo terbaca stabil lewat OpenRB-150 tanpa *packet error*, `vcgencmd get_throttled` = `0x0`, E-Stop memutus daya servo tanpa mematikan RPi 5. |
| **Fase 1: Fondasi OS & ROS 2 (4 GB Optimized)** | Setup Ubuntu Server 24.04 + ROS 2 Jazzy + CycloneDDS + ZRAM + `isolcpus=3` + pipeline build PC→RPi. | Total RAM idle < 350 MB; node dummy berjalan di `component_container_mt` 200 Hz dengan jitter < 1 ms. |
| **Fase 2: Kendali Lengan, Kalibrasi & Mode 5** | Node C++ `dxl_hardware_interface` + kalibrasi bilah (*teach & playback*) + *tap-and-retract* + *mathet* (Mode 5) + *Zone-Lock Collision Guard*. | Kedua lengan menabuh & meredam semua bilah uji secara berulang dengan suara jernih (tidak tercekik), bebas tabrakan, suhu servo terkendali. |
| **Fase 3: Sequencer Notasi Kepatihan** | Parser notasi Kepatihan (JSON/YAML) + pemutaran 1–2 gending penuh dalam mode tempo konstan/terprogram. | Robot memainkan minimal 1 gending utuh (*Lancaran* / *Ladrang*) dengan presisi tempo ±10 ms dan ketahanan jalan 15 menit kontinu. |
| **Fase 4: Audio Adaptif Kendang & *Embat*** | Node C++ audio DSP (Piezo + USB Sound Card), kalibrasi *embat* bilah, pelacakan tempo *irama* adaptif (*lancar/tanggung/seseg/suwuk*), deteksi *buka*. | Robot mampu masuk gending otomatis saat *buka* dan mengikuti percepatan/perlambatan tempo kendang manusia secara stabil. |
| **Fase 5: GUI Kiosk Layar 7" & Uji Pentas** | Antarmuka touchscreen ringan di Wayland `cage` (pilih gending, mode manual/adaptif, kalibrasi cepat, monitor tegangan/suhu/arus servo, soft E-Stop). | Total RAM runtime seluruh sistem **< 800 MB**, boot langsung masuk layar aplikasi, siap demo/pentas. |

---

## 8. Spesifikasi Sistem Terkunci (Hasil Diskusi)

Berdasarkan keputusan desain terbaru, spesifikasi fisik utama proyek telah ditetapkan:

1. **Jenis Instrumen Gamelan Target:** **Gamelan Gangsa Bali 10 Bilah** (dimensi 62 × 24 × 23 cm, 1 baris linier, bilah digantung tali, bentang 10 bilah ±52–54 cm).
2. **Peran Dua Lengan:** **Opsi A — Split-Zone (2 Lengan Penabuh)**:
   - **Lengan Kiri:** menangani **Bilah 1–5** (±26 cm)
   - **Lengan Kanan:** menangani **Bilah 6–10** (±26 cm)
   - Kedua lengan memegang *panggul* identik, memungkinkan pukulan paralel/oktaf, jarak pindah pendek (mengoptimalkan kecepatan 45 RPM MX-106T), dan bebas risiko tabrakan zona.
3. **Konfigurasi Mekanis & Servo:** **3 DOF per lengan** × 2 lengan = **6× Dynamixel MX-106T** *(sudah dimiliki)*. Dengan pembatasan `Goal Current` 2,5–3,5A per servo pada Mode 5, arus puncak total aman di bawah kapasitas PSU 12V 25A.
4. **Arsitektur Daya & Audio Final:** **Dual-PSU AC 220V** (Adaptor bawaan RPi 5B 4GB terpisah dari PSU 12V 25A servo, *tanpa step-down* & *tanpa U2D2 PHB*), E-Stop **`XB2-ES542` 1NC + Relay 12V 40A/80A**, Fuse **Flösser 15A**, serta sensor audio **KORG CM-300 → Teyun Q12 (`INPUT 2`, `HI-Z` ON, `+48V` OFF)**. Detail belanja lengkap tersedia di `BOM_ROBOT_GAMELAN.md`.
