# Skematik Kelistrikan & Arsitektur Daya (Final: Dual-PSU AC 220V)

Dokumen ini merupakan skematik kelistrikan **final** untuk **Robot Gamelan Dua Lengan** dengan sumber listrik langsung dari **PLN AC 220V** dan perangkat keras yang sudah dimiliki/dipesan:
- **SBC:** Raspberry Pi 5B (4 GB RAM) — paket lengkap (Adaptor 27W USB-C 5,1V 5A + pendingin)
- **Layar:** LCD 7 Inci
- **Sub-Kontroler:** ROBOTIS OpenRB-150 *(dalam pengiriman)*
- **Aktuator:** Dynamixel MX-106T (TTL 3-Pin, 12V)
- **PSU Servo:** Switching PSU 12V 25A (300W)

---

## 1. Keputusan Arsitektur Daya: Dual-PSU AC 220V (Tanpa Step-Down!)

Karena robot selalu menggunakan listrik **PLN AC 220V** dan Raspberry Pi 5B sudah dilengkapi adaptor bawaan paket lengkap, **modul step-down / buck converter 12V→5V TIDAK DIPERLUKAN**.

### Keuntungan Arsitektur Dual-PSU Terpisah:
1. **Isolasi Gangguan 100%:** Lonjakan *back-EMF* pengereman atau *voltage drop* saat 4–6 servo MX-106T bergerak serentak **tidak akan pernah mengganggu atau me-restart Raspberry Pi 5B**.
2. **Aman untuk Storage (SD/NVMe):** Jika PSU 12V 25A mengalami *OCP shutdown* atau tombol **E-Stop** ditekan, hanya daya servo yang terputus—Raspberry Pi 5B tetap menyala stabil.
3. **Lebih Praktis untuk Pengembangan:** Daya servo dapat dimatikan lewat saklar/E-Stop sementara RPi 5B tetap hidup untuk pemrograman, kalibrasi, dan debugging ROS 2.
4. **Hemat Biaya & Lebih Rapi:** Cukup 1 kabel power AC 220V masuk ke boks kontrol (soket IEC C14 + saklar utama), lalu dicabang di dalam boks ke **Adaptor RPi 5B** dan **PSU 12V 25A**.

> **Verifikasi Adaptor Paket RPi 5B:** Pastikan label adaptor bawaan paket bertuliskan **5.1V 5A / 27W (USB-PD)**. Jika adaptor sudah 27W asli, kapasitas total port USB RPi 5B otomatis terbuka di **1,6A**—sangat cukup untuk menyuplai **LCD 7" (~0,6–0,9A)** + **OpenRB-150 logic (~0,05A)** + **USB Sound Card (~0,1A)** = total ~0,8–1,05A. *(Jika adaptor paket ternyata hanya 5V 3A, pertimbangkan upgrade ke adaptor resmi 27W atau beri adaptor 5V 2A terpisah untuk LCD 7").*

---

## 2. Skematik Kelistrikan Lengkap (Dual-PSU AC 220V)

### 2.1 Diagram Blok Sistem Kelistrikan

```mermaid
flowchart LR
    AC["PLN AC 220V\nSoket IEC C14 + Fuse AC + Saklar Utama"]

    %% Jalur 1: Komputer (Terisolasi dari Daya Servo)
    AC -->|"Cabang AC 1"| ADP["Adaptor Resmi/Bawaan RPi 5B\n(USB-C 5.1V 5A / 27W PD)"]
    ADP -->|"USB-C 5.1V 5A"| RPI["Raspberry Pi 5B (4GB)\n+ Active Cooler"]
    RPI <-->|"HDMI + USB Power/Touch"| LCD["LCD 7 Inci"]
    MIC["Piezo Kendang +\nUSB Sound Card"] -->|"USB Audio"| RPI
    RPI <-->|"USB-C (Logic 5V ONLY,\nJumper = USB)"| ORB["ROBOTIS OpenRB-150\n(TTL 1 Mbps)"]

    %% Jalur 2: Khusus Daya Servo MX-106T
    AC -->|"Cabang AC 2\n(Saklar Daya Servo)"| PSU["Switching PSU\n12V 25A (300W)"]
    PSU -->|"+12V & GND (12-14 AWG)"| TB["Terminal Blok Kuningan 40A\n+ Bulk Cap Bank (2x 4700-10000uF 25V)\n+ TVS Diode 1.5KE15A / 1.5KE16A"]

    TB -->|"+12V Utama Servo (14 AWG)"| ESTOP["Tombol E-Stop (NC)\n+ Relay / Kontaktor DC 30A"]
    ESTOP -->|"Fuse 15A (16-18 AWG)"| ARM_R["Lengan Kanan (MX-106T)\nPower Injection +12V & GND"]
    ESTOP -->|"Fuse 15A (16-18 AWG)"| ARM_L["Lengan Kiri (MX-106T)\nPower Injection +12V & GND"]

    %% Single-Point Common Ground & DATA
    TB -.->|"Single-Point Common GND (22 AWG)\n(WAJIB untuk referensi sinyal TTL!)"| ORB
    ORB <-->|"Pin 1 GND + Pin 3 DATA\n(Pin 2 VDD KOSONG!)"| ARM_R
    ORB <-->|"Pin 1 GND + Pin 3 DATA\n(Pin 2 VDD KOSONG!)"| ARM_L
```

### 2.2 Skematik Detail Pengkabelan (Wiring ASCII)

```text
                      [PLN AC 220V]
                            |
             [Soket IEC C14 + Fuse AC + Saklar Utama]
                   |                        |
       (Cabang AC 1: Komputer)    (Cabang AC 2: Daya Servo)
                   |                        |
                   v                [Saklar PSU Servo]
        [Adaptor RPi 5B 27W]                |
        (USB-C 5.1V 5A PD)                  v
                   |                 [PSU 12V 25A]
                   v                   |       |
            [RASPI 5B 4GB]          (+12V)   (GND)   <-- 12–14 AWG
             |    |     |              |       |
   +---------+    |     |       =======+=======+=======  TERMINAL BLOK KUNINGAN 40A
   |              |     |       |      |       |      |  + Pasang paralel di terminal blok:
(HDMI+USB)   (USB Aud)  |       |      |       |      |    • 2x Elco 4700-10000uF 25V Low-ESR
   v              v     |       |      |       |      |    • 1x Dioda TVS 1.5KE15A / 1.5KE16A
[LCD 7"]   [USB Mic/    |       |      |       |      |
            Piezo]      |       |      |       |      +-------------------------+
                        |       |      |       |                                |
                 (USB-C 5V)     |      |       |                          [E-STOP NC]
                        v       |      |       |                          (Relay/Kontaktor DC 30A)
                 [OpenRB-150]   |      |       |                                |
                 * Jumper: USB  |      |       |                     +----------+----------+
                 * VIN: KOSONG! |      |       |                 [FUSE 15A]            [FUSE 15A]
                        |       |      |       |                     | (16-18 AWG)         | (16-18 AWG)
       +----------------+----+  |      |       |                     v                     v
       | Port 1     Port 2   |  |      |       |              [HUB DAYA KANAN]      [HUB DAYA KIRI]
       | Pin1:GND   Pin1:GND |  |      |       |              (Power Injection      (Power Injection
       | Pin2:[NC!] Pin2:[NC!]| |      |       |               paralel ke tiap       paralel ke tiap
       | Pin3:DATA  Pin3:DATA | |      |       |               MX-106T kanan)        MX-106T kiri)
            |  |        |  |    |      |       |                     |                     |
            |  +========+==+====+======+=======+=====================+=====================+== (SINGLE-POINT
            |              |           |                             |                     |    COMMON GND!)
            v              v           |                             v                     v
      [DATA Kanan]   [DATA Kiri]       |                      [+12V/GND Kanan]      [+12V/GND Kiri]
```

### 2.3 Detail Sambungan Pin-ke-Pin: OpenRB-150 (JST) ↔ MX-106T (Molex)

> **PERINGATAN KERAS:** Karena memakai dua PSU terpisah, **Pin 1 (Common GND) WAJIB terhubung** agar sinyal data TTL 1 Mbps terbaca, sedangkan **Pin 2 (VDD +12V) pada soket JST OpenRB-150 WAJIB KOSONG/PUTUS (NC)** agar +12V tidak masuk ke OpenRB-150 maupun USB RPi 5B!

| Pin | Fungsi | Di Soket **OpenRB-150** (JST EHR-3) | Di Soket **MX-106T** (Molex 3-Pin) | Keterangan Pengkabelan |
| :---: | :--- | :--- | :--- | :--- |
| **Pin 1** | **GND** | Hubungkan (kabel 22 AWG) | Hubungkan ke **GND (-12V) Terminal Blok PSU** | **Single-Point Common Ground** — wajib ada sebagai referensi 0V sinyal TTL antara domain RPi/OpenRB dan domain PSU 12V servo. |
| **Pin 2** | **VDD (+12V)** | **BIARKAN KOSONG / PUTUS (NC)!** | Hubungkan langsung ke **+12V PSU (via E-Stop & Fuse 15A)** | **JANGAN PERNAH** menyambungkan +12V PSU ke Pin 2 OpenRB-150! |
| **Pin 3** | **DATA (TTL)** | Hubungkan langsung (kabel 22 AWG) | Hubungkan langsung (*daisy-chain* antar servo per lengan) | Jalur komunikasi *half-duplex* **1 Mbps**. Jaga panjang total < 1,2 m dan jauhkan dari jalur AC 220V / kabel daya servo. |

**Konfigurasi OpenRB-150:**
1. **Jumper Sumber Daya (`USB` vs `VIN(DXL)`):** Posisikan pada **`USB`** (daya logika ~50 mA dari USB RPi 5B).
2. **Terminal Blok `VIN` pada OpenRB-150:** Biarkan **kosong**.
3. **Power Injection Paralel Servo:** Gunakan kabel **16–18 AWG** dari Fuse 15A ke pangkal lengan dan lakukan pencabangan daya (+12V & GND) paralel setiap 1–2 unit MX-106T (karena pin konektor Molex 2,5 mm bawaan MX-106T idealnya hanya ~3A kontinu).

---

## 3. Prosedur Uji Nyala Aman (*Power-Up Checklist*)

Lakukan urutan ini saat pertama kali merakit boks daya dan servo:

- [ ] **Cek Adaptor & RPi 5B Sendiri:** Nyalakan RPi 5B + LCD 7" pakai adaptor bawaan paket, jalankan `vcgencmd get_throttled` saat beban CPU tinggi — pastikan hasilnya **`throttled=0x0`**.
- [ ] **Cek PSU 12V 25A Tanpa Beban:** Nyalakan PSU 12V 25A (tanpa servo terpasang), ukur tegangan dengan multimeter dan setel trimpot `V-ADJ` di **12,0V – 12,2V**.
- [ ] **Cek Kontinuitas Kabel JST ↔ Molex:** Pastikan dengan multimeter:
  - Tidak ada *short* antara `+12V` dan `GND`.
  - **Pin 2 (VDD) di soket JST OpenRB-150 benar-benar terbuka (NC)** — tidak nyambung ke `+12V`.
  - **Pin 1 (GND) OpenRB-150** tersambung bersih ke **GND (-12V) PSU**.
- [ ] **Cek Fungsi E-Stop:** Pastikan saat E-Stop ditekan, tegangan `+12V` ke lengan langsung `0V`, sedangkan **RPi 5B + LCD 7" + OpenRB-150 tetap menyala normal**.
- [ ] **Uji 1 Servo Dulu:** Sambungkan **1 unit MX-106T** untuk uji komunikasi di *DYNAMIXEL Wizard 2.0* (upgrade ke Protocol 2.0, set baudrate `1 Mbps`, ID unik, `Return Delay Time` = `0`–`10` µs) sebelum merangkai seluruh lengan.
