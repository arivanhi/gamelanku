# Bill of Materials (BoM) Final — Robot Gamelan Dua Lengan

Dokumen ini mencatat daftar komponen final **yang masih perlu dibeli** serta ringkasan spesifikasi sistem yang sudah dikunci.

---

## 1. Spesifikasi Sistem Terkunci
- **Instrumen (Fase Uji Coba):** **Gamelan Jawa Saron Mini 7 Nada** (panjang kayu atas ~35 cm, bentang 7 bilah plat logam 2 mm ±20–24 cm, berat 1,3 kg — arsitektur software dibuat modular agar nanti mudah *upgrade* ke Saron/Gangsa ukuran penuh).
- **Konfigurasi Lengan:** **Opsi A — Split-Zone (2 Lengan Penabuh)**
  - **Lengan Kiri:** 3 DOF (3× Dynamixel MX-106T) → Bilah 1–3
  - **Lengan Kanan:** 3 DOF (3× Dynamixel MX-106T) → Bilah 4–7
- **Arsitektur Daya:** **Dual-PSU AC 220V** (Adaptor RPi 5B terpisah dari PSU 12V 25A Servo, *tanpa step-down*, *tanpa U2D2 PHB*)

### Komponen Sudah Dimiliki *(TIDAK masuk daftar belanja)*
- Raspberry Pi 5B (4 GB RAM) — paket lengkap siap pakai (Adaptor USB-C + pendingin)
- LCD 7 Inci
- ROBOTIS OpenRB-150 *(sedang dikirim)*
- 6× Dynamixel MX-106T (3 per lengan)
- Switching PSU 12V 25A (300W)
- Kabel servo & pengkabelan utama

---

## 2. Daftar Belanja (BoM) — Komponen yang Perlu Dibeli

### A. Instrumen Gamelan & Sensor Audio

| No | Item & Kata Kunci Pencarian (Tokopedia/Shopee) | Qty | Estimasi Harga | Catatan Penting |
| :---: | :--- | :---: | :---: | :--- |
| 1 | **Gamelan Jawa Saron Mini 7 Nada (panjang ~35 cm, plat logam 2 mm)** *(Fase Uji Coba)* | 1 set | ~Rp175.000 | **Wajib diklem/baut mati ke alas uji** (bobot cuma 1,3 kg, mudah geser oleh torsi MX-106T). Gunakan `Goal Current` rendah & ujung tabuh ramping. |
| 2 | **Tabuh Saron Mini Tambahan** *(atau buat 2 stik tabuh kayu/silikon ringan yang identik)* | 1–2 pcs | ~Rp15.000–Rp30.000 | Bawaan hanya 1 tabuh; Opsi A butuh **2 ujung tabuh ramping & ringan** (diameter kepala ~1,5–2 cm agar akurat di bilah selebar ~2,5–3 cm). |
| 3 | **KORG Contact Microphone Tuner `CM-300` (`CM300-BK`, Jack 6,35 mm Mono)** | 1 pcs | ~Rp259.000 | Dijepit pada bodi/dudukan kendang pemandu (lebar klip maks. 30 mm). |
| 4 | **USB Audio Interface `Teyun Q12`** *(2-Channel, Input 6,35 mm `HI-Z`)* | 1 unit | ~Rp219.800 | Colok CM-300 ke `INPUT 2`, aktifkan tombol `HI-Z`, matikan `+48V PHANTOM`. |
| 5 | *(Opsional)* **Kabel Ekstensi Gitar 6,35 mm Mono TS (Female–Male) Shielded 3–5 m** | 1 pcs | ~Rp50.000–Rp75.000 | Diperlukan bila jarak kendang pemandu > 1,5 m dari boks robot. |

### B. Sistem Emergency Stop (E-Stop) Spesifik — Jalur +12V DC Servo

> **Jenis E-Stop:** Gunakan kombinasi **Tombol Jamur 22 mm tipe `1NC` (*Twist-to-Release*)** + **Relay Otomotif DC 12V 40A/80A** dengan **soket kabel tebal (minimal 2,0–2,5 mm² / 12–14 AWG)**. Hindari relay set murah berkabel tipis `0,85 mm²` (18 AWG) untuk jalur arus total 25A!

| No | Item & Spesifikasi Tepat | Qty | Estimasi Harga | Catatan Penting |
| :---: | :--- | :---: | :---: | :--- |
| 6 | **Tombol Emergency Stop 22 mm `1NC` (`XB2-ES542`, Push Lock Turn to Release)** *(+ Box 1 Lubang 22 mm jika tidak dipasang di dinding boks kontrol)* | 1 set | ~Rp27.000 (+Rp15rb box) | Sudah terverifikasi tipe **1NC** (Normally Closed). |
| 7 | **Relay Otomotif 4-Pin DC 12V `40A` / `80A` (Bosch / Hella) + Soket Relay Keramik Kabel Tebal (`2,0–2,5 mm²` / 12–14 AWG)** | 1 set | ~Rp30.000–Rp45.000 | Pastikan kabel Pin 30 & Pin 87 **minimal 14 AWG (2,0 mm²)** — jangan pakai set kabel `0,85 mm²`! |
| 8 | **Dioda `1N4007`** (1A 1000V) | 2 pcs | ~Rp1.000 | *Flyback diode* paralel terbalik di Pin 85–86 koil relay (1 dipakai, 1 cadangan). |

### C. Distribusi Daya 12V, Sekring & Proteksi *Back-EMF*

| No | Item & Spesifikasi Tepat | Qty | Estimasi Harga | Catatan Penting |
| :---: | :--- | :---: | :---: | :--- |
| 9 | **Sekring Tancap Besar (DX / Standard ATO) `Flösser Germany 15A`** | 10 pcs | ~Rp33.500 | 2 pcs dipakai (Lengan Kanan 15A + Lengan Kiri 15A), 8 pcs cadangan. |
| 10 | **Fuse Holder Box DX Ceramic (Rumah Sekring Tancap Keramik Besar)** + **Terminal Blok Kuningan 40A** *(2 pcs: +12V & GND)* | 3 pcs holder + 2 pcs terminal | ~Rp45.000–Rp65.000 | Rumah sekring keramik DX (Rp4.750/pcs di toko yang sama dengan Flösser!) tahan panas dan pas 100% dengan sekring DX Big 15A. |
| 11 | **Kapasitor Elco Low-ESR `4700 µF 25V` atau `10.000 µF 25V`** | 2 pcs | ~Rp20.000–Rp30.000 | Dipasang paralel di rel 12V **SEBELUM Relay E-Stop** untuk meredam *voltage drop* & *back-EMF*. |
| 12 | **Dioda TVS `1.5KE15A` atau `1.5KE16A`** *(Unidirectional 1500W)* | 2 pcs | ~Rp10.000–Rp15.000 | Dipasang paralel terbalik di rel 12V **SEBELUM Relay E-Stop** (1 dipakai, 1 cadangan). |

### D. Konektor Sinyal & Panel AC 220V Boks Kontrol

| No | Item & Spesifikasi Tepat | Qty | Estimasi Harga | Catatan Penting |
| :---: | :--- | :---: | :---: | :--- |
| 13 | **Soket `JST EHR-3` (3-Pin, pitch 2,5 mm) + Pin Crimp** | 5 set | ~Rp10.000–Rp15.000 | Colok ke Port DXL 1 & 2 OpenRB-150 (**hanya pasang Pin 1 GND & Pin 3 DATA; Pin 2 dikosongkan!**). |
| 14 | **Soket `Molex 50-37-5033` / SPOX 3-Pin (pitch 2,5 mm)** *(opsional)* | 4 set | ~Rp15.000–Rp25.000 | Diperlukan bila ingin membuat kabel pencabang daya *power injection* tanpa memotong kabel Molex bawaan servo. |
| 15 | **Soket AC `IEC C14` Panel Mount + Saklar Rocker + Holder Fuse AC (10A 250V)** | 1 set | ~Rp25.000–Rp40.000 | Pintu masuk 1 kabel PLN AC 220V ke boks kontrol. |
| 16 | **Saklar Rocker AC 220V 10A Tambahan + Terminal Cabang AC 2-Way** | 1 set | ~Rp20.000–Rp35.000 | Memungkinkan mematikan **PSU 12V 25A servo** secara terpisah sementara **RPi 5B tetap menyala** untuk pemrograman/kalibrasi. |
| 17 | **Paket Skun Ring/Fork (M4–M5) + Selongsong Bakar (*Heatshrink*) + Cable Ties** | 1 paket | ~Rp25.000 | Wajib untuk sambungan daya 12V yang anti-kendor terhadap getaran pukulan gamelan. |

---

## 3. Estimasi Total Biaya Belanja Tambahan

| Kelompok | Estimasi Subtotal |
| :--- | :---: |
| A. Saron Mini 7 Nada + Tabuh Tambahan + Korg CM-300 + Teyun Q12 (+ opsional ekstensi) | ~Rp669.000 – Rp759.000 |
| B. Sistem E-Stop (`XB2-ES542` + Box opsional + Relay Bosch/Hella 40A/80A kabel tebal + 1N4007) | ~Rp58.000 – Rp88.000 |
| C. Fuse Flösser 15A + 3× Fuse Holder DX Keramik + Terminal Blok 40A + Elco + TVS | ~Rp108.500 – Rp143.500 |
| D. Konektor JST/Molex + Panel AC IEC C14 + Saklar + Skun/Heatshrink | ~Rp95.000 – Rp140.000 |
| **TOTAL ESTIMASI BoM TAMBAHAN** | **~Rp930.000 – Rp1.130.000** |

*(Belum termasuk rangka mekanis/bracket dudukan lengan — mis. aluminium extrusion 2020/3030 atau rangka besi/akrilik — yang desainnya akan disesuaikan dengan dimensi lengan 3-DOF).*
