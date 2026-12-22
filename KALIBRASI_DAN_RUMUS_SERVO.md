# Kalibrasi Awal & Rumus Konversi Sudut Servo — Robot Gamelan Dua Lengan (8-DOF)

> **Tanggal Percobaan:** 22 Desember 2026  
> **Konfigurasi Aktual:** **2 Lengan × 4 DOF = 8 Servo DYNAMIXEL** (`4× MX-106(2.0)`, `2× MX-64(2.0)`, `2× MX-28(2.0)`) — Protocol 2.0  
> **Resolusi Encoder MX(2.0):** `0 – 4095` (`4096 step / 360°` = `0,08789°/step`, titik tengah `180° = 2048`)

---

## 1. Data Hasil Percobaan (Mentah)

### A. Tangan Kanan (`ID 5, 6, 7, 8`)

| ID | Tipe Servo | Label Percobaan | Sumbu Kinematika | Posisi Awal ($\theta_0$) | Raw Awal (`0–4095`) | Jika Sudut `< θ₀` | Jika Sudut `> θ₀` |
| :---: | :---: | :--- | :--- | :---: | :---: | :--- | :--- |
| **5** | `MX-106(2.0)` | Bahu kanan | `shoulder_pitch_R` | **130°** | `1479` | Jalan **ke depan** | Jalan **ke belakang** |
| **6** | `MX-106(2.0)` | Lengan kanan | `shoulder_roll_R` | **174°** | `1980` | Jalan **ke kiri** (ke dalam badan) | Jalan **ke kanan** (ke luar badan) |
| **7** | `MX-64(2.0)` | Sikut kanan | `elbow_pitch_R` | **113°** | `1286` | Jalan **ke belakang** | Jalan **ke depan** |
| **8** | `MX-28(2.0)` | Pergelangan tangan kanan | `wrist_pitch_R` | **180°** | `2048` | Jalan **ke depan** | Jalan **ke belakang** |

### B. Tangan Kiri (`ID 1, 4, 2, 3`)

| ID | Tipe Servo | Label Percobaan | Sumbu Kinematika | Posisi Awal ($\theta_0$) | Raw Awal (`0–4095`) | Jika Sudut `< θ₀` | Jika Sudut `> θ₀` |
| :---: | :---: | :--- | :--- | :---: | :---: | :--- | :--- |
| **1** | `MX-106(2.0)` | Lengan kiri | `shoulder_pitch_L` | **180°** | `2048` | Jalan **ke belakang** badan | Jalan **ke depan** badan |
| **4** | `MX-106(2.0)` | Bahu kiri | `shoulder_roll_L` | **180°** | `2048` | Jalan **ke kiri** (ke luar badan) | Jalan **ke kanan** (ke dalam badan) |
| **2** | `MX-64(2.0)` | Sikut kiri | `elbow_pitch_L` | **210°** | `2389` | Jalan **ke depan** badan | Jalan **ke belakang** badan |
| **3** | `MX-28(2.0)` | Pergelangan tangan kiri | `wrist_pitch_L` | **180°** | `2048` | Jalan **ke belakang** | Jalan **maju ke depan** |

---

## 2. Temuan Penting dari Data Kalibrasi

1. **Penamaan "Bahu" vs "Lengan" Terbalik Antara Kanan dan Kiri (Wajib Waspada di Kode!):**
   - Pada **Tangan Kanan**, `ID 5` ("bahu kanan") menggerakkan sumbu **depan/belakang (Pitch)** dan `ID 6` ("lengan kanan") menggerakkan sumbu **kiri/kanan dalam–luar (Roll/Swing)**.
   - Pada **Tangan Kiri**, justru `ID 1` ("lengan kiri") yang menggerakkan sumbu **depan/belakang (Pitch)** dan `ID 4` ("bahu kiri") yang menggerakkan sumbu **kiri/kanan dalam–luar (Roll/Swing)**.
   - **Pasangan sumbu simetris yang sebenarnya:**
     - **Shoulder Pitch (Depan / Belakang):** `ID 5` (Kanan) $\leftrightarrow$ `ID 1` (Kiri)
     - **Shoulder Roll (Luar / Dalam):** `ID 6` (Kanan) $\leftrightarrow$ `ID 4` (Kiri)
     - **Elbow Pitch (Depan / Belakang):** `ID 7` (Kanan) $\leftrightarrow$ `ID 2` (Kiri)
     - **Wrist Pitch (Depan / Belakang):** `ID 8` (Kanan) $\leftrightarrow$ `ID 3` (Kiri)
2. **Simetri Cermin Sempurna (`Mirror Symmetry`):**
   - Seluruh 4 pasang sendi antara Tangan Kanan dan Tangan Kiri memiliki **tanda arah yang saling berlawanan persis** (`+1` vs `-1`) untuk gerak anatomis (*depan/belakang* dan *keluar/masuk badan*). Ini normal secara mekanis karena kedua lengan terpasang saling mencerminkan.
   - Khusus sumbu horizontal kiri–kanan (`ID 6` & `ID 4`), keduanya **searah** terhadap koordinat dunia: **menambah sudut (`+`) = bergeser ke kanan**, **mengurangi sudut (`-`) = bergeser ke kiri**!
3. **Catatan Daya 8 Servo (4-DOF/Lengan) terhadap PSU 12V 25A & Fuse 15A:**
   - Dengan 4 servo per lengan (`2× MX-106 + 1× MX-64 + 1× MX-28`), arus *stall* teoretis mencapai **`15,9 A` per lengan** (`31,8 A` total 2 lengan).
   - **Wajib** membatasi `Goal Current` (Mode 5) pada `MX-106` & `MX-64` (mis. maks. `2,5 – 3,0 A` per servo) sehingga puncak arus tiap lengan tetap di bawah `~10 A` (aman untuk Fuse `15A` per lengan dan PSU `25A` total).
   - `MX-28(2.0)` (`ID 3` & `ID 8`) tidak memiliki sensor arus, sehingga tetap memakai **Mode 3 (*Position Control*)**.

---

## 3. Rumusan Matematika Standar (Unified Joint Frame)

Agar kode kontrol tidak pusing menghadapi perbedaan posisi awal ($\theta_0$) dan arah putar tiap servo, tetapkan satu **konvensi koordinat sendi standar $q$ (dalam derajat)**:

### Konvensi Arah Standar
- **Sendi Pitch (`shoulder_pitch`, `elbow_pitch`, `wrist_pitch`):**
  - $q > 0$ = bergerak **maju ke depan badan** (menuju / menurunkan tabuh ke bilah)
  - $q = 0$ = **posisi awal (*home*)**
  - $q < 0$ = bergerak **mundur ke belakang badan**
- **Sendi Roll / Abduction (`shoulder_roll`):**
  - **Konvensi Anatomis ($q_{\text{roll}}$):** $q_{\text{roll}} > 0$ = **membuka ke luar badan**, $q_{\text{roll}} < 0$ = **menutup ke dalam badan**.
  - **Konvensi Horizontal Dunia ($q_{\text{kanan}}$):** $q_{\text{kanan}} > 0$ = **bergeser ke kanan** (menyapu bilah ke kanan), $q_{\text{kanan}} < 0$ = **bergeser ke kiri**.

### Rumus Umum

1. **Forward Mapping (Sudut Perintah $q \rightarrow$ Sudut Servo $\theta_{\text{servo}}$):**
   $$\theta_{\text{servo}, i} = \theta_{0, i} + s_i \cdot q_i$$

2. **Inverse Mapping (Pembacaan Servo $\theta_{\text{servo}} \rightarrow$ Sudut Sendi $q$):**
   $$q_i = s_i \cdot (\theta_{\text{servo}, i} - \theta_{0, i})$$

3. **Konversi Derajat $\leftrightarrow$ Nilai Raw DYNAMIXEL Protocol 2.0 (`0 – 4095`):**
   $$\text{raw}_i = \operatorname{round}\!\left(\theta_{\text{servo}, i} \times \frac{4096}{360}\right), \qquad \theta_{\text{servo}, i} = \text{raw}_i \times \frac{360}{4096}$$

---

## 4. Tabel Rumus Eksplisit per ID Servo

| Sumbu Standar | Tangan | ID | Tipe | $\theta_0$ | Tanda $s_i$ *(Konvensi Anatomis)* | Rumus Perintah $\theta_{\text{servo}}$ (Derajat) | Rumus Raw (`0–4095`) | Rumus Pembacaan $q$ (Derajat) |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- | :--- | :--- |
| `shoulder_pitch_R` | Kanan | **5** | MX-106 | `130°` | **`-1`** (`+` = depan) | $\theta_5 = 130 - q_{\text{sh\_p,R}}$ | `round((130 - q) * 11.3778)` | $q = 130 - \theta_5$ |
| `shoulder_roll_R` | Kanan | **6** | MX-106 | `174°` | **`+1`** (`+` = luar/kanan) | $\theta_6 = 174 + q_{\text{sh\_r,R}}$ | `round((174 + q) * 11.3778)` | $q = \theta_6 - 174$ |
| `elbow_pitch_R` | Kanan | **7** | MX-64 | `113°` | **`+1`** (`+` = depan) | $\theta_7 = 113 + q_{\text{elb,R}}$ | `round((113 + q) * 11.3778)` | $q = \theta_7 - 113$ |
| `wrist_pitch_R` | Kanan | **8** | MX-28 | `180°` | **`-1`** (`+` = depan) | $\theta_8 = 180 - q_{\text{wrs,R}}$ | `round((180 - q) * 11.3778)` | $q = 180 - \theta_8$ |
| `shoulder_pitch_L` | Kiri | **1** | MX-106 | `180°` | **`+1`** (`+` = depan) | $\theta_1 = 180 + q_{\text{sh\_p,L}}$ | `round((180 + q) * 11.3778)` | $q = \theta_1 - 180$ |
| `shoulder_roll_L` | Kiri | **4** | MX-106 | `180°` | **`-1`** (`+` = luar/kiri) | $\theta_4 = 180 - q_{\text{sh\_r,L}}$ | `round((180 - q) * 11.3778)` | $q = 180 - \theta_4$ |
| `elbow_pitch_L` | Kiri | **2** | MX-64 | `210°` | **`-1`** (`+` = depan) | $\theta_2 = 210 - q_{\text{elb,L}}$ | `round((210 - q) * 11.3778)` | $q = 210 - \theta_2$ |
| `wrist_pitch_L` | Kiri | **3** | MX-28 | `180°` | **`+1`** (`+` = depan) | $\theta_3 = 180 + q_{\text{wrs,L}}$ | `round((180 + q) * 11.3778)` | $q = \theta_3 - 180$ |

> **Catatan Konvensi Horizontal Dunia (Menyapu Bilah Gamelan):**  
> Jika untuk `shoulder_roll` ingin memakai arah **`+` = ke kanan** dan **`-` = ke kiri** pada kedua lengan sekaligus, maka:
> - **Lengan Kanan (ID 6):** $\theta_6 = 174^\circ + q_{\text{kanan,R}}$ (`s = +1`)
> - **Lengan Kiri (ID 4):** $\theta_4 = 180^\circ + q_{\text{kanan,L}}$ (`s = +1`)

### Contoh Verifikasi Gerakan Simetris
Misalkan kedua lengan diperintahkan melakukan **gerakan identik**: bahu maju `+15°`, buka keluar `+10°`, sikut maju `+20°`, pergelangan maju `+12°`:

| Sendi | Perintah $q$ | Target Tangan Kanan | Target Tangan Kiri |
| :--- | :---: | :--- | :--- |
| Shoulder Pitch | `+15°` (depan) | **ID 5** = `130 - 15` = **`115°`** (`1308`) | **ID 1** = `180 + 15` = **`195°`** (`2219`) |
| Shoulder Roll | `+10°` (keluar) | **ID 6** = `174 + 10` = **`184°`** (`2094`) | **ID 4** = `180 - 10` = **`170°`** (`1934`) |
| Elbow Pitch | `+20°` (depan) | **ID 7** = `113 + 20` = **`133°`** (`1513`) | **ID 2** = `210 - 20` = **`190°`** (`2162`) |
| Wrist Pitch | `+12°` (depan) | **ID 8** = `180 - 12` = **`168°`** (`1911`) | **ID 3** = `180 + 12` = **`192°`** (`2185`) |

---

## 4B. Pemetaan Sendi URDF ROS 2 (`gamelanku.urdf`) ↔ Servo Fisik (`hardware.json`)

Paket ROS 2 `gamelanku_control` (dan Kiosk 3D Viewer) memakai nama sendi dan sumbu rotasi dari `ros2/gamelanku_description/urdf/gamelanku.urdf` yang sudah diverifikasi terhadap *forward kinematics* (FK) model 3D. Konversi antara sudut URDF $q_{\text{urdf}}$ (radian) dan nilai raw DYNAMIXEL (`0–4095`) adalah:

$$\theta_{\text{servo}} = \theta_0 + s_{\text{urdf}} \cdot \operatorname{deg}(q_{\text{urdf}}), \qquad \text{raw} = \operatorname{round}\!\left(\theta_{\text{servo}} \times \frac{4096}{360}\right)$$

| Nama Sendi URDF (`gamelanku.urdf`) | Lengan | ID | Model | Mode | Limit Arus (raw / A) | $\theta_0$ | $s_{\text{urdf}}$ | Batas Aman Live (`deg`) | Catatan Arah FK (`+q_urdf`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `left_shoulder_swing_joint` | Kiri | **1** | MX-106 | `5` | `750` (~2,52 A) | `180°` | **`-1`** | `-45° .. +30°` | `-` maju ke depan (bilah) |
| `left_shoulder_pitch_joint` | Kiri | **4** | MX-106 | `5` | `750` (~2,52 A) | `180°` | **`+1`** | `-35° .. +10°` | `+` masuk ke dalam (**dibatasi ≤ +10° aman tiang tengah**) |
| `left_elbow_pitch_joint` | Kiri | **2** | MX-64 | `5` | `600` (~2,02 A) | `210°` | **`+1`** | `-45° .. +30°` | `-` maju ke depan |
| `left_wrist_pitch_joint` | Kiri | **3** | MX-28 | `3` | `—` | `180°` | **`-1`** | `-35° .. +35°` | `-` maju ke depan |
| `right_shoulder_swing_joint` | Kanan | **5** | MX-106 | `5` | `750` (~2,52 A) | `130°` | **`-1`** | `-30° .. +45°` | `+` maju ke depan (bilah) |
| `right_shoulder_pitch_joint` | Kanan | **6** | MX-106 | `5` | `750` (~2,52 A) | `174°` | **`-1`** | `-35° .. +10°` | `+` masuk ke dalam (**dibatasi ≤ +10° aman tiang tengah**) |
| `right_elbow_pitch_joint` | Kanan | **7** | MX-64 | `5` | `600` (~2,02 A) | `113°` | **`-1`** | `-45° .. +30°` | `-` maju ke depan |
| `right_wrist_pitch_joint` | Kanan | **8** | MX-28 | `3` | `—` | `180°` | **`+1`** | `-35° .. +35°` | `-` maju ke depan |

> **Catatan Implementasi ROS 2 (`~/.config/gamelanku/hardware.json`):**
> - Pada mode **Simulasi**, slider mengikuti batas penuh `<limit>` di `gamelanku.urdf`.
> - Pada mode **Live**, node `gamelanku_hardware_node` membatasi target ke kolom **Batas Aman Live** di atas, melakukan *auto-provisioning* Mode 5 + *Goal Current* saat koneksi (ketika `Torque OFF`), memblokir `Torque ON` jika posisi encoder *wrapped* di luar `[0, 4095]`, dan menyinkronkan target ke `Present Position` sebelum mengaktifkan torsi.
> - Zona 7 bilah saron (perspektif pemain/robot): **Lengan Kiri = bilah 1–3**, **Lengan Kanan = bilah 4–7**.

---

## 5. Template Siap Pakai untuk Software (YAML & C++/Arduino)

### A. Konfigurasi YAML (`servo_calibration.yaml` — untuk ROS 2)

```yaml
# Konvensi:
# - pitch: + = maju ke depan badan, - = mundur ke belakang
# - roll : + = membuka ke luar badan, - = menutup ke dalam badan
# TODO: Ukur min_q_deg dan max_q_deg aktual (batas mentok mekanis) sebelum operasi penuh!

arms:
  right:
    shoulder_pitch: { id: 5, model: "MX-106", home_deg: 130.0, dir: -1, mode: 5, min_q_deg: -30.0, max_q_deg: 45.0 }
    shoulder_roll:  { id: 6, model: "MX-106", home_deg: 174.0, dir: +1, mode: 5, min_q_deg: -25.0, max_q_deg: 35.0 }
    elbow_pitch:    { id: 7, model: "MX-64",  home_deg: 113.0, dir: +1, mode: 5, min_q_deg: -30.0, max_q_deg: 45.0 }
    wrist_pitch:    { id: 8, model: "MX-28",  home_deg: 180.0, dir: -1, mode: 3, min_q_deg: -30.0, max_q_deg: 30.0 }

  left:
    shoulder_pitch: { id: 1, model: "MX-106", home_deg: 180.0, dir: +1, mode: 5, min_q_deg: -30.0, max_q_deg: 45.0 }
    shoulder_roll:  { id: 4, model: "MX-106", home_deg: 180.0, dir: -1, mode: 5, min_q_deg: -25.0, max_q_deg: 35.0 }
    elbow_pitch:    { id: 2, model: "MX-64",  home_deg: 210.0, dir: -1, mode: 5, min_q_deg: -30.0, max_q_deg: 45.0 }
    wrist_pitch:    { id: 3, model: "MX-28",  home_deg: 180.0, dir: +1, mode: 3, min_q_deg: -30.0, max_q_deg: 30.0 }
```

### B. Fungsi Helper C++ / Arduino (`OpenRB-150` / ROS 2)

```cpp
#include <cmath>
#include <cstdint>

struct JointConfig {
  uint8_t id;
  float   home_deg;   // Posisi awal (theta_0)
  int8_t  dir;        // +1 atau -1 sesuai tabel di atas
  float   min_q_deg;  // Batas aman sudut q minimum (harus diukur fisik!)
  float   max_q_deg;  // Batas aman sudut q maksimum (harus diukur fisik!)
};

// Indeks: 0=shoulder_pitch, 1=shoulder_roll, 2=elbow_pitch, 3=wrist_pitch
constexpr JointConfig RIGHT_ARM[4] = {
  {5, 130.0f, -1, -30.0f, 45.0f},  // Bahu kanan (MX-106)
  {6, 174.0f, +1, -25.0f, 35.0f},  // Lengan kanan / Roll (MX-106)
  {7, 113.0f, +1, -30.0f, 45.0f},  // Sikut kanan (MX-64)
  {8, 180.0f, -1, -30.0f, 30.0f}   // Pergelangan kanan (MX-28)
};

constexpr JointConfig LEFT_ARM[4] = {
  {1, 180.0f, +1, -30.0f, 45.0f},  // Lengan kiri / Pitch (MX-106)
  {4, 180.0f, -1, -25.0f, 35.0f},  // Bahu kiri / Roll (MX-106)
  {2, 210.0f, -1, -30.0f, 45.0f},  // Sikut kiri (MX-64)
  {3, 180.0f, +1, -30.0f, 30.0f}   // Pergelangan kiri (MX-28)
};

inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : (v > hi ? hi : v);
}

// Konversi sudut sendi standar q (derajat) -> raw DYNAMIXEL Protocol 2.0 (0..4095)
inline int32_t jointDegToRaw(const JointConfig& j, float q_deg) {
  float q_safe = clampf(q_deg, j.min_q_deg, j.max_q_deg);
  float servo_deg = j.home_deg + (j.dir * q_safe);
  int32_t raw = static_cast<int32_t>(std::lround(servo_deg * (4096.0f / 360.0f)));
  if (raw < 0) raw = 0;
  if (raw > 4095) raw = 4095;
  return raw;
}

// Konversi raw DYNAMIXEL (0..4095) -> sudut sendi standar q (derajat)
inline float rawToJointDeg(const JointConfig& j, int32_t raw) {
  float servo_deg = static_cast<float>(raw) * (360.0f / 4096.0f);
  return j.dir * (servo_deg - j.home_deg);
}
```

---

## 6. Langkah Kalibrasi Berikutnya (Disarankan)
1. **Ukur batas mentok mekanis (`Min / Max Position Limit`)** tiap ID 1–8 dengan tangan (`Torque OFF`) di DYNAMIXEL Wizard 2.0, lalu masukkan nilainya ke register EEPROM `Min Position Limit` (Addr `52`) & `Max Position Limit` (Addr `48`) serta ke `min_q_deg` / `max_q_deg` di atas.
2. **Rekam titik *Home*, *Hover*, dan *Strike* per bilah gamelan** menggunakan nilai $q$ (atau langsung sudut servo) agar siap dipakai di *sequencer*.
