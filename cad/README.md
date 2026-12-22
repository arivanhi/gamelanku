# Model CAD Gamelanku — revisi 3

## Gerak dan ekspor URDF

Model v3 yang sama sudah ditambahkan dudukan saron 120 mm sesuai persetujuan
pengguna. Joint tetap delapan. Demo terbaru 24,4 detik memakai 44 keyframe:
angkat, siapkan posisi siku, ayun tabuh seperti memalu, pantulkan, lalu kembali.
Tiga joint pangkal ditahan selama setiap pukulan; wrist berputar 34,4° pada
ayunan turun dan segera memantul naik 17,2°. Interpolasi quintic digunakan
untuk perpindahan posisi, sedangkan stroke memakai percepatan turun dan
perlambatan setelah pantulan. Gagang tabuh miring 50° dari vertikal saat kontak.

- Pratinjau native Fusion: `motion/gamelanku_hammer_motion.gif`.
- Data bersama Fusion/ROS: `motion/demo_motion.json`.
- Pemeriksaan 246 frame Fusion terhadap FK URDF: `motion/validation_report.json`.
- Paket lengkap ROS 2: `../ros2/gamelanku_description_hammer.zip`.

Untuk memutar ulang di Fusion, tambahkan folder script ini melalui panel
**Scripts and Add-Ins → Scripts → Add**, lalu jalankan script yang dipilih:

1. `fusion_scripts/GamelankuMotion` — memutar delapan joint dan mengembalikan
   posisi semula setelah demo. Data gerak juga disimpan pada atribut desain.
2. `fusion_scripts/GamelankuExportURDF` — membaca joint assembly aktif,
   mengekspor mesh/URDF/ZIP, lalu mengembalikan pose semula.

Keduanya adalah script Fusion; demo bukan storyboard pada workspace Animation.
Tetap simpan struktur folder proyek karena entry point memakai script dan data
relatif di bawah `cad/` dan `ros2/`.

Ekspor memakai posisi netral sementara, pohon joint aktif, sumbu Z frame shaft
Fusion, dan batas sudut yang sudah diaktifkan. Mesh berada pada frame komponen;
offset visual ditambahkan jika origin komponen tidak tepat di poros. Tidak perlu
memasang add-in exporter pihak ketiga. Perintah MCP untuk menjalankan entry
point ekspor adalah `runpy.run_path(.../cad/scripts/export_ros2_fusion.py)['run'](...)`.

URDF tidak menyimpan animasi. `demo_motion.json`, node ROS dan `demo.launch.py`
menyediakan pemutaran gerak yang sama. Model ini untuk visualisasi; inersia dan
kalibrasi aktuator fisik belum tersedia.

Model utama disimpan di **Fusion 360 → Learn Design → gamelanku →
Gamelanku - Dual Arm 8DOF - Upright Shoulders v3**.

Model mengikuti foto rakitan dua lengan `reference/dual_arm_assembly_reference.jpeg`
dan foto bracket/servo di `../foto/`. Ada satu tiang tengah, dua lengan dengan
empat servo per lengan, dua tabuh kayu, serta Saron mini 7 bilah sebagai konteks.
Saron digambar dari spesifikasi BoM karena belum ada foto instrumennya.

Koreksi terakhir pengguna sudah diterapkan: dua MX-106 paling atas berdiri;
kedua rangka lengan bawah dan horn menghadap kanan ketika dilihat dari depan
robot. Pada frame dunia, arah ini adalah +Y. Keempat sambungan tiap lengan
merupakan revolute joint terpisah. Saron terpasang melalui satu rigid joint.

## Dasar pengukuran foto

`scripts/measure_photo_grid.py` membuat grid perspektif 10 mm dari empat landmark
bodi servo. Homografi, koordinat landmark, dan hasil proyeksi disimpan pada
`reference/photo_measurements.json` agar perhitungan dapat diulang.

| Ukuran | Hasil foto / nilai model | Sumber dan keterbatasan |
| --- | --- | --- |
| Jarak poros lengan atas | 180,9 / 180 mm | Bodi MX-64 pada foto `20261209_105225.jpg`; poros distal diperkirakan di ujung bracket |
| Jarak poros lengan bawah | 215,9 / 215 mm | Bodi MX-28 pada foto `20261209_105250.jpg`; sebagian tertutup clamp, ketidakpastian lebih besar |
| Tinggi rangka | 570 mm | Estimasi proporsi rakitan, belum diukur fisik |
| Tebal pelat | 3 mm | Estimasi visual |
| Diameter alas logam | 230 mm | Estimasi visual |
| Offset poros wrist ke titik tabuh | 150 mm | Estimasi foto dan bentuk tabuh sederhana |

Grid memberi estimasi satu bidang, bukan ukuran metrologi. Perspektif, beda
ketinggian bidang, bodi yang tertutup, dan lokasi poros yang tidak terlihat tetap
menyisakan ketidakpastian. Dimensi ini untuk visualisasi, belum untuk fabrikasi.
Ketidakpastian dan seluruh nilai yang dapat diubah ada di `model_config.json`.

Ukuran bodi servo berasal dari dokumentasi ROBOTIS:

- [MX-106](https://emanual.robotis.com/docs/en/dxl/mx/mx-106/): 40,2 × 65,1 × 46 mm.
- [MX-64](https://emanual.robotis.com/docs/en/dxl/mx/mx-64/): 40,2 × 61,1 × 41 mm.
- [MX-28](https://emanual.robotis.com/docs/en/dxl/mx/mx-28-2/): 35,6 × 50,6 × 35,5 mm.

## Keluaran utama

- `exports/gamelanku_dual_arm_v3.f3d`: native Fusion, komponen B-Rep dan joint dapat diedit.
- `exports/gamelanku_dual_arm_v3.step`: assembly solid untuk pertukaran CAD.
- `exports/gamelanku_dual_arm_v3.png`: pratinjau isometrik dari Fusion.
- `../ros2/gamelanku_description/`: mesh berwarna per link, URDF, dan launch RViz.
- `exports/joint_motion_test.json`: hasil uji poros dan gerak delapan joint Fusion.
- `exports/validation_report.json`: hasil pemeriksaan aset serta kesesuaian transform URDF/Fusion.

Model disusun dari B-Rep dengan base feature dan assembly joint. Dimensi sumber
tersimpan pada JSON dan atribut desain; ini bukan sketch yang seluruh dimensinya
terikat parameter. Untuk perubahan dimensi yang konsisten, edit JSON lalu jalankan
pembangun melalui MCP Fusion pada **dokumen revisi baru**, kemudian ekspor ulang.

`build_fusion.py`, `test_fusion_joints.py`, dan `export_fusion.py` memerlukan runtime
API Fusion. `measure_photo_grid.py`, `generate_ros_description.py`, serta
`validate_assets.py` dijalankan dengan Python lokal. Setelah ekspor:

```powershell
python cad/scripts/generate_ros_description.py
python cad/scripts/validate_assets.py
```

Desain v1 dan v2 di Fusion merupakan riwayat iterasi. Gunakan v3 untuk orientasi
servo dan susunan dua lengan terbaru.
