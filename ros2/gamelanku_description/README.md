# Gamelanku description — dua lengan, 8 DOF

## Demo gerak terbaru

Saron berada pada dudukan setinggi **120 mm**, sehingga permukaan bilah ada pada
ketinggian 190 mm. Urutan demo 24,4 detik: angkat kedua tabuh menjauhi tepi
instrumen, masuk ke posisi siap, pukul seperti memalu bergantian pada bilah 1–7, lalu kembali.
`config/demo_motion.json` dipakai bersama oleh pemutar Fusion dan ROS 2.

Setiap pukulan memakai ayunan wrist 0,6 radian (34,4°), dengan tiga joint
pangkal diam selama stroke dan siku sudah tertekuk. Gagang miring 50° dari
vertikal pada posisi kontak. Gerak turun dipercepat menuju bilah lalu langsung
dibalik menjadi pantulan naik 0,3 radian. Ini model benturan untuk animasi;
pembalikan kecepatan pada kontak belum merupakan profil kendali motor fisik.

Setelah build dan `source install/setup.bash`, jalankan:

```bash
ros2 launch gamelanku_description demo.launch.py
# Sekali putar, atau diperlambat
ros2 launch gamelanku_description demo.launch.py loop:=false
ros2 launch gamelanku_description demo.launch.py speed:=0.5
```

Jalankan `demo.launch.py` secara terpisah dari `display.launch.py` agar hanya ada
satu penerbit `/joint_states`. URDF berisi geometri, poros, dan batas joint;
urutan animasi diputar oleh node `gamelanku_motion.py`. Pemutar tidak memuat
antarmuka servo fisik. Sudut nol dan ukuran model tetap estimasi foto.

Ekspor terbaru membaca poros dan transform dari assembly Fusion aktif. Snapshot
asal ada pada `config/fusion_kinematics.json`. Paket kini berisi 11 mesh aktif,
14 link termasuk dua frame titik tabuh, dan 8 joint putar.

Paket visualisasi robot dari rekonstruksi foto di Autodesk Fusion 360 melalui MCP.
Versi utama: **Gamelanku - Dual Arm 8DOF - Upright Shoulders v3**, tersimpan pada
**Learn Design → gamelanku**.

Satu tiang tengah menopang dua lengan. Setiap lengan berisi MX-106 → MX-106 →
MX-64 → MX-28. Kedua servo pangkal berdiri. Rangka lengan bawah beserta horn
siku dan pergelangan menghadap kanan jika robot dilihat dari depan, yaitu
arah **+Y dunia** pada posisi awal.

Ukuran bracket adalah perkiraan foto. Lengan atas 180 mm dan lengan bawah
215 mm; data skala, landmark, dan grid ada di `cad/reference` pada folder
proyek utama. Saron 7 bilah merupakan model konteks berdasarkan BoM.

## Menjalankan pada Ubuntu + ROS 2 Jazzy

Salin folder `gamelanku_description` ini ke `~/gamelanku_ws/src/`, lalu:

```bash
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
cd ~/gamelanku_ws
colcon build --symlink-install --packages-select gamelanku_description
source install/setup.bash
ros2 launch gamelanku_description display.launch.py
```

Jendela Joint State Publisher menyediakan slider untuk delapan joint. Posisi
awal mengikuti foto, dengan kedua lengan menggantung di sisi tiang.

```bash
# Contoh pose lengan terangkat untuk pemeriksaan visual
ros2 launch gamelanku_description display.launch.py pose:=ready

# Tanpa slider, atau tanpa jendela RViz
ros2 launch gamelanku_description display.launch.py gui:=false
ros2 launch gamelanku_description display.launch.py rviz:=false
```

Pose `ready` hanya contoh visual, bukan lintasan pukulan atau kalibrasi perangkat.
Paket ini tidak mengirim perintah ke servo. Batas sudut, effort, dan velocity pada
URDF adalah placeholder visualisasi. Model belum memiliki parameter inersia,
kontroler, atau validasi tabrakan untuk simulasi dinamika.

## Link dan joint

Awalan `left_` dan `right_` memisahkan kedua lengan.

| Joint per lengan | Servo | Poros dalam frame joint |
| --- | --- | --- |
| `shoulder_swing_joint` | MX-106 pertama, berdiri | X |
| `shoulder_pitch_joint` | MX-106 kedua | Y |
| `elbow_pitch_joint` | MX-64 | Y |
| `wrist_pitch_joint` | MX-28 | Y |

Frame `left_mallet_tip` dan `right_mallet_tip` menandai titik terbawah tabuh.
`world` dipakai sebagai fixed frame RViz. Transform tetap di pangkal dan siku
mengatur orientasi pemasangan kiri/kanan; tanda dan offset nol fisik masih perlu
dicocokkan ketika perangkat dihubungkan.

## File dan satuan

- `urdf/gamelanku.urdf`: pohon robot dengan 8 joint putar dan 14 link.
- `meshes/*.dae`: mesh berwarna dari B-Rep Fusion, satuan meter, scale URDF `1 1 1`.
- `meshes/*.stl`: alternatif tanpa warna, satuan mm; gunakan scale `0.001 0.001 0.001`.
- `config/model_dimensions.json`: salinan dimensi dan orientasi model.
- `config/photo_pose.yaml`, `config/ready_pose.yaml`: preset Joint State Publisher.

Sebelas mesh aktif berjumlah sekitar 12.900 segitiga. Mesh tidak memakai koordinat
seluruh assembly: setiap mesh diekspor dalam frame link masing-masing.

## Pemeriksaan yang sudah dilakukan

Delapan joint Fusion diuji satu per satu: poros dan tanda putaran sesuai frame,
hanya rantai anak yang bergerak, dan posisi kembali setelah pengujian. Pemeriksaan
lokal mencocokkan transform URDF dengan Fusion, referensi mesh, indeks segitiga,
satuan DAE/STL, dan struktur pohon joint.

ROS 2/RViz belum dijalankan pada komputer Windows ini karena runtime ROS 2 tidak
tersedia. Jalankan perintah di atas pada mesin ROS 2 untuk pemeriksaan runtime.

Rujukan paket ROS: [Robot State Publisher](https://index.ros.org/p/robot_state_publisher/)
dan [Joint State Publisher](https://index.ros.org/p/joint_state_publisher/).
