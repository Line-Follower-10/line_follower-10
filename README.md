# Line Follower Robot — ROS 2 Humble + Gazebo Classic (Kamera atau Sensor IR + PID)

Robot line follower dua roda yang disimulasikan di **Gazebo Classic**. Robot mendeteksi garis lewat
**kamera** atau **larik 5 sensor IR**, lalu dikemudikan oleh **kontrol PID**. Seluruh lingkungan
(ROS 2 Humble, Gazebo, RViz) berjalan di dalam **Docker**, jadi anggota tim cukup memasang Docker
dan Git lalu `git clone`.

> **Status pengujian** *(edit bagian ini setelah tim memverifikasi)*
> - Teruji: logika PID, sensor IR, dan pembangkit lintasan (25 unit test), serta simulasi kinematik
>   di luar Gazebo (4 lintasan selesai satu putaran pada 0,15 dan 0,25 m/s).
> - Teruji di Gazebo oleh pemilik proyek: mode kamera dan mode IR berjalan.
> - Belum diverifikasi: perilaku fisika detail (gesekan, slip, latensi); gain PID mungkin perlu disetel.

---

## 1. Ringkasan robot

- **Model robot** dari CAD FreeCAD (mesh STL), dua roda penggerak, jarak roda 153,6 mm, diameter roda 46 mm.
- **Dua pilihan sensor garis** (`sensor:=camera` atau `sensor:=ir`):
  - **Kamera** depan 320×240, 20 Hz. Deteksi garis hitam dari citra.
  - **Larik 5 sensor IR** (TCRT5000, jarak antar-sensor 20 mm). Di simulasi dibaca lewat kamera virtual
    yang menghadap ke bawah, karena Gazebo Classic tidak punya sensor pantulan IR.
- **Jendela pop-up** untuk melihat deteksi: pandangan kamera (mode kamera) atau pandangan bawah
  dengan 5 titik sensor dan grafik batang sensor (mode IR).
- **Kontrol:** PID, perlambatan di tikungan, penanganan celah garis putus-putus, penanganan tikungan
  tajam, pencarian garis hilang, dan watchdog.
- **Empat lintasan** dibangkitkan otomatis: `oval`, `competition`, `figure8` (persimpangan), `flower`.
- **Disiapkan untuk robot fisik:** firmware ESP32 + node serial yang memakai topik sensor yang sama
  dengan simulasi IR.

### Struktur proyek

```text
line_follower_ws/
├── README.md
├── LICENSE
├── .gitignore
├── scripts/                              # (opsional) pintasan perintah
│   ├── start.sh                          #   nyalakan container
│   └── shell.sh                          #   masuk container + build otomatis
├── docker/
│   ├── Dockerfile                        # image: ROS 2 Humble + Gazebo Classic + rqt
│   ├── docker-compose.yaml               # layanan "sim" (Linux / X11)
│   └── docker-compose.wslg.yml           # tambahan untuk Windows + WSL2
└── src/
    ├── line_follower_description/        # paket ament_cmake: bentuk robot
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── urdf/line_follower.urdf       #   robot + kamera + kamera virtual IR + caster + plugin Gazebo
    │   ├── meshes/                       #   robot_static.stl, wheel_left.stl, wheel_right.stl
    │   ├── launch/display.launch.py      #   tampilkan robot di RViz
    │   ├── rviz/line_follower.rviz
    │   ├── config/ir_array.yaml          #   posisi/urutan sensor IR (tahap hardware)
    │   ├── firmware/esp32_ir_array.ino   #   firmware ESP32 (tahap hardware)
    │   └── docs/geometry_notes.md
    └── line_follower/                    # paket ament_python: otak robot + simulasi
        ├── package.xml
        ├── setup.py / setup.cfg
        ├── resource/line_follower
        ├── config/
        │   ├── params.yaml               #   parameter detektor kamera & PID
        │   └── params_ir.yaml            #   parameter sensor IR (kalibrasi putih/hitam)
        ├── launch/
        │   ├── sim.launch.py             #   Gazebo + robot (tanpa kontrol)
        │   └── follow.launch.py          #   simulasi lengkap, pilihan sensor:=camera|ir
        ├── line_follower/
        │   ├── detector_core.py          #   logika deteksi garis kamera (tanpa ROS, bisa diuji)
        │   ├── line_detector.py          #   node kamera -> /line_error, /line_debug
        │   ├── ir_core.py                #   logika sensor IR (tanpa ROS, bisa diuji)
        │   ├── ir_array_sim.py           #   simulasi 5 sensor IR -> /line_sensors/raw, /ir_debug
        │   ├── ir_line_error.py          #   /line_sensors/raw -> /line_error, /ir_view
        │   ├── pid_core.py               #   logika PID + garis hilang (tanpa ROS, bisa diuji)
        │   ├── pid_controller.py         #   node PID: /line_error -> /cmd_vel
        │   ├── track_generator.py        #   pembuat lintasan (SEMUA lintasan ada di sini)
        │   └── line_sensor_serial.py     #   pembaca serial ESP32 (robot sungguhan)
        └── test/                         # unit test + pemeriksaan gaya kode
```

---

## 2. Prasyarat dan instalasi

### 2.1 Yang perlu dipasang di komputer

| Perlu dipasang | Keterangan |
|---|---|
| **Docker** (Engine + Compose v2) | Wajib |
| **Git** | Wajib |
| ROS 2 Humble, Gazebo, RViz | **Tidak perlu** di komputer: semuanya sudah ada di image Docker |

Sistem yang didukung:
- **Linux (Ubuntu/Debian)**: didukung penuh.
- **Windows 10/11**: lewat **WSL2** + Docker Desktop (jalankan semua perintah dari terminal Ubuntu di WSL).
- **macOS**: belum disiapkan dan belum diuji.

### 2.2 Pasang Docker

**Linux (Ubuntu):** ikuti petunjuk resmi
<https://docs.docker.com/engine/install/ubuntu/>, lalu agar tidak perlu `sudo`:

```bash
sudo usermod -aG docker $USER
# keluar dan masuk lagi (logout/login), lalu cek:
docker run --rm hello-world
```

**Windows:**
1. Pasang WSL2 dan Ubuntu 22.04 (<https://learn.microsoft.com/windows/wsl/install>):
   `wsl --install -d Ubuntu-22.04`, lalu restart.
2. Pasang **Docker Desktop** dan aktifkan *Settings → Resources → WSL integration → Ubuntu-22.04*.
3. Kerjakan semua langkah berikutnya di terminal **Ubuntu (WSL)**, dan simpan proyek di
   `~/line_follower_ws` (bukan di `/mnt/c/...`, karena sangat lambat).

### 2.3 Cek versi

```bash
git --version
docker --version
docker compose version
```
Ketiganya harus menampilkan nomor versi. Jika `docker compose` tidak dikenali, pasang paket Compose v2
(`docker-compose-plugin`) sesuai dokumentasi Docker di atas.

### 2.4 (Opsional) Memasang ROS 2 Humble langsung di komputer

Tidak diperlukan untuk menjalankan proyek ini. Jika Anda tetap ingin memasangnya secara native
(hanya Ubuntu 22.04), ikuti dokumentasi resmi: <https://docs.ros.org/en/humble/Installation.html>.
Untuk proyek ini tambahkan juga paket `ros-humble-gazebo-ros-pkgs`, `ros-humble-cv-bridge`,
`ros-humble-rqt-image-view`, dan `ros-humble-joint-state-publisher-gui`.

---

## 3. Ambil kode dan nyalakan container

```bash
git clone https://github.com/Line-Follower-10/line_follower-10.git
cd line_follower_ws/docker
```

**Linux** (izinkan container membuka jendela, lalu nyalakan):
```bash
xhost +local:docker
export USER_UID=$(id -u) USER_GID=$(id -g)
docker compose up -d --build
```

**Windows (WSL2):**
```bash
export USER_UID=$(id -u) USER_GID=$(id -g)
docker compose -f docker-compose.yaml -f docker-compose.wslg.yml up -d --build
```

Build image pertama kali memakan waktu ±5–20 menit dan mengunduh lebih dari 1 GB. Pesan
`pull access denied for line-follower` pada awal build **normal** (image dibangun lokal).

Masuk ke container:
```bash
docker compose exec sim bash
```
Prompt akan menjadi `dev@sanjaya:/ws$`. Folder `/ws` adalah folder proyek di komputer Anda, jadi
file yang diedit di komputer langsung terlihat di container.

> Pintasan (opsional): `./scripts/start.sh` lalu `./scripts/shell.sh` (menyalakan container dan build otomatis).

---

## 4. Cek ROS 2, Gazebo, dan RViz (di dalam container)

```bash
printenv ROS_DISTRO                 # humble
gazebo --version                    # Gazebo multi-robot simulator, version 11.x
apt list --installed 2>/dev/null | grep -E "ros-humble-(rviz2|gazebo-ros-pkgs)/"
xeyes                               # tes jendela: harus muncul sepasang mata (tutup dengan Ctrl+C)
```

Setelah itu pastikan jendelanya benar-benar tampil:
```bash
gazebo          # jendela Gazebo kosong harus terbuka (tutup dengan Ctrl+C)
rviz2           # jendela RViz harus terbuka (tutup dengan Ctrl+C)
```
Render software dipakai secara bawaan, jadi pembukaan pertama bisa lambat (puluhan detik). Jika
jendela tidak muncul, lihat bagian 9.

---

## 5. Build workspace

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep line_follower
```
Harus muncul `line_follower` dan `line_follower_description`. Setiap terminal baru yang dibuka dengan
`docker compose exec sim bash` otomatis memuat `install/setup.bash`.

Jalankan unit test (opsional, harus 25 lulus):
```bash
colcon test --packages-select line_follower && colcon test-result --verbose
```

---

## 6. Menjelajahi semua fitur

### 6.1 Lihat robot di RViz
```bash
ros2 launch line_follower_description display.launch.py
```
Geser slider joint roda, aktifkan tampilan **TF** untuk melihat semua frame
(`base_link`, `camera_link`, `front_caster_link`, dst.).

### 6.2 Lihat robot di Gazebo (tanpa kontrol)
```bash
ros2 launch line_follower sim.launch.py track:=oval pause:=true
```
Di jendela Gazebo, menu **View**: *Transparent*, *Wireframe*, *Collisions*, *Joints*,
*Center of Mass*, *Inertias* (nama persis menu bisa sedikit berbeda antarversi).
Klik kanan robot → **Follow** agar kamera Gazebo mengikuti robot.
Tekan tombol **Play** untuk melanjutkan simulasi. Menu **Edit → Reset World** mengembalikan robot ke awal.

### 6.3 Gerakkan manual dengan keyboard
Terminal 1: `ros2 launch line_follower sim.launch.py track:=oval`
Terminal 2 (buka dengan `docker compose exec sim bash`):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 6.4 Mode otomatis dengan kamera (bawaan)
```bash
ros2 launch line_follower follow.launch.py track:=oval
```
Akan terbuka Gazebo dan jendela kamera `rqt_image_view` (topik `/line_debug`) berisi kotak hijau
(area deteksi), titik merah (tengah garis), nilai `error`, dan tulisan `LINE LOST` saat garis hilang.

### 6.5 Mode otomatis dengan sensor IR
```bash
ros2 launch line_follower follow.launch.py track:=competition sensor:=ir
```
Kamera tetap ada di robot, hanya tidak dipakai untuk mengemudi. Akan terbuka **dua jendela**:

| Jendela | Topik | Isi |
|---|---|---|
| Pandangan bawah | `/ir_debug` | Lantai dari atas dengan 5 lingkaran sensor. **Merah** = sensor di atas garis, **hijau** = di atas lantai |
| Grafik sensor | `/ir_view` | 5 batang (S1 paling kiri … S5 paling kanan), tinggi = seberapa gelap, plus nilai `error` dan `LINE LOST` |

Cek arah: bila garis ada di kiri robot, S1/S2 merah dan `error` negatif. Bila terbalik, kamera virtual
di URDF salah orientasi.

Perintah periksa:
```bash
ros2 topic echo /line_sensors/raw     # 5 nilai ADC, 0..4095 (terang = tinggi)
ros2 topic echo /line_error           # -1 (kiri) .. +1 (kanan), nan = garis hilang
```

### 6.6 Pilihan lintasan

| `track:=` | Isi | Panjang garis |
|---|---|---|
| `oval` | Lurus + setengah lingkaran (pemanasan) | 7,8 m |
| `competition` | Tikungan siku 90°, S-curve, garis putus-putus, tikungan halus | 7,7 m |
| `figure8` | Angka 8 dengan persimpangan 90° | 9,1 m |
| `flower` | Bunga 5 kelopak, lengkung bervariasi (mulai di bagian paling lurus) | 9,4 m |

### 6.7 Opsi peluncuran

| Opsi | Contoh | Fungsi |
|---|---|---|
| `track` | `track:=competition` | Pilih lintasan |
| `sensor` | `sensor:=ir` | Sumber garis: `camera` (bawaan) atau `ir` |
| `speed` | `speed:=0.2` | Kecepatan maju (m/s). Kosong = nilai `linear_speed` di `params.yaml` (0,15) |
| `line_width` | `line_width:=0.025` | Lebar garis (m), bawaan 0,02 |
| `gui` | `gui:=false` | Tanpa jendela Gazebo |
| `view` | `view:=false` | Tanpa jendela pop-up |
| `pause` | `pause:=true` | Mulai dalam keadaan pause |

Contoh: `ros2 launch line_follower follow.launch.py track:=figure8 sensor:=ir speed:=0.2 view:=false`

### 6.8 Setel parameter (PID, detektor, sensor IR)
Saat berjalan, tanpa build ulang:
```bash
ros2 param set /pid_controller kp 2.0
ros2 param set /pid_controller linear_speed 0.2
ros2 param set /line_detector threshold 100          # mode kamera
ros2 param set /ir_line_error white_level 2800.0     # mode IR
ros2 run rqt_reconfigure rqt_reconfigure             # antarmuka grafis
```
Permanen: ubah `config/params.yaml` (PID dan kamera) atau `config/params_ir.yaml` (sensor IR),
lalu jalankan ulang launch.

| Parameter | Fungsi |
|---|---|
| `linear_speed`, `min_speed`, `slow_gain` | Kecepatan dan perlambatan di tikungan |
| `kp`, `ki`, `kd` | Gain PID |
| `max_angular` | Batas kecepatan putar (rad/s) |
| `search_speed` | Kecepatan putar saat mencari garis (rad/s) |
| `gap_tolerance`, `gap_distance` | Celah garis yang dilewati lurus: waktu minimal (detik) dan panjang (m) |
| `watchdog_timeout` | Berhenti jika tidak ada data sensor (detik) |
| `threshold`, `roi_top_ratio`, `min_area` | Kamera: ambang gelap, area pandang, piksel garis minimum |
| `white_level`, `black_level`, `min_signal` | IR: nilai ADC lantai putih, garis hitam, dan sinyal minimum |

### 6.9 Apa yang dilakukan robot saat garis hilang
Aturan berikut sama untuk kamera maupun IR:

| Situasi | Kondisi | Tindakan |
|---|---|---|
| **TRACKING** | Garis terlihat | PID mengikuti garis, melambat di tikungan |
| **CORNER** | Garis hilang tepat setelah condong ≥ 0,3 ke satu sisi | Maju pelan sambil membelok ke sisi itu (maks 4 detik) |
| **GAP** | Garis hilang saat posisinya di tengah (garis putus-putus) | Lurus dengan kecepatan yang sama sepanjang `gap_distance` |
| **SEARCH** | CORNER/GAP lewat batas waktu | Berhenti maju, berputar di tempat mencari garis |

Jika `/line_error` berhenti datang lebih dari `watchdog_timeout`, robot berhenti.

### 6.10 Periksa aliran data
```bash
ros2 topic list
ros2 topic hz /camera/image_raw        # sekitar 20 Hz
ros2 topic echo /line_error
ros2 topic echo /cmd_vel               # perintah ke roda
ros2 topic echo /odom --once           # odometri dari Gazebo
rqt_graph                              # peta node dan topik
```

### 6.11 Rekam data
```bash
ros2 bag record -o rekaman_oval /line_error /cmd_vel /odom
ros2 bag info rekaman_oval
```

### 6.12 Tambah lintasan sendiri
Semua lintasan didefinisikan di `src/line_follower/line_follower/track_generator.py`
(fungsi `make_strokes()`). File world **dibangkitkan otomatis** saat launch (disimpan sementara di
`/tmp/line_follower_worlds/`). Untuk menyimpan file `.world`-nya:
```bash
ros2 run line_follower generate_tracks --out /ws/worlds
```
Contoh lintasan baru: tambahkan `'rect'` ke `TRACK_NAMES`, lalu cabang ini di `make_strokes()`:
```python
if name == 'rect':
    return _build([('F', 1.0), ('A', 90, 0.4), ('F', 1.2), ('A', 90, 0.4),
                   ('F', 2.0), ('A', 90, 0.4), ('F', 1.2), ('A', 90, 0.4),
                   ('F', 1.0)])
```
Jalankan dengan `track:=rect`. Perintah: `F` lurus, `G` celah (garis putus), `T` sudut siku,
`A` busur (positif kiri, negatif kanan). Lintasan harus tertutup (total belokan 360°).
Untuk sensor IR yang sempit (±4 cm), hindari memulai lintasan tepat di tikungan.
Pemeriksaan otomatis: `colcon test --packages-select line_follower`.

### 6.13 Menuju robot fisik (ESP32 + sensor IR)
Folder `line_follower_description/firmware/` berisi firmware ESP32 (5 kanal ADC, 50 Hz) dan
`config/ir_array.yaml` berisi pin/posisi sensor. Node pembacanya:
```bash
ros2 run line_follower line_sensor_serial --ros-args -p port:=/dev/ttyUSB0 -p baud_rate:=115200
ros2 topic echo /line_sensors/raw
```
Topik `/line_sensors/raw` sama dengan keluaran simulasi IR, sehingga `ir_line_error` dan
`pid_controller` dipakai tanpa perubahan.

**Kalibrasi sensor IR di robot sungguhan:**
1. Jalankan `ros2 topic echo /line_sensors/raw`.
2. Letakkan sensor di atas lantai putih lalu catat nilainya, isi ke `white_level`.
3. Letakkan sensor di atas garis hitam lalu catat nilainya, isi ke `black_level`.
4. Taruh nilai itu di bagian `ir_line_error` pada `config/params_ir.yaml`.
5. Jika sensor Anda bernilai tinggi di atas garis hitam, isi `black_level` lebih besar dari `white_level`.

**Belum ada:** driver motor. Pastikan tegangan ke pin ADC ESP32 tidak melebihi 3,3 V.

---

## 7. Arsitektur

```text
 MODE KAMERA
 Gazebo (kamera) --/camera/image_raw--> line_detector --/line_error--+
                                              +--/line_debug--> rqt_image_view
                                                                     |
 MODE IR                                                             v
 Gazebo (kamera virtual) --/ir_camera/image_raw--> ir_array_sim --/line_sensors/raw--> ir_line_error --/line_error--> pid_controller --/cmd_vel--> Gazebo (diff_drive)
                                                        |                                   |
                                                        +--/ir_debug--> rqt_image_view      +--/ir_view--> rqt_image_view
 ROBOT SUNGGUHAN: line_sensor_serial (ESP32) menggantikan ir_array_sim.
```

---

## 8. Keterbatasan

- Sensor IR sungguhan hanya melihat satu titik. Larik ±4 cm ini sempit, jadi pada kecepatan tinggi
  atau tikungan sangat tajam robot bisa kehilangan garis.
- Di mode IR, tepi bodi robot terlihat di bagian bawah `/ir_debug`, tetapi titik sensor ada di
  tengah citra sehingga tidak ikut terbaca.
- Jika garis tidak pernah ditemukan lagi, robot terus berputar di tempat (belum ada mode menyerah).

---

## 9. Masalah umum

| Gejala | Tindakan |
|---|---|
| Jendela tidak muncul (Linux) | Jalankan `xhost +local:docker` di komputer (bukan di container), cek `echo $DISPLAY` |
| Jendela tidak muncul (Windows) | Pakai `docker-compose.wslg.yml` dan terminal Ubuntu WSL; coba `wsl --update` |
| Gazebo hitam/crash | Coba `gui:=false` dan pakai RViz/rqt saja |
| `Package 'line_follower' not found` | `source /ws/install/setup.bash`, atau `colcon build --symlink-install` belum berhasil |
| `Could not load mesh` / `STL malformed` | File STL rusak atau kosong. Ukuran harus 4822984, 432584, 245384 byte (`ls -l src/line_follower_description/meshes`) |
| Kecepatan tidak berubah | Jangan beri `speed:=` bila ingin memakai `params.yaml`; bila `speed:=` diberikan, nilai itu yang menang |
| `ir_array_sim` tidak jalan / `/ir_camera/image_raw` tidak ada | Blok kamera virtual IR belum ditambahkan di URDF, atau lupa `colcon build` setelah menambah `ir_array_sim` di `setup.py` |
| Mode kamera: `/line_error` selalu `nan` | Cek jendela kamera (`LINE LOST`); naikkan `threshold` atau kecilkan `min_area` |
| Mode IR: `/line_error` selalu `nan` | `white_level` terlalu rendah. Lihat `ros2 topic echo /line_sensors/raw` dan sesuaikan `white_level`/`black_level` |
| Robot putar balik di tikungan | Pastikan versi `pid_core.py` terbaru (mode `CORNER`); naikkan `corner_memory` jika perlu |
| Robot goyang kiri-kanan | Turunkan `kp` atau naikkan `kd` |
| Terlambat belok di tikungan | Turunkan `speed`/`slow_gain` atau naikkan `kp` |
| Peringatan `AMENT_PREFIX_PATH ... doesn't exist` | Tidak berbahaya; buka terminal baru setelah build |

Membersihkan dan mengulang dari nol (di dalam container):
```bash
cd /ws && rm -rf build install log && colcon build --symlink-install && source install/setup.bash
```

Menghentikan container: `exit`, lalu `docker compose down` (dari folder `docker/`).

---

## 10. Alur kerja tim

```bash
git pull                                   # ambil perubahan terbaru
git checkout -b fitur/nama-fitur           # kerjakan di cabang sendiri
# ... ubah kode ...
git add . && git commit -m "Pesan perubahan"
git push -u origin fitur/nama-fitur        # lalu buat Pull Request di GitHub
```
- Folder `build/`, `install/`, `log/` jangan di-commit (sudah diabaikan oleh `.gitignore`).
- Mengubah file Python yang sudah ada tidak perlu build ulang (`--symlink-install`). Menambah file,
  entry point, atau paket baru perlu `colcon build --symlink-install`.

---

## 11. Lisensi

MIT. Lihat berkas `LICENSE`.
