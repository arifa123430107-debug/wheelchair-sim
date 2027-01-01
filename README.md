<div align="center">

# ♿ Smart Wheelchair Simulator

**Simulasi kendali kursi roda cerdas berbasis ROS 2 di lingkungan Smart Campus**

Proyek Robotika Medis · Teknik Biomedis · Institut Teknologi Sumatera

![ROS 2 Lyrical](https://img.shields.io/badge/ROS%202-Lyrical-22314E?style=flat-square&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3670A0?style=flat-square&logo=python&logoColor=white)
![Windows 11](https://img.shields.io/badge/Platform-Windows%2011-0078D4?style=flat-square)
![Version](https://img.shields.io/badge/Version-V5.1-0D9488?style=flat-square)
![Scope](https://img.shields.io/badge/Scope-Virtual%20Simulation-64748B?style=flat-square)

[**📖 Dokumentasi Proyek**](https://arifa123430107-debug.github.io/wheelchair-sim/) · [**⚙️ Instalasi**](#instalasi-dan-build) · [**🎮 Kontrol**](#panduan-kontrol) · [**🧪 Pengujian**](#pengujian)

</div>

---

## Tentang proyek

Smart Wheelchair Simulator merupakan prototipe pembelajaran yang memvisualisasikan pengendalian kursi roda di lingkungan kampus dua dimensi. Pengguna dapat menggerakkan kursi roda menggunakan keyboard atau gamepad sambil mengamati data sensor virtual, kondisi rintangan, serta respons pengereman pada antarmuka simulator.

Sistem dibangun menggunakan arsitektur publisher–subscriber ROS 2 dan Python. Peta virtual mencakup ruang kelas, perpustakaan, koridor, lobby, lift, taman, dan area parkir.

> [!NOTE]
> Proyek ini sepenuhnya berupa simulasi virtual untuk pembelajaran Robotika Medis. Sistem tidak mengoperasikan kursi roda fisik dan belum divalidasi sebagai perangkat medis.

### Sekilas sistem

| 2 node ROS 2 | 7 topic proyek | 360° LiDAR virtual | 4 sensor ultrasonik |
| :---: | :---: | :---: | :---: |
| Controller & simulator | Kendali & data sensor | Pemindaian lingkungan | Depan, belakang, kiri, kanan |

## Fitur utama

| Fitur | Implementasi |
| --- | --- |
| 🎮 **Teleoperasi** | Kontrol WASD, lima level kecepatan, serta gamepad yang kompatibel dengan XInput atau SDL opsional. |
| 🏫 **Smart Campus** | Lingkungan 2D dengan area kampus, furnitur, lift virtual, dan rintangan. |
| 📡 **Sensor LiDAR** | Simulasi 360 sinar dengan interval sudut 1° yang dipublikasikan sebagai `LaserScan`. |
| 📏 **Sensor ultrasonik** | Empat pembacaan jarak virtual untuk arah depan, belakang, kiri, dan kanan. |
| 🛑 **Collision guard** | Pemeriksaan tabrakan, peringatan kedekatan objek, dan pengereman otomatis dalam simulasi. |
| 🚶 **Rintangan dinamis** | Enam pejalan kaki virtual dengan pola pergerakan masing-masing. |
| 🖥️ **Dashboard** | Informasi level kecepatan, jarak sensor, status peringatan, reset posisi, dan pengaturan visual. |
| 🔊 **Alarm suara** | Sinyal audio untuk membedakan peringatan kedekatan dan pengereman virtual. |

**Lihat visual simulator, ilustrasi denah, dan bukti pengujian di [website dokumentasi](https://arifa123430107-debug.github.io/wheelchair-sim/).**

## Arsitektur sistem

Diagram berikut menunjukkan aliran perintah kendali menuju simulator serta publikasi data sensor virtual.

```mermaid
flowchart LR
    A["Keyboard / Gamepad"] --> B["wheelchair_controller"]
    B -- "/cmd_vel · Twist" --> C["wheelchair_simulator"]
    B -- "/speed_level · UInt8" --> C
    C --> D["Tkinter GUI / Smart Campus"]
    C --> E["Collision guard & alarm"]
    C -- "/scan · LaserScan" --> F["Data LiDAR virtual"]
    C -- "/ultrasonic/* · Range" --> G["Data 4 ultrasonik"]
```

### ROS 2 nodes

| Node | Tanggung jawab |
| --- | --- |
| `wheelchair_controller` | Membaca input pengguna, mengolah kecepatan dan arah, serta mempublikasikan perintah gerak dan level kecepatan. |
| `wheelchair_simulator` | Menerima perintah kendali, menghitung posisi, memeriksa rintangan, memperbarui visualisasi, serta mempublikasikan data sensor. |

### ROS 2 topics

| Topic | Tipe pesan | Fungsi |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Perintah kecepatan linear dan angular |
| `/speed_level` | `std_msgs/msg/UInt8` | Informasi level kecepatan 1–5 |
| `/scan` | `sensor_msgs/msg/LaserScan` | Data LiDAR virtual 360° |
| `/ultrasonic/front` | `sensor_msgs/msg/Range` | Jarak objek di depan |
| `/ultrasonic/rear` | `sensor_msgs/msg/Range` | Jarak objek di belakang |
| `/ultrasonic/left` | `sensor_msgs/msg/Range` | Jarak objek di kiri |
| `/ultrasonic/right` | `sensor_msgs/msg/Range` | Jarak objek di kanan |

## Teknologi dan kebutuhan sistem

| Komponen | Kebutuhan |
| --- | --- |
| Sistem operasi | Windows 11 |
| Middleware | ROS 2 Lyrical Luth |
| Bahasa | Python dengan `rclpy` |
| Antarmuka | Tkinter |
| Build system | `ament_python`, `colcon` |
| Environment | Pixi |
| Input | Keyboard, gamepad opsional |
| Observasi sistem | RQT Graph dan ROS 2 CLI |

## Instalasi dan build

Panduan ini berasumsi ROS 2 Lyrical dan Pixi telah terpasang pada Windows. Untuk konfigurasi dari awal, ikuti [panduan instalasi pada website proyek](https://arifa123430107-debug.github.io/wheelchair-sim/).

### 1. Aktifkan environment ROS 2

Buka Command Prompt (CMD). Sesuaikan lokasi folder instalasi jika berbeda.

```bat
cd /d C:\dev\lyrical
pixi shell
```

Setelah environment Pixi aktif:

```bat
call local_setup.bat
ros2 --help
colcon --help
```

### 2. Clone repository dan siapkan workspace

```bat
cd /d C:\dev
git clone https://github.com/arifa123430107-debug/wheelchair-sim.git
if not exist C:\dev\ros2_ws\src mkdir C:\dev\ros2_ws\src
robocopy "C:\dev\wheelchair-sim\smart_wheelchair" "C:\dev\ros2_ws\src\smart_wheelchair" /E /XD __pycache__ .pytest_cache /XF *.pyc
```

> Gunakan folder workspace yang sudah ada jika sebelumnya telah menyiapkan proyek. Pada `robocopy`, kode keluar 1 dapat berarti penyalinan berhasil.

### 3. Build package

```bat
cd /d C:\dev\ros2_ws
colcon build --packages-select smart_wheelchair
call install\local_setup.bat
ros2 pkg executables smart_wheelchair
```

Package menyediakan dua executable: `wheelchair_controller` dan `wheelchair_simulator`.

## Menjalankan simulator

Buka dua CMD terpisah. Pada **setiap terminal**, aktifkan ROS 2 dan workspace terlebih dahulu.

```bat
cd /d C:\dev\lyrical
pixi shell
```

Kemudian:

```bat
call local_setup.bat
cd /d C:\dev\ros2_ws
call install\local_setup.bat
```

| Terminal 1 — Simulator | Terminal 2 — Controller |
| --- | --- |
| `ros2 run smart_wheelchair wheelchair_simulator` | `ros2 run smart_wheelchair wheelchair_controller` |

Setelah jendela Smart Campus terbuka dan controller aktif, pengguna dapat mulai mengendalikan kursi roda virtual.

## Panduan kontrol

### Keyboard

| Tombol | Fungsi |
| :---: | --- |
| `W` / `S` | Maju / mundur |
| `A` / `D` | Belok kiri / kanan |
| `1`–`5` | Pilih level kecepatan |
| `X` | Hentikan gerakan virtual |
| `G` / `K` | Beralih ke gamepad / keyboard |
| `Q` | Keluar dari controller |

### Gamepad

- Analog kiri: mengatur arah dan gerakan.
- `LB` / `RB`: menurunkan / menaikkan level kecepatan pada mapping Xbox.
- Tombol `B`: menghentikan gerakan virtual pada mapping Xbox.

Mapping gamepad dapat berbeda berdasarkan perangkat. Kalibrasi dan petunjuk selengkapnya tersedia pada [dokumentasi proyek](https://arifa123430107-debug.github.io/wheelchair-sim/).

## Struktur package

```text
smart_wheelchair/
├── package.xml
├── setup.cfg
├── setup.py
├── resource/
│   └── smart_wheelchair
├── smart_wheelchair/
│   ├── __init__.py
│   ├── py.typed
│   ├── wheelchair_controller.py
│   └── wheelchair_simulator.py
└── test/
    ├── test_copyright.py
    ├── test_flake8.py
    ├── test_mypy.py
    ├── test_pep257.py
    └── test_xmllint.py
```

## Pengujian

Selain mengamati pergerakan dalam GUI, komunikasi antar-node dapat diperiksa melalui terminal tambahan yang sudah mengaktifkan environment ROS 2 dan workspace.

### Verifikasi komunikasi ROS 2

```bat
ros2 node list
ros2 topic list
ros2 topic echo /cmd_vel
ros2 topic echo /scan --once
ros2 topic echo /ultrasonic/front --once
ros2 topic hz /scan
ros2 run rqt_graph rqt_graph
```

Jalankan perintah satu per satu. Hentikan perintah pemantauan yang terus berjalan menggunakan `Ctrl+C`.

### Skenario uji fungsional

| Skenario | Respons yang diperiksa |
| --- | --- |
| Input keyboard | Gerak maju, mundur, dan belok |
| Perubahan level kecepatan | Level controller tercermin pada dashboard |
| Kontrol gamepad | Analog dan tombol sesuai mapping yang dikalibrasi |
| Objek di dekat kursi roda | Perubahan pembacaan sensor dan indikator peringatan |
| Gerak menuju rintangan | Collision guard membatasi gerakan virtual |
| Publikasi data sensor | Topic LiDAR dan ultrasonik dapat diamati melalui ROS 2 CLI |

Skenario di atas merupakan panduan verifikasi, bukan klaim bahwa seluruh pengujian telah lulus. Bukti RQT Graph dan pembahasan pengujian tersedia di [website dokumentasi](https://arifa123430107-debug.github.io/wheelchair-sim/).

## Riwayat pengembangan

| Versi | Fokus pengembangan |
| --- | --- |
| V1 | Kendali keyboard dan visualisasi awal |
| V2 | Peta Smart Campus dan LiDAR virtual |
| V3 | Ultrasonik dan rintangan dinamis |
| V4 | Gamepad dan proximity alarm |
| V5 | Peningkatan respons kontrol dan sinkronisasi |
| **V5.1** | Perbaikan audio dan pemetaan gamepad |

## Keterbatasan

- Pembacaan sensor bersifat ideal dan belum merepresentasikan seluruh gangguan pada sensor fisik.
- Pengereman merupakan respons geometris dalam simulasi, bukan model dinamika rem fisik.
- Kompatibilitas gamepad dan keluaran suara bergantung pada konfigurasi perangkat.
- Proyek belum digunakan untuk mengendalikan kursi roda atau perangkat medis nyata.

## Tim pengembang

**Program Studi Teknik Biomedis — Institut Teknologi Sumatera**  
Mata kuliah: Robotika Medis

| Nama | NIM | Kontribusi |
| --- | :---: | --- |
| Elisa Karunialita Sitorus | 123430073 | Membuat README dan merancang pembahasan |
| Arifa Lutfiah | 123430107 | Melakukan perancangan dan simulasi menggunakan ROS 2 |
| Okta Yuriko A. L Br Simanullang | 123430042 | Merancang ide serta mendesain UI simulasi |

---

<div align="center">

**Smart Wheelchair Simulator · V5.1**

[Dokumentasi lengkap](https://arifa123430107-debug.github.io/wheelchair-sim/) · [Repository](https://github.com/arifa123430107-debug/wheelchair-sim)

</div>
