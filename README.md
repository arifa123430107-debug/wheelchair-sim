# Smart Wheelchair Sim — ROS 2

Simulasi kursi roda cerdas berbasis ROS 2 Lyrical Luth dengan kontrol keyboard/gamepad, LiDAR 360°, empat sensor ultrasonik virtual, deteksi rintangan, peringatan dan pengereman otomatis dalam denah Smart Campus 2D.

**Versi:** V5.1 — khusus simulasi virtual, bukan perangkat medis dan tidak mengontrol kursi roda fisik.

## Dokumentasi

- [Website dokumentasi GitHub Pages](https://arifa123430107-debug.github.io/wheelchair-sim/) (tersedia setelah Pages diaktifkan).
- [File dokumentasi](docs/index.html).
- [Source package](smart_wheelchair/).

## Struktur

```
wheelchair-sim/
├── README.md
├── docs/
│   ├── index.html
│   └── images/
└── smart_wheelchair/
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    ├── resource/
    ├── smart_wheelchair/
    │   ├── wheelchair_controller.py
    │   └── wheelchair_simulator.py
    └── test/
```

## Menjalankan (Windows)

Pastikan ROS 2 Lyrical dengan Pixi sudah diinstal. Clone repository, lalu salin folder `smart_wheelchair/` ke `C:\dev\ros2_ws\src\smart_wheelchair`. Aktifkan environment di CMD:

```cmd
cd /d C:\dev\lyrical
pixi shell
```

Setelah prompt Pixi aktif, lanjutkan:

```cmd
call local_setup.bat
cd /d C:\dev\ros2_ws
colcon build --packages-select smart_wheelchair
call install\local_setup.bat
ros2 run smart_wheelchair wheelchair_simulator
```

Buka CMD kedua, aktifkan kembali environment Pixi, ROS dan overlay workspace, kemudian jalankan:

```cmd
ros2 run smart_wheelchair wheelchair_controller
```

Gunakan **W/A/S/D** untuk mengendalikan kursi roda; **1–5** untuk level, **G** untuk gamepad, **B** pada keyboard untuk memetakan ulang tombol kecepatan, **X** untuk stop, dan **Q** untuk keluar controller.

Untuk langkah instalasi dari awal, cara build, diagram ROS 2, bukti pengujian, kendala pengerjaan, dan evaluasi, buka website dokumentasi.

## Arsitektur

- `wheelchair_controller`: publisher `/cmd_vel` dan `/speed_level`.
- `wheelchair_simulator`: subscriber kedua topic tersebut; publisher `/scan` serta `/ultrasonic/front`, `/ultrasonic/rear`, `/ultrasonic/left`, dan `/ultrasonic/right`.

## Catatan pengujian

Komunikasi ROS 2 serta fungsi virtual diuji selama pengembangan. Versi V5.1 membawa perbaikan pemetaan tombol dan mekanisme audio; kompatibilitas semua gamepad dan keluaran audio pada perangkat pengguna belum terverifikasi sepenuhnya. Parameter virtual tidak boleh digunakan sebagai rekomendasi perangkat fisik.
