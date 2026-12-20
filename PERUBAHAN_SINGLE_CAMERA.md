# Revisi Single Camera

Project ini telah diubah agar proses deteksi hanya menggunakan satu kamera aktif.

## Pengaturan kamera
- Kamera utama default: `CAMERA_INDEX = 0` pada `config.py`.
- GUI menampilkan satu dropdown kamera dan satu preview.
- Mode headless menggunakan `--camera` (default `0`).
- Pemindaian kamera hanya untuk mengisi pilihan perangkat; setiap perangkat probe langsung dilepas dan aplikasi tetap membuka satu kamera saja.

## Berkas yang direvisi
- `config.py`: menghapus konfigurasi kamera depan/belakang dan daftar kamera keputusan ganda.
- `decision.py`: menyederhanakan perhitungan keputusan menjadi satu sumber hasil deteksi.
- `worker.py`: satu worker dan satu `VideoCapture`; kamera selalu di-release dalam `finally`.
- `ui.py`: menghapus panel, dropdown, frame, statistik FPS, state, dan loop UI kamera kedua.
- `run_headless.py`: menghapus opsi `--front`/`--rear` dan multi-camera loop; memakai satu `CameraLoop`.
- `README.md`: memperbarui petunjuk penggunaan menjadi satu kamera.

## Logika yang dipertahankan
- Hijau saja terdeteksi: MAJU.
- Merah saja terdeteksi: MUNDUR.
- Merah dan hijau terdeteksi bersamaan: NETRAL.
- Tidak ada buoy atau data kamera basi/terputus: NETRAL.
- Pengaturan confidence, ukuran input YOLO, Pixhawk/MAVLink, ARM/DISARM, AUTO THRUST, capture, dan Emergency Stop tetap tersedia.

## Pemeriksaan
- Seluruh berkas Python berhasil melewati `python -m py_compile *.py`.
- Logika keputusan diuji untuk hijau, merah, kedua warna sekaligus, data basi, dan reset kamera.
- `python run_headless.py --help` berhasil dijalankan.
- GUI belum diuji secara runtime pada lingkungan pembuat karena dependensi `PySide6` tidak tersedia di lingkungan tersebut.

## Pembaruan dashboard dan telemetri
- `worker.py`: preview/capture dapat dikoreksi dari mirror ke orientasi normal memakai `CAMERA_FLIP_HORIZONTAL`.
- `config.py`: menambahkan pengaturan `CAMERA_FLIP_HORIZONTAL = True`.
- `mavlink.py`: modul baru untuk menafsirkan GPS, baterai, fault status baterai, dan ATTITUDE.
- `thruster_controller.py`: meneruskan pesan telemetri dari koneksi MAVLink yang sama dan meminta interval pesan GPS/baterai/attitude. Tidak ada koneksi serial kedua.
- `ui.py`: dashboard dirapikan; video dan peta Leaflet berdampingan, dilengkapi persentase baterai, fault/health status, serta Roll/Pitch/Yaw.

Catatan: peta Leaflet mengambil library dan tile OpenStreetMap dari internet. Indikator health adalah status fault MAVLink, bukan persentase State of Health (SOH) baterai.
