# Buoy Detection System + Thruster Control

Desktop application untuk mendeteksi **Red Buoy** dan **Green Buoy** secara real-time menggunakan model custom YOLOv8 (`best.pt`), OpenCV, dan GUI PySide6 — **ditambah kontrol 1 thruster lewat Pixhawk (ArduRover)**:

| Deteksi dari satu kamera utama | Thruster |
|---|---|
| Buoy **HIJAU** saja | **MAJU** |
| Buoy **MERAH** saja | **MUNDUR** |
| Tidak ada buoy | NETRAL (diam) |
| Merah **dan** hijau terlihat bersamaan | NETRAL (diam) |
| Kamera putus / data basi / program macet | NETRAL (diam) |

👉 Panduan thruster ada di **bagian 11** (wajib dibaca sebelum menyalakan thruster).

> **Penting:** file model `best.pt` tidak disertakan. Masukkan file hasil training Roboflow Anda sendiri ke `weights/best.pt`. Aplikasi tetap dapat dibuka dan menampilkan preview kamera walaupun model belum tersedia; deteksi AI baru aktif setelah model berhasil dimuat.

## 1. Fitur

- Live preview dari satu kamera utama (default indeks 0), baik kamera laptop maupun webcam USB.
- Scan indeks kamera yang tersedia melalui tombol **Refresh Camera**.
- Memilih satu kamera dari daftar; hanya satu kamera yang dibuka dan diproses pada satu waktu.
- Inferensi menggunakan model lokal `weights/best.pt`, bukan model pretrained bawaan.
- Bounding box berwarna merah/hijau, nama kelas, dan confidence.
- Counter Red Buoy, Green Buoy, total objek, dan FPS.
- Pengaturan confidence threshold dan ukuran input model.
- Informasi kelas model, lokasi model, serta perangkat CPU/GPU.
- Capture frame beranotasi ke folder `captures/`.
- Log ringkas perubahan hasil deteksi.

## 2. Struktur folder

```text
Buoy_Detection_System/
├── main.py              # Entry point aplikasi
├── ui.py                # Layout dan event handler PySide6
├── detector.py          # Memuat model YOLO dan menjalankan inferensi
├── camera_manager.py    # Scan, buka, dan uji kamera OpenCV
├── worker.py            # QThread: capture kamera + inferensi di background
├── config.py            # Lokasi model, threshold, kamera, port Pixhawk, PWM thruster
├── decision.py          # Aturan hijau=maju / merah=mundur / netral (anti-flicker)
├── thruster_controller.py # Komunikasi MAVLink ke Pixhawk (RC override throttle)
├── test_thruster.py     # Uji thruster tanpa kamera (maju/mundur singkat)
├── run_headless.py      # Mode tanpa GUI untuk mini PC di kapal
├── requirements.txt     # Dependensi Python
├── README.md            # Panduan penggunaan
├── weights/
│   ├── best.pt          # LETAKKAN MODEL ANDA DI SINI (tidak disertakan)
│   └── .gitkeep
└── captures/            # Hasil capture otomatis disimpan di sini
    └── .gitkeep
```

## 3. Persiapan Windows dan VS Code

Disarankan menggunakan **Python 3.12 64-bit** dan Windows 10/11. Pastikan Python sudah ditambahkan ke PATH. Periksa melalui terminal:

```powershell
py --version
```

Buka folder `Buoy_Detection_System` di VS Code, kemudian buka **Terminal → New Terminal**. Jalankan perintah berikut satu per satu:

### A. Buat virtual environment

```powershell
py -3.12 -m venv .venv
```

### B. Aktifkan virtual environment

PowerShell:

```powershell
.\.venv\Scripts\Activate.ps1
```

Jika PowerShell menolak aktivasi karena execution policy, jalankan perintah berikut hanya pada terminal saat ini, lalu ulangi aktivasi:

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\.venv\Scripts\Activate.ps1
```

Alternatif melalui Command Prompt:

```bat
.venv\Scripts\activate.bat
```

Pastikan terminal menunjukkan prefix `(.venv)`.

### C. Perbarui pip dan instal library

Untuk penggunaan CPU (jalur paling sederhana):

```powershell
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Instalasi pertama dapat memerlukan waktu dan ruang disk cukup besar karena PyTorch serta dependensi Ultralytics.

**Untuk NVIDIA GPU:** sebelum `pip install -r requirements.txt`, buka halaman resmi PyTorch **Start Locally**, pilih Windows + pip + Python dan versi CUDA yang sesuai dengan driver GPU Anda, lalu jalankan perintah instalasi PyTorch yang dihasilkan halaman tersebut. Setelah itu jalankan `pip install -r requirements.txt`. Jangan menebak nomor CUDA atau memasang wheel CUDA yang tidak cocok.

Verifikasi instalasi:

```powershell
python -c "import torch, cv2; import PySide6; import ultralytics; print('Torch:', torch.__version__); print('CUDA available:', torch.cuda.is_available()); print('OpenCV:', cv2.__version__); print('Ultralytics:', ultralytics.__version__)"
```

### D. Pilih interpreter VS Code

Tekan `Ctrl+Shift+P` → **Python: Select Interpreter** → pilih interpreter dari folder project ` .venv\Scripts\python.exe `.

## 4. Pasang model Roboflow Anda

1. Salin file hasil training, biasanya bernama `best.pt`.
2. Letakkan di `Buoy_Detection_System/weights/best.pt`.
3. Pastikan nama file persis `best.pt` atau ubah `MODEL_PATH` di `config.py`.
4. Jalankan aplikasi. Nama kelas akan dibaca langsung dari metadata model YOLO saat model berhasil dimuat.

### Konfigurasi mapping nama kelas

Aplikasi mencoba mengenali beberapa alias umum secara otomatis, seperti `red buoy`, `red_buoy`, `buoy_merah`, `green buoy`, dan `buoy_hijau`.

Apabila nama kelas pada model berbeda, edit `CLASS_NAME_MAP` dalam `config.py`. Contoh:

```python
CLASS_NAME_MAP = {
    "buoy_merah": "red",
    "buoy_hijau": "green",
}
```

Kunci harus sama dengan nama kelas yang dibaca model (pencocokan tidak membedakan huruf besar/kecil dan underscore/hyphen dinormalisasi). Nilai mapping harus `red` atau `green`. Anda juga dapat menambah alias pada `RED_CLASS_ALIASES` dan `GREEN_CLASS_ALIASES`.

Jika model Anda menamai kelas dengan nama lain, lihat bagian **MODEL INFORMATION** pada sidebar setelah model dimuat, lalu masukkan nama persis tersebut ke mapping.

## 5. Jalankan aplikasi

Dari root project dan dengan `.venv` aktif:

```powershell
python main.py
```

## 6. Cara penggunaan

1. Hubungkan kamera laptop atau webcam USB.
2. Klik **Refresh Camera**. Program mencoba indeks kamera 0–5.
3. Pilih kamera dari dropdown.
4. Atur confidence threshold (contoh awal 45%) dan input size (640 × 640).
5. Klik **Start Detection**.
6. Tunggu model selesai dimuat. Jika `best.pt` valid, bounding box dan jumlah buoy akan tampil.
7. Klik **Capture Image** untuk menyimpan frame teranotasi ke folder `captures/`.
8. Klik **Stop Detection** untuk melepas kamera.

Saat kamera sedang berjalan, memilih kamera lain pada dropdown akan menghentikan worker lama, melepas perangkatnya, kemudian membuka kamera baru.

## 7. Alur dan arsitektur

```text
Camera dropdown
      │
      ▼
CameraManager ── OpenCV VideoCapture
      │
      ▼
DetectionWorker (QThread)
      │ frame BGR
      ▼
BuoyDetector ── local weights/best.pt (Ultralytics YOLO)
      │ annotated frame + counters
      ▼
Qt signals
      │
      ▼
PySide6 GUI ── video, metrics, FPS, event log, capture
```

- `main.py`: membuat QApplication dan membuka MainWindow.
- `ui.py`: seluruh komponen GUI, kontrol kamera, pengaturan, counter, log, dan capture.
- `camera_manager.py`: mencoba backend DirectShow, Media Foundation, dan default OpenCV; semua kamera probe dilepas kembali.
- `worker.py`: menjalankan kamera dan inferensi di QThread sehingga GUI tidak menjalankan inferensi di main thread.
- `detector.py`: hanya memuat file model lokal, membaca `model.names`, memetakan kelas, dan menggambar bounding box.
- `config.py`: satu tempat untuk mengubah path model, kamera yang discan, threshold, image size, dan mapping nama kelas.

## 8. Pengujian yang harus dilakukan di laptop

Pengujian perangkat fisik memerlukan akses ke kamera dan file `best.pt` milik Anda. Gunakan checklist ini setelah instalasi:

| Pengujian | Langkah | Hasil yang diharapkan |
|---|---|---|
| Kamera laptop | Refresh Camera, pilih indeks yang terdeteksi, Start | Live preview tampil |
| Webcam eksternal | Sambungkan USB, Refresh, pilih kamera baru | Webcam tampil |
| Pemilihan kamera | Refresh, pilih satu indeks kamera, lalu Start | Hanya satu kamera yang terbuka dan menampilkan preview |
| Red Buoy | Arahkan objek Red Buoy ke kamera | Box merah dan label kelas/confidence muncul |
| Green Buoy | Arahkan objek Green Buoy ke kamera | Box hijau dan label kelas/confidence muncul |
| Counter | Tampilkan beberapa buoy | Counter sesuai objek pada frame saat itu |
| Confidence | Ubah slider | Jumlah deteksi berubah sesuai threshold |
| Stop | Klik Stop Detection | Frame berhenti dan kamera dilepas |
| Capture | Saat preview aktif, klik Capture Image | JPG tersimpan di `captures/` |
| Model hilang | Pindahkan sementara `best.pt` | Aplikasi tetap terbuka; preview kamera bisa berjalan tanpa deteksi |

**Batas validasi:** source code dapat diperiksa secara sintaksis, tetapi keberhasilan deteksi aktual, kecocokan label dan akurasi hanya dapat dipastikan menggunakan `best.pt`, kamera, dan kondisi pencahayaan/perangkat Anda. Tidak ada file model palsu di dalam project ini.

## 9. Troubleshooting

### `No module named ...`
Pastikan `.venv` aktif dan interpreter VS Code benar. Jalankan ulang:

```powershell
python -m pip install -r requirements.txt
```

### PowerShell tidak mengizinkan aktivasi venv
Gunakan `Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass`, atau aktifkan melalui `cmd` dengan `.venv\Scripts\activate.bat`.

### Kamera tidak ditemukan
- Pastikan kamera terlihat di Windows Settings → Bluetooth & devices → Cameras.
- Tutup aplikasi lain yang mungkin sedang memakai kamera (Teams, Zoom, browser, aplikasi Camera).
- Klik Refresh Camera setelah webcam USB dipasang.
- Coba indeks lain jika Anda mengubah `CAMERA_SCAN_RANGE` dalam `config.py`.
- Beberapa kamera virtual atau kamera jaringan memerlukan driver/stream URL khusus dan tidak selalu muncul sebagai indeks OpenCV.

### Kamera terbuka tetapi layar hitam / gagal membaca frame
Coba cabut-pasang webcam, ganti port USB, tutup aplikasi kamera lain, atau perbarui driver. Backend dicoba berurutan melalui DirectShow, Media Foundation, lalu backend default OpenCV.

### `best.pt` tidak ditemukan
Pastikan file berada di `weights/best.pt`. Periksa ejaan nama dan ekstensi file Windows (hindari `best.pt.pt`).

### Model terbaca tetapi kelas buoy tidak terhitung
Periksa nama kelas yang ditampilkan di **MODEL INFORMATION**. Tambahkan nama kelas tersebut ke `CLASS_NAME_MAP`, misalnya `{"class_merah": "red", "class_hijau": "green"}`. Kelas yang tidak dipetakan tetap ditampilkan sebagai objek dengan box warna netral dan masuk ke total, tetapi tidak menambah counter Red/Green.

### GPU NVIDIA tidak digunakan
Jalankan:

```powershell
python -c "import torch; print(torch.cuda.is_available()); print(torch.version.cuda)"
```

Jika `False`, kemungkinan PyTorch yang terpasang adalah build CPU, driver tidak cocok, atau lingkungan GPU belum terkonfigurasi. Instal ulang PyTorch menggunakan perintah resmi sesuai pilihan CUDA/driver Anda. Sistem tetap dapat berjalan di CPU.

### Inferensi lambat
- Pastikan laptop memiliki mode daya/performa yang sesuai.
- Coba turunkan input size ke 512 atau 416.
- Naikkan confidence threshold untuk mengurangi jumlah box yang diproses (ini tidak selalu mempercepat inferensi secara signifikan).
- Gunakan GPU NVIDIA dengan PyTorch CUDA yang cocok bila tersedia.

### `DLL load failed` atau konflik library
Buat ulang virtual environment yang bersih, lalu instal ulang dependensi. Hindari mencampur instalasi `opencv-python` dan `opencv-contrib-python` dalam satu environment.

## 10. Catatan teknis

- Counter diperbarui berdasarkan deteksi pada **frame saat ini**, bukan pelacakan ID objek. Objek yang sama akan tetap dihitung pada setiap frame selama terdeteksi.
- Total objek mencakup seluruh kelas yang terdeteksi model. Counter Red/Green hanya bertambah jika kelas terpetakan ke `red`/`green`.
- Sistem ini menjalankan inference secara lokal; frame tidak dikirim ke Roboflow atau layanan cloud.
- Deteksi buoy hanya sebaik kualitas dataset, hasil training, resolusi kamera, pencahayaan, dan sudut pandang.


## Model yang disertakan

Project siap ini sudah berisi `weights/best.pt` hasil model yang dikirim pengguna. Nama kelas yang dibaca dari metadata checkpoint: `red_buoy` dan `Green_Buoy` (mapping eksplisit ke red/green telah disiapkan di `config.py`). Jangan buka/edit `best.pt` sebagai teks.


## 11. Kontrol Thruster dengan Pixhawk (ArduRover)

### 11.1 Arsitektur

Program mengenali firmware Pixhawk secara otomatis (`AUTOPILOT = "auto"` di `config.py`).

```text
 Kamera Utama (index 0) ─> Mini PC (Python) ─> Keputusan: MAJU / MUNDUR / NETRAL
                               YOLO best.pt       └─> MAVLink ke Pixhawk (USB)
                                                 PX4      : MANUAL_CONTROL (seperti joystick QGC)
                                                 ArduRover: RC_CHANNELS_OVERRIDE ch3
                                                      │
                                                      ▼
                                       Pixhawk (mode MANUAL) ─> output motor ─> ESC bidirectional ─> Thruster
```

PX4 Rover: program membaca parameter `RO_STICK_MAP` dari Pixhawk. Pemetaan 1/3 mengirim gerak maju-mundur melalui `MANUAL_CONTROL.z`; pemetaan 2/4 melalui `MANUAL_CONTROL.x`. Sumbu yang tidak dipakai dijaga netral. Jika parameter tidak terbaca, program menunggu sebentar lalu memakai default PX4 Rover (3).

### 11.2 Wiring

1. Kabel sinyal ESC (putih/kuning = S, hitam/coklat = −) → salah satu output **MAIN/PWM** Pixhawk. Catat nomornya (mis. MAIN 1).
2. Daya ESC dari baterai melalui sekring/saklar. **Pasang kill switch fisik** pada baterai thruster. Sambungkan baterai **paling akhir**.
3. Pixhawk → mini PC dengan kabel USB data.
4. Satu kamera utama → port USB (jika menggunakan webcam eksternal).

### 11.3 Setup PX4 di QGroundControl (firmware PX4 / v1.16+)

1. **Configure → Airframe**: pilih *Generic Rover Differential* (atau *Generic Rover Ackermann*) → *Apply and Restart*.
2. **Configure → Actuators**:
   - Pada output tempat ESC dicolok (mis. `PWM MAIN 1`), pilih fungsi **Motor** (mis. *Left Motor*/*Motor 1*; pada frame Differential pilih salah satu motor saja).
   - Atur **Disarmed = 1500**, **Minimum = 1100**, **Maximum = 1900** (sesuai ESC bidirectional).
   - Jika ada opsi **Reversible** untuk motor itu, centang.
   - Uji dengan slider di bagian *Actuator Testing* (thruster di air!): slider di tengah = diam, ke atas = maju, ke bawah = mundur.
3. **Configure → Parameters**:
   | Parameter | Nilai | Keterangan |
   |---|---|---|
   | `COM_RC_IN_MODE` | 1 | Terima perintah joystick/MAVLink (dari QGC atau program ini) |
   | `COM_RC_LOSS_T` | 0.5 | Perintah hilang 0,5 s → failsafe |
4. **Configure → Safety**: *RC/Joystick Loss Failsafe* → pilih **Hold mode** atau **Disarm** (bukan *Return mode*), agar thruster berhenti jika program mati.
5. **Uji dulu dengan Virtual Joystick QGC** (Settings → General → Virtual Joystick), mode **Manual**, ARM, gerakkan stick kiri naik/turun. Program Python mengirim perintah yang sama persis.
6. **Tutup QGroundControl** sebelum menjalankan program (satu port USB hanya untuk satu program).

### 11.3b Alternatif: parameter ArduRover

Jika Pixhawk memakai ArduRover, gunakan parameter berikut (Mission Planner/QGC → Full Parameter List):

| Parameter | Nilai | Keterangan |
|---|---|---|
| `FRAME_CLASS` | 2 | Boat |
| `SERVO3_FUNCTION` | 70 | Throttle → thruster di MAIN OUT 3 |
| `SERVO3_MIN` / `SERVO3_TRIM` / `SERVO3_MAX` | 1100 / 1500 / 1900 | Sesuaikan ESC |
| `RC3_MIN` / `RC3_TRIM` / `RC3_MAX` | 1100 / **1500** / 1900 | `RC3_TRIM` harus 1500 |
| `RC_OVERRIDE_TIME` | 1 | Override dilepas 1 s setelah program mati |
| `FS_GCS_ENABLE` / `FS_ACTION` | 1 / 2 | Failsafe → HOLD |
| `SYSID_MYGCS` (4.7+: `MAV_GCS_SYSID`) | 255 | Sama dengan `MAVLINK_SOURCE_SYSTEM` |

### 11.4 Instalasi tambahan

```powershell
pip install -r requirements.txt     # sudah termasuk pymavlink & pyserial
```

Tentukan port di `config.py`:

```python
MAVLINK_CONNECTION = "auto"          # coba deteksi otomatis
# MAVLINK_CONNECTION = "COM5"        # Windows: lihat Device Manager > Ports (COM & LPT)
# MAVLINK_CONNECTION = "/dev/ttyACM0" # Linux
```

> **Satu port COM hanya bisa dibuka satu program.** Tutup Mission Planner/QGroundControl yang memakai port USB yang sama, atau gunakan MAVProxy (11.7).

### 11.5 Urutan uji (WAJIB berurutan)

1. **Uji thruster tanpa kamera** — kapal diikat / thruster di dalam air:
   ```powershell
   python test_thruster.py --percent 15
   ```
   Urutan: netral → maju 3 s → netral → mundur 3 s → netral → disarm.
   Jika arah terbalik, set `REVERSE_THRUSTER_DIRECTION = True` di `config.py`.
2. **Uji logika tanpa Pixhawk** — arahkan buoy ke kamera dan lihat keputusannya:
   ```powershell
   python run_headless.py --dry-run --show
   ```
3. **GUI lengkap**:
   ```powershell
   python main.py
   ```
   1. Pilih satu *Kamera Utama* (default indeks 0) → **Start Detection**.
   2. **Connect Pixhawk** → tunggu status `CONNECTED`.
   3. **ARM** (konfirmasi) → thruster masih NETRAL.
   4. Atur slider **Tenaga thruster** (mulai 20–30 %).
   5. Nyalakan **AUTO THRUST: ON** → thruster mengikuti buoy.
   6. Darurat: tombol **EMERGENCY STOP** atau tekan **Esc** → netral + force disarm.
4. **Mode tanpa GUI di kapal** (opsional, lebih ringan):
   ```powershell
   python run_headless.py --arm --percent 30
   ```
   `--arm` = ARM otomatis setelah terhubung. Tanpa `--arm`, ARM manual via remote RC / Mission Planner. `Ctrl+C` = netral + disarm.

### 11.6 Pengaturan di `config.py`

| Setting | Default | Fungsi |
|---|---|---|
| `CAMERA_INDEX` | 0 | Indeks kamera utama default |
| `DEFAULT_THRUST_PERCENT` | 30 | Tenaga awal (% dari PWM penuh) |
| `PWM_NEUTRAL`, `PWM_MIN`, `PWM_MAX` | 1500, 1100, 1900 | Rentang ESC (ArduRover). PX4: atur di QGC Actuators |
| `REVERSE_THRUSTER_DIRECTION` | False | Balik arah jika thruster terpasang terbalik |
| `CAMERA_SCAN_RANGE` | `range(0, 6)` | Rentang indeks yang diperiksa saat scan pilihan kamera |
| `CONFIRM_TIME_S` | 0.3 | Buoy harus terlihat stabil sekian detik sebelum thruster bergerak |
| `LOST_HOLD_S` | 0.3 | Toleransi deteksi berkedip sebelum kembali netral |
| `AUTOPILOT` | "auto" | "px4" / "ardupilot" / deteksi otomatis |
| `COMMAND_TIMEOUT_S` | 0.7 | Watchdog: tanpa perintah baru → netral |
| `DIRECTION_CHANGE_PAUSE_S` | 0.5 | Jeda netral saat ganti maju ↔ mundur |
| `CAMERA_FRAME_WIDTH/HEIGHT` | 1280×720 | Turunkan ke 640×480 bila mini PC berat |

### 11.7 Memantau lewat WiFi dengan Mission Planner (opsional)

Jika ingin Mission Planner di laptop tetap tersambung sementara program memakai USB Pixhawk, jalankan MAVProxy di mini PC sebagai "pembagi":

```powershell
pip install MAVProxy
mavproxy.py --master=COM5 --baudrate 115200 --out=udp:127.0.0.1:14551 --out=udp:<IP_LAPTOP>:14550
```

Lalu di `config.py`: `MAVLINK_CONNECTION = "udpin:0.0.0.0:14551"`. Mission Planner di laptop: koneksi **UDP**, port **14550**.

Jika Pixhawk memakai modul WiFi telemetry (ESP8266/ESP32) dan mini PC tersambung ke WiFi itu: `MAVLINK_CONNECTION = "udpin:0.0.0.0:14550"`.

### 11.8 Fitur keamanan yang sudah ada di program

- Thruster **netral** saat: tidak ada buoy, merah & hijau terlihat bersamaan, kamera putus, AUTO OFF, atau disarm.
- **Watchdog** di program: GUI/kamera macet → netral dalam 0,7 s.
- **Failsafe Pixhawk**: program/mini PC mati → PX4: *RC/Joystick Loss Failsafe* setelah `COM_RC_LOSS_T`; ArduRover: override lepas (`RC_OVERRIDE_TIME`) + `FS_GCS_ENABLE`.
- Link Pixhawk putus → AUTO THRUST otomatis OFF.

### 11.9 Troubleshooting thruster

| Gejala | Solusi |
|---|---|
| `pymavlink belum terinstal` | `pip install pymavlink pyserial` |
| `Pixhawk tidak ditemukan otomatis` | Isi `MAVLINK_CONNECTION` dengan port yang benar (COMx / /dev/ttyACM0) |
| Tidak ada heartbeat | Port dipakai Mission Planner, kabel USB data rusak, atau salah port (Pixhawk punya 2 port COM: coba yang lain) |
| PX4: `Arming denied: manual control lost` / tidak ada respon | Set `COM_RC_IN_MODE = 1`, pastikan program/QGC joystick mengirim perintah, reboot Pixhawk |
| PX4: Armed tapi thruster diam | Pastikan mode Rover Manual, `COM_RC_IN_MODE` menerima MAVLink, dan cek log `RO_STICK_MAP` dari program; lalu cek fungsi motor pada QGC Actuators |
| ArduRover: ARM ditolak, `PreArm: RC not calibrated` / `Throttle failsafe` | Sambungkan & kalibrasi receiver RC (disarankan sebagai cadangan). Tanpa receiver: `FS_THR_ENABLE = 0` dan hilangkan bit *RC Channels* (64) dari `ARMING_CHECK` — lakukan dengan hati-hati |
| ARM ditolak, `PreArm: Compass`/`Accels`/`Safety switch` | Kalibrasi sensor di Mission Planner, atau tekan tombol safety / set `BRD_SAFETY_DEFLT = 0` |
| Armed tetapi thruster diam | Mode harus `MANUAL`; cek `SERVO3_FUNCTION = 70`; cek `SYSID_MYGCS = 255`; cek ESC sudah inisialisasi (bunyi beep) |
| Thruster jalan saat seharusnya netral | `RC3_TRIM` bukan 1500 atau `SERVO3_TRIM` bukan 1500 → set 1500, reboot |
| Arah maju/mundur terbalik | `REVERSE_THRUSTER_DIRECTION = True` |
| Thruster tersendat-sendat | Deteksi berkedip: naikkan `CONFIRM_TIME_S` / `LOST_HOLD_S`, atau perbaiki model/pencahayaan |
| Kamera lambat atau gagal dibuka | Periksa koneksi/driver kamera, turunkan resolusi di `config.py`, atau turunkan input size ke 416/320 |

> ⚠️ Program ini belum diuji pada perangkat fisik Anda. Selalu uji pertama kali dengan kapal diikat, tenaga kecil, dan kill switch baterai dalam jangkauan.

---

## 12. Pembaruan GUI, kamera normal, dan telemetri MAVLink

### 12.1 Kamera tidak mirror

`worker.py` membalik frame secara horizontal setelah proses deteksi agar preview dan hasil capture tampil normal. Pengaturannya ada di `config.py`:

```python
CAMERA_FLIP_HORIZONTAL = True
```

YOLO tetap menerima frame kamera asli; pembalikan hanya diterapkan ke frame tampilan/capture. Jika kamera yang dipakai ternyata sudah mengirim orientasi normal, ubah nilainya menjadi `False`.

### 12.2 Dashboard telemetri

GUI menampilkan preview Kamera 1, peta Leaflet/OpenStreetMap, persentase baterai, tegangan/arus, status fault baterai, serta Roll/Pitch/Yaw. Peta akan memusatkan marker saat koordinat GPS valid diterima. Peta Leaflet membutuhkan koneksi internet untuk mengambil library Leaflet dan tile OpenStreetMap; komponen tampilan browsernya disediakan oleh paket `PySide6-WebEngine` di `requirements.txt`.

### 12.3 Modul `mavlink.py`

Telemetri tidak membuka koneksi serial kedua. `ThrusterController` tetap menjadi pemilik satu koneksi MAVLink, lalu meneruskan pesan `GPS_RAW_INT`, `GLOBAL_POSITION_INT`, `SYS_STATUS`, `BATTERY_STATUS`, dan `ATTITUDE` ke `MAVLinkTelemetry` di `mavlink.py`. Dengan demikian, pembacaan telemetri tidak berebut port COM dengan pengiriman perintah thruster.

Persentase baterai berasal dari `battery_remaining`. Indikator health menggunakan `BATTERY_STATUS.fault_bitmask`: `NO FAULT REPORTED` berarti autopilot tidak melaporkan fault melalui field tersebut; `FAULT` berarti bit fault aktif; `UNKNOWN` berarti field belum tersedia. MAVLink umum tidak memberikan persentase State of Health (SOH) baterai yang terkalibrasi, jadi aplikasi tidak mengarang nilai health dalam persen.

### 12.4 Menjalankan versi terbaru

```powershell
python -m pip install -r requirements.txt
python main.py
```

Klik **Connect Pixhawk** untuk mulai menerima telemetri. Pastikan port yang dipilih benar dan tidak sedang dibuka Mission Planner/QGroundControl secara langsung. GPS, baterai, dan attitude akan terisi ketika autopilot mengirim pesan terkait. Untuk peta, komputer perlu koneksi internet.
