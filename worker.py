
"""Background worker untuk membaca kamera dan menjalankan deteksi YOLO."""

from __future__ import annotations

import threading
import time

import cv2

from PySide6.QtCore import QThread, Signal
from PySide6.QtGui import QImage

from camera_manager import CameraManager

from config import (
    CAMERA_FRAME_HEIGHT,
    CAMERA_FRAME_WIDTH,
    CAMERA_FLIP_HORIZONTAL,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
)

from detector import BuoyDetector


class DetectionWorker(QThread):
    """
    Worker untuk:
    1. Membuka kamera.
    2. Membaca frame kamera.
    3. Memperbaiki orientasi gambar (mirror).
    4. Menjalankan deteksi YOLO.
    5. Mengirim gambar dan statistik ke GUI.
    """

    # Signal untuk mengirim gambar ke GUI
    frame_ready = Signal(QImage)

    # Signal untuk mengirim statistik deteksi
    stats_updated = Signal(object)

    # Signal status model YOLO
    model_status = Signal(bool, str)

    # Signal status kamera
    camera_status = Signal(str)

    # Signal jika terjadi kesalahan
    error_occurred = Signal(str)

    def __init__(
        self,
        camera_index: int,
        confidence: float = DEFAULT_CONFIDENCE,
        image_size: int = DEFAULT_IMAGE_SIZE,
        parent=None,
    ) -> None:

        super().__init__(parent)

        # Menyimpan indeks kamera yang digunakan
        self.camera_index = int(camera_index)

        # Pengaturan confidence YOLO
        self._confidence = float(confidence)

        # Ukuran gambar untuk proses YOLO
        self._image_size = int(image_size)

        # Lock untuk menjaga keamanan perubahan pengaturan
        self._settings_lock = threading.Lock()

        # Lock untuk menyimpan frame terbaru
        self._frame_lock = threading.Lock()

        # Menyimpan gambar terbaru
        self._latest_frame = None

        # Event untuk menghentikan worker
        self._stop_event = threading.Event()

        # Menyimpan pesan error terakhir
        self.last_error = ""

    def stop(self) -> None:
        """Menghentikan proses kamera dan deteksi."""
        self._stop_event.set()

    def update_settings(
        self,
        confidence: float,
        image_size: int,
    ) -> None:
        """Memperbarui pengaturan confidence dan ukuran gambar."""

        with self._settings_lock:
            self._confidence = float(confidence)
            self._image_size = int(image_size)

    def get_latest_frame(self):
        """Mengambil salinan frame terbaru."""

        with self._frame_lock:
            if self._latest_frame is not None:
                return self._latest_frame.copy()

            return None

    def _get_settings(self) -> tuple[float, int]:
        """Mengambil pengaturan YOLO yang sedang digunakan."""

        with self._settings_lock:
            return self._confidence, self._image_size

    def run(self) -> None:
        """Proses utama pembacaan kamera dan deteksi YOLO."""

        capture = None

        try:
            # Membuka kamera berdasarkan indeks yang dipilih
            capture, backend = CameraManager.open_camera(
                self.camera_index
            )

            # Memeriksa apakah kamera berhasil dibuka
            if capture is None:

                message = (
                    f"Kamera indeks {self.camera_index} gagal dibuka. "
                    "Periksa koneksi, izin kamera, atau tutup aplikasi "
                    "lain yang menggunakan kamera."
                )

                self.last_error = message
                self.error_occurred.emit(message)

                return

            # Mengatur resolusi kamera
            capture.set(
                cv2.CAP_PROP_FRAME_WIDTH,
                CAMERA_FRAME_WIDTH,
            )

            capture.set(
                cv2.CAP_PROP_FRAME_HEIGHT,
                CAMERA_FRAME_HEIGHT,
            )

            # Mengurangi antrean frame agar tampilan lebih responsif
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            # Mengirim status kamera ke GUI
            self.camera_status.emit(
                f"CAMERA {self.camera_index} CONNECTED · {backend}"
            )

            # Memuat model YOLO
            detector = None

            try:
                detector = BuoyDetector()

                # Mengambil nama kelas yang dikenali model
                class_summary = (
                    ", ".join(detector.class_names.values())
                    or "No class names"
                )

                self.model_status.emit(
                    True,
                    (
                        f"LOADED · {detector.model_path.name} · "
                        f"{detector.device_label}\n"
                        f"Classes: {class_summary}"
                    ),
                )

            except Exception as exc:

                # Kamera tetap dapat menampilkan preview
                # meskipun model YOLO gagal dimuat
                self.model_status.emit(
                    False,
                    f"MODEL ERROR · {exc}",
                )

            # Variabel untuk menghitung FPS
            previous_time = time.perf_counter()
            smoothed_fps = 0.0

            # Loop utama selama worker belum dihentikan
            while not self._stop_event.is_set():

                # Membaca frame dari kamera
                ok, frame = capture.read()

                # Memeriksa apakah frame berhasil dibaca
                if not ok or frame is None:

                    message = (
                        "Kamera terhubung, tetapi frame gagal dibaca. "
                        "Periksa kabel atau driver kamera."
                    )

                    self.last_error = message
                    self.error_occurred.emit(message)

                    break

                # ==================================================
                # PERBAIKAN MIRROR KAMERA
                # ==================================================

                # Membalik gambar secara horizontal SEBELUM YOLO.
                # Dengan demikian, YOLO mendeteksi objek pada gambar
                # yang orientasinya sama dengan tampilan yang diinginkan.
                if CAMERA_FLIP_HORIZONTAL:
                    frame = cv2.flip(frame, 1)

                # ==================================================
                # PROSES DETEKSI YOLO
                # ==================================================

                if detector is not None:

                    # Mengambil pengaturan YOLO terbaru
                    confidence, image_size = self._get_settings()

                    # Menjalankan deteksi pada frame yang sudah dikoreksi
                    processed_frame, stats = detector.detect(
                        frame,
                        confidence,
                        image_size,
                    )

                else:

                    # Jika model tidak tersedia, tampilkan kamera saja
                    processed_frame = frame

                    stats = {
                        "red": 0,
                        "green": 0,
                        "total": 0,
                        "classes": [],
                        "device": "Unavailable",
                    }

                # ==================================================
                # PERHITUNGAN FPS
                # ==================================================

                current_time = time.perf_counter()

                instantaneous_fps = 1.0 / max(
                    current_time - previous_time,
                    1e-6,
                )

                previous_time = current_time

                # Menghaluskan nilai FPS agar tidak terlalu berubah
                smoothed_fps = (
                    instantaneous_fps
                    if smoothed_fps == 0
                    else (
                        0.82 * smoothed_fps
                        + 0.18 * instantaneous_fps
                    )
                )

                # Menambahkan informasi FPS ke statistik
                stats["fps"] = smoothed_fps
                stats["model_loaded"] = detector is not None
                stats["timestamp"] = current_time

                # ==================================================
                # MENAMPILKAN FRAME KE GUI
                # ==================================================

                # Tidak perlu melakukan flip ulang.
                # Gambar sudah dibalik sebelum proses YOLO.
                display_frame = processed_frame

                # Menyimpan frame terbaru untuk digunakan GUI
                with self._frame_lock:
                    self._latest_frame = display_frame.copy()

                # Mengambil ukuran gambar
                height, width = display_frame.shape[:2]

                # Mengubah format warna BGR menjadi RGB
                rgb_frame = cv2.cvtColor(
                    display_frame,
                    cv2.COLOR_BGR2RGB,
                )

                # Mengubah gambar OpenCV menjadi QImage
                image = QImage(
                    rgb_frame.data,
                    width,
                    height,
                    int(rgb_frame.strides[0]),
                    QImage.Format.Format_RGB888,
                ).copy()

                # Mengirim gambar ke GUI
                self.frame_ready.emit(image)

                # Mengirim statistik deteksi ke GUI
                self.stats_updated.emit(stats)

        except Exception as exc:

            # Menangani kesalahan selama proses kamera atau YOLO
            self.last_error = (
                f"Kesalahan proses kamera/deteksi: {exc}"
            )

            self.error_occurred.emit(self.last_error)

        finally:

            # Melepaskan kamera ketika worker berhenti
            if capture is not None:
                capture.release()

            # Mengirim status bahwa kamera sudah berhenti
            self.camera_status.emit("CAMERA STOPPED")
