"""Mode TANPA GUI: satu kamera + YOLO + kontrol thruster.

Contoh:
    # Uji logika saja, tanpa Pixhawk (thruster tidak disentuh):
    python run_headless.py --dry-run --show

    # Operasi penuh: sambung Pixhawk dan ARM otomatis:
    python run_headless.py --arm --percent 30

    # Pilih indeks kamera lain (tetap satu kamera aktif):
    python run_headless.py --camera 1 --dry-run --show

Tanpa --arm, program terhubung ke Pixhawk tetapi Anda harus ARM sendiri.
Ctrl+C = netral + disarm + keluar.
"""
from __future__ import annotations

import argparse
import threading
import time

import cv2

from camera_manager import CameraManager
from config import (
    CAMERA_FRAME_HEIGHT,
    CAMERA_FRAME_WIDTH,
    CAMERA_INDEX,
    CAMERA_STALE_S,
    CONFIRM_TIME_S,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
    DEFAULT_THRUST_PERCENT,
    LOST_HOLD_S,
    MAVLINK_CONNECTION,
)
from decision import COMMAND_LABELS, NEUTRAL, ThrustDecision


class CameraLoop(threading.Thread):
    """Satu thread untuk membaca satu kamera dan menjalankan deteksi YOLO."""

    def __init__(
        self,
        camera_index: int,
        decision: ThrustDecision,
        lock: threading.Lock,
        confidence: float,
        imgsz: int,
        show: bool,
    ) -> None:
        super().__init__(name="main-camera", daemon=True)
        self.index = int(camera_index)
        self.decision = decision
        self.lock = lock
        self.confidence = float(confidence)
        self.imgsz = int(imgsz)
        self.show = bool(show)
        self.stop_event = threading.Event()
        self.latest_frame = None
        self.fps = 0.0
        self.error = ""

    def run(self) -> None:
        cap = None
        try:
            cap, backend = CameraManager.open_camera(self.index)
            if cap is None:
                self.error = f"Kamera indeks {self.index} gagal dibuka."
                print(self.error)
                return

            cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_FRAME_WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_FRAME_HEIGHT)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            print(f"[kamera] indeks {self.index} terbuka ({backend})")

            from detector import BuoyDetector  # import berat, dilakukan di thread kamera

            detector = BuoyDetector()
            previous_time = time.perf_counter()
            while not self.stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    self.error = "Kamera gagal membaca frame. Periksa kabel atau driver kamera."
                    print(self.error)
                    break

                annotated, stats = detector.detect(frame, self.confidence, self.imgsz)
                with self.lock:
                    self.decision.update(
                        stats["red"],
                        stats["green"],
                        time.monotonic(),
                    )

                current_time = time.perf_counter()
                instantaneous_fps = 1.0 / max(current_time - previous_time, 1e-6)
                previous_time = current_time
                self.fps = (
                    instantaneous_fps
                    if self.fps == 0
                    else 0.85 * self.fps + 0.15 * instantaneous_fps
                )
                if self.show:
                    self.latest_frame = annotated
        except Exception as exc:
            self.error = f"Kesalahan kamera/deteksi: {exc}"
            print(self.error)
        finally:
            if cap is not None:
                cap.release()
            print("[kamera] kamera utama dilepas")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--camera",
        type=int,
        default=CAMERA_INDEX,
        help="indeks kamera utama (default: 0)",
    )
    parser.add_argument(
        "--port",
        default=MAVLINK_CONNECTION,
        help="port Pixhawk (COM5, /dev/ttyACM0, auto, udpin:...)",
    )
    parser.add_argument("--percent", type=float, default=DEFAULT_THRUST_PERCENT, help="tenaga thruster (persen)")
    parser.add_argument("--conf", type=float, default=DEFAULT_CONFIDENCE, help="confidence threshold 0-1")
    parser.add_argument("--imgsz", type=int, default=DEFAULT_IMAGE_SIZE, help="ukuran input YOLO")
    parser.add_argument("--arm", action="store_true", help="ARM otomatis setelah terhubung")
    parser.add_argument("--dry-run", action="store_true", help="tanpa Pixhawk, hanya cetak keputusan")
    parser.add_argument("--show", action="store_true", help="tampilkan jendela video")
    args = parser.parse_args()

    decision = ThrustDecision(
        confirm_time_s=CONFIRM_TIME_S,
        lost_hold_s=LOST_HOLD_S,
        stale_timeout_s=CAMERA_STALE_S,
    )
    lock = threading.Lock()
    camera = CameraLoop(
        args.camera,
        decision,
        lock,
        args.conf,
        args.imgsz,
        args.show,
    )

    controller = None
    if not args.dry_run:
        from thruster_controller import ThrusterController

        controller = ThrusterController(connection=args.port, thrust_percent=args.percent)
        controller.start()

    camera.start()
    arm_attempts = 0
    last_arm_try = 0.0
    last_print = 0.0
    last_command = None

    try:
        while camera.is_alive():
            now = time.monotonic()
            with lock:
                command = decision.compute(now)
                reason = decision.reason
                red, green, fresh = decision.totals(now)

            if command != last_command:
                print(f"\n>> KEPUTUSAN: {COMMAND_LABELS[command]} ({reason})")
                last_command = command

            if controller is not None:
                controller.set_command(command)
                for message in controller.pop_messages():
                    print(message)
                status = controller.status()
                if (
                    args.arm
                    and status["connected"]
                    and not status["armed"]
                    and arm_attempts < 3
                    and now - last_arm_try > 5.0
                ):
                    arm_attempts += 1
                    last_arm_try = now
                    print(f"ARM otomatis (percobaan {arm_attempts}/3)")
                    controller.arm()
                if status["armed"]:
                    arm_attempts = 3

            if now - last_print > 1.0:
                last_print = now
                fps_text = f"{camera.fps:4.1f}fps"
                if controller is not None:
                    status = controller.status()
                    link = (
                        f"{status['autopilot'].upper()}={'OK' if status['connected'] else '--'} "
                        f"{status['mode']} {'ARMED' if status['armed'] else 'DISARMED'} {status['signal']}"
                    )
                else:
                    link = "DRY-RUN"
                print(
                    f"\rR={red} G={green} camera={'OK' if fresh else '--'} | "
                    f"{COMMAND_LABELS[command]:<6} | {link} | {fps_text}   ",
                    end="",
                    flush=True,
                )

            if args.show:
                if camera.latest_frame is not None:
                    cv2.imshow("Kamera Utama", camera.latest_frame)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break

            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nCtrl+C -> berhenti")
    finally:
        camera.stop_event.set()
        camera.join()
        if controller is not None:
            controller.set_command(NEUTRAL)
            controller.stop(disarm=True)
            for message in controller.pop_messages():
                print(message)
        if args.show:
            cv2.destroyAllWindows()

    if camera.error:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
