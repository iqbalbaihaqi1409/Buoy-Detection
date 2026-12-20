"""Uji thruster TANPA kamera: netral -> maju -> netral -> mundur -> netral.

Jalankan ini SEBELUM mencoba mode otomatis, untuk memastikan:
    - koneksi Pixhawk benar,
    - ARM berhasil,
    - arah maju/mundur thruster benar.

Contoh:
    python test_thruster.py                      (port dari config.py)
    python test_thruster.py --port COM5 --percent 15
    python test_thruster.py --port /dev/ttyACM0 --seconds 2

Thruster harus berada di dalam air / terpasang aman. Tekan Ctrl+C kapan saja
untuk EMERGENCY STOP.
"""
from __future__ import annotations

import argparse
import time

from config import MAVLINK_CONNECTION
from decision import COMMAND_LABELS, FORWARD, NEUTRAL, REVERSE
from thruster_controller import ThrusterController


def hold(ctrl: ThrusterController, command: str, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ctrl.set_command(command)
        for msg in ctrl.pop_messages():
            print(msg)
        st = ctrl.status()
        print(f"\r  {COMMAND_LABELS[command]:<7} {st['signal']}  armed={st['armed']}  mode={st['mode']}   ", end="")
        time.sleep(0.1)
    print()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default=MAVLINK_CONNECTION, help="COM5, /dev/ttyACM0, udpin:0.0.0.0:14550, auto")
    parser.add_argument("--percent", type=float, default=20.0, help="tenaga uji (persen), default 20")
    parser.add_argument("--seconds", type=float, default=3.0, help="lama maju/mundur, default 3 s")
    args = parser.parse_args()

    ctrl = ThrusterController(connection=args.port, thrust_percent=args.percent)
    ctrl.start()
    print(f"Menghubungkan ke Pixhawk ({args.port}) ...")
    deadline = time.monotonic() + 20
    while not ctrl.status()["connected"] and time.monotonic() < deadline:
        ctrl.set_command(NEUTRAL)
        for msg in ctrl.pop_messages():
            print(msg)
        time.sleep(0.2)
    if not ctrl.status()["connected"]:
        print("GAGAL: Pixhawk tidak terhubung. Cek port/kabel.")
        ctrl.stop()
        return 1

    if input("Thruster akan berputar. Area aman? ketik 'ya' untuk lanjut: ").strip().lower() != "ya":
        ctrl.stop()
        return 0

    try:
        ctrl.arm()
        print("ARM ...")
        deadline = time.monotonic() + 8
        while not ctrl.status()["armed"] and time.monotonic() < deadline:
            ctrl.set_command(NEUTRAL)
            for msg in ctrl.pop_messages():
                print(msg)
            time.sleep(0.2)
        if not ctrl.status()["armed"]:
            print("GAGAL ARM. Baca pesan 'PreArm' di atas, lalu lihat README bagian Troubleshooting.")
            ctrl.stop()
            return 1

        print("1) NETRAL");  hold(ctrl, NEUTRAL, 2)
        print("2) MAJU");    hold(ctrl, FORWARD, args.seconds)
        print("3) NETRAL");  hold(ctrl, NEUTRAL, 2)
        print("4) MUNDUR");  hold(ctrl, REVERSE, args.seconds)
        print("5) NETRAL");  hold(ctrl, NEUTRAL, 2)
        print(f"Firmware terdeteksi: {ctrl.status()['autopilot'].upper()}")
        print("Selesai. Jika arah terbalik, set REVERSE_THRUSTER_DIRECTION = True di config.py")
    except KeyboardInterrupt:
        print("\nEMERGENCY STOP")
        ctrl.emergency_stop()
        time.sleep(0.5)
    finally:
        ctrl.stop(disarm=True)
        for msg in ctrl.pop_messages():
            print(msg)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
