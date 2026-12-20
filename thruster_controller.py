"""Kontrol 1 thruster lewat Pixhawk memakai MAVLink. Mendukung PX4 dan ArduRover.

PX4 (dikenali otomatis dari heartbeat):
    Program -> MANUAL_CONTROL (pemetaan otomatis dari RO_STICK_MAP) -> PX4 Rover
            -> output motor di QGC Actuators -> ESC bidirectional -> thruster
    RO_STICK_MAP 1/3 memakai sumbu z (500 = netral); 2/4 memakai sumbu x (0 = netral).
    Syarat di PX4: COM_RC_IN_MODE = 1 (Joystick/MAVLink).

ArduRover:
    Program -> RC_CHANNELS_OVERRIDE channel 3 -> mode MANUAL -> SERVO3 -> ESC -> thruster
    PWM 1500 = diam, >1500 = maju, <1500 = mundur.

Fitur keamanan:
    - Watchdog: jika set_command() tidak dipanggil selama COMMAND_TIMEOUT_S -> NETRAL.
    - Jeda netral saat pindah arah maju <-> mundur.
    - Jika program mati total: PX4 memicu "Manual Control Loss failsafe" setelah
      COM_RC_LOSS_T; ArduPilot melepas override setelah RC_OVERRIDE_TIME.
    - emergency_stop(): netral + force disarm.

Semua komunikasi serial/UDP dikerjakan oleh SATU thread internal, sehingga
method publik aman dipanggil dari GUI thread.
"""
from __future__ import annotations

# Catatan: file ini adalah pengendali thruster. File ini tidak menjalankan YOLO;
# ia hanya menerima keputusan MAJU/MUNDUR/NETRAL dari bagian aplikasi lain.

# queue dipakai agar GUI dapat meminta ARM/DISARM tanpa mengakses koneksi MAVLink
# dari thread GUI secara langsung.
import queue
import threading
import time
from collections import deque
from typing import Any

from config import (
    AUTOPILOT,
    COMMAND_TIMEOUT_S,
    CONTROL_RATE_HZ,
    DEFAULT_THRUST_PERCENT,
    DIRECTION_CHANGE_PAUSE_S,
    HEARTBEAT_TIMEOUT_S,
    MAVLINK_BAUD,
    MAVLINK_CONNECTION,
    MAVLINK_SOURCE_COMPONENT,
    MAVLINK_SOURCE_SYSTEM,
    PWM_MAX,
    PWM_MIN,
    PWM_NEUTRAL,
    REVERSE_THRUSTER_DIRECTION,
    THROTTLE_RC_CHANNEL,
    VEHICLE_MODE,
)
from decision import FORWARD, MOVING, NEUTRAL, REVERSE
from mavlink import MAVLinkTelemetry

# Daftar identitas USB dan kata kunci untuk membantu menemukan Pixhawk otomatis.
# Jika deteksi otomatis tidak menemukan perangkat, isi port secara manual di config.py.
# USB vendor ID yang umum dipakai flight controller ArduPilot/PX4.
_PIXHAWK_USB_VIDS = {0x1209, 0x26AC, 0x2DAE, 0x3162}
_PIXHAWK_KEYWORDS = ("pixhawk", "ardupilot", "px4", "cube", "holybro", "fmu", "mavlink")

# Nomor mode ArduRover (cadangan jika pymavlink tidak bisa memetakan).
_ROVER_MODES = {"MANUAL": 0, "ACRO": 1, "STEERING": 3, "HOLD": 4, "LOITER": 5}
# PX4 "main mode" (custom_mode bit 16-23).
_PX4_MAIN_MODES = {"MANUAL": 1, "ALTCTL": 2, "POSCTL": 3, "POSITION": 3, "ACRO": 5, "STABILIZED": 7}

_FORCE_DISARM_MAGIC = 21196
_MAV_AUTOPILOT_ARDUPILOTMEGA = 3
_MAV_AUTOPILOT_PX4 = 12
_MAV_CMD_DO_SET_MODE = 176


# -----------------------------------------------------------------------------
# KONVERSI PERINTAH
# Fungsi-fungsi di bawah mengubah keputusan aplikasi menjadi besaran kontrol.
# Nilai throttle dinormalisasi: -1.0 = mundur penuh, 0.0 = netral, +1.0 = maju penuh.
# -----------------------------------------------------------------------------
def throttle_for(command: str, thrust_percent: float) -> float:
    """Perintah + persen tenaga -> throttle ternormalisasi -1.0 .. +1.0."""
    pct = max(0.0, min(100.0, float(thrust_percent))) / 100.0
    if REVERSE_THRUSTER_DIRECTION and command in MOVING:
        command = REVERSE if command == FORWARD else FORWARD
    if command == FORWARD:
        return pct
    if command == REVERSE:
        return -pct
    return 0.0


# Konversi throttle ternormalisasi ke PWM mikrodetik.
# Jalur ArduPilot memakai PWM override; pada PX4 nilai ini hanya ditampilkan
# sebagai perkiraan di status GUI, bukan sinyal PWM yang dikirim langsung.
def pwm_from_throttle(throttle: float) -> int:
    """Throttle -1..1 -> PWM µs (dipakai ArduPilot, dan sebagai perkiraan untuk PX4)."""
    t = max(-1.0, min(1.0, float(throttle)))
    if t >= 0:
        pwm = PWM_NEUTRAL + (PWM_MAX - PWM_NEUTRAL) * t
    else:
        pwm = PWM_NEUTRAL + (PWM_NEUTRAL - PWM_MIN) * t
    return int(round(max(PWM_MIN, min(PWM_MAX, pwm))))


# Untuk sumbu MAVLink z, PX4 menggunakan 500 sebagai posisi netral.
# Nilai di bawah 500 berarti satu arah, sedangkan di atas 500 berarti arah sebaliknya.
def px4_z_from_throttle(throttle: float) -> int:
    """Throttle -1..1 -> MANUAL_CONTROL.z 0..1000 (PX4: 500 = netral)."""
    t = max(-1.0, min(1.0, float(throttle)))
    return int(round(500 + 500 * t))


# Susun empat sumbu MANUAL_CONTROL (x, y, z, r) berdasarkan pemetaan
# RO_STICK_MAP yang dibaca dari parameter PX4. Sumbu yang tidak digunakan
# selalu dijaga netral agar tidak memberi perintah gerak yang tidak disengaja.
def px4_manual_control_axes(throttle: float, ro_stick_map: int = 3) -> tuple[int, int, int, int]:
    """
    Buat sumbu MANUAL_CONTROL sesuai pemetaan PX4 Rover (RO_STICK_MAP).

    PX4 Rover: RO_STICK_MAP 1/3 menggunakan throttle (MAVLink z) untuk maju,
    sedangkan RO_STICK_MAP 2/4 menggunakan pitch (MAVLink x) untuk maju.
    Sumbu yang tidak dipakai dijaga netral.
    """
    t = max(-1.0, min(1.0, float(throttle)))
    stick_map = int(ro_stick_map)

    if stick_map in (2, 4):
        x = int(round(1000 * t))
        z = 500
    else:
        x = 0
        z = px4_z_from_throttle(t)

    return x, 0, z, 0


def pwm_for(command: str, thrust_percent: float) -> int:
    """Kompatibilitas lama: perintah + persen -> PWM."""
    return pwm_from_throttle(throttle_for(command, thrust_percent))


# -----------------------------------------------------------------------------
# KELAS UTAMA PENGENDALI THRUSTER
# Komunikasi MAVLink dijalankan oleh satu thread internal. GUI cukup memanggil
# set_command(), arm(), disarm(), atau emergency_stop().
# -----------------------------------------------------------------------------
class ThrusterController:
    def __init__(
        self,
        connection: str = MAVLINK_CONNECTION,
        baud: int = MAVLINK_BAUD,
        thrust_percent: float = DEFAULT_THRUST_PERCENT,
        autopilot: str = AUTOPILOT,
    ) -> None:
        if not 1 <= int(THROTTLE_RC_CHANNEL) <= 8:
            raise ValueError("THROTTLE_RC_CHANNEL harus 1..8")
        self.connection = str(connection)
        self.baud = int(baud)
        self._autopilot_setting = str(autopilot).lower()

        # Lock melindungi data yang diakses bersama oleh thread GUI dan thread kontrol.
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        # Antrean permintaan agar aksi ARM/DISARM diproses oleh thread MAVLink.
        self._requests: "queue.Queue[str]" = queue.Queue()
        self._messages: deque[str] = deque(maxlen=100)
        self._thread: threading.Thread | None = None
        self._master = None
        self._mavutil = None
        # Telemetri memakai koneksi MAVLink yang sama dengan kontrol thruster.
        # Jangan membuka COM Pixhawk yang sama dua kali dari dua objek berbeda.
        self._telemetry = MAVLinkTelemetry()
        self._disarm_on_exit = True

        # Perintah terkini dari aplikasi dan waktu terakhir perintah diterima.
        # Waktu ini dipakai watchdog untuk mengembalikan throttle ke netral.
        self._command = NEUTRAL
        self._command_time = float("-inf")
        self._thrust_percent = float(thrust_percent)

        # Variabel status yang dapat dibaca GUI melalui method status().
        self._connected = False
        self._port = ""
        self._autopilot = ""          # "px4" / "ardupilot"
        # PX4 Rover: arah maju bisa memakai MANUAL_CONTROL.z atau .x.
        # Nilai akan dibaca dari parameter RO_STICK_MAP saat tersambung.
        self._ro_stick_map: int | None = None
        self._stick_map_request_time = 0.0
        self._armed = False
        self._mode = "-"
        self._vehicle_type: int | None = None
        self._last_heartbeat = float("-inf")
        self._throttle = 0.0
        self._pwm = PWM_NEUTRAL
        self._signal = "-"
        self._output = NEUTRAL
        self._watchdog_active = False
        self._error = ""

        # Jeda pindah arah
        self._last_dir = NEUTRAL
        self._last_dir_time = float("-inf")

    # ------------------------------------------------------------------ API PUBLIK
    # Method-method ini dipanggil oleh GUI atau pengendali keputusan.
    def start(self) -> None:
        # Mulai thread kontrol jika belum berjalan.
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="ThrusterController", daemon=True)
        self._thread.start()

    def stop(self, disarm: bool = True, timeout: float = 3.0) -> None:
        # Minta thread berhenti dengan aman. Sebelum koneksi ditutup, output dibuat netral.
        """Netral, (opsional) disarm, tutup koneksi."""
        with self._lock:
            self._command = NEUTRAL
            self._command_time = time.monotonic()
        self._disarm_on_exit = disarm
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def set_command(self, command: str) -> None:
        # Diperbarui berkala oleh aplikasi. Jika pemanggilan berhenti, watchdog aktif.
        """Panggil terus (mis. 10x/detik). Jika berhenti dipanggil -> watchdog netral."""
        if command not in (FORWARD, REVERSE, NEUTRAL):
            command = NEUTRAL
        with self._lock:
            self._command = command
            self._command_time = time.monotonic()

    def set_thrust_percent(self, percent: float) -> None:
        with self._lock:
            self._thrust_percent = max(0.0, min(100.0, float(percent)))

    def arm(self) -> None:
        # Masukkan permintaan ARM ke antrean; thread kontrol yang mengirim MAVLink.
        """Ubah mode ke MANUAL lalu ARM."""
        self._requests.put("arm")

    def disarm(self) -> None:
        self._requests.put("disarm")

    def emergency_stop(self) -> None:
        # Hentikan dorongan segera, lalu minta PX4/ArduPilot melakukan disarm.
        """Netral seketika + force disarm."""
        with self._lock:
            self._command = NEUTRAL
            self._command_time = time.monotonic()
        self._requests.put("estop")

    def status(self) -> dict[str, Any]:
        # Salin status internal untuk ditampilkan pada dashboard GUI.
        now = time.monotonic()
        with self._lock:
            result = {
                "connected": self._connected,
                "port": self._port,
                "autopilot": self._autopilot or "-",
                "ro_stick_map": self._ro_stick_map,
                "armed": self._armed,
                "mode": self._mode,
                "heartbeat_age": now - self._last_heartbeat,
                "throttle": self._throttle,
                "pwm": self._pwm,          # ArduPilot: PWM asli; PX4: perkiraan
                "signal": self._signal,    # teks sinyal yang dikirim
                "output": self._output,
                "requested": self._command,
                "watchdog": self._watchdog_active,
                "thrust_percent": self._thrust_percent,
                "error": self._error,
            }
        result["telemetry"] = self._telemetry.snapshot()
        return result

    def pop_messages(self) -> list[str]:
        out: list[str] = []
        while self._messages:
            out.append(self._messages.popleft())
        return out

    # ------------------------------------------------------------ METHOD INTERNAL
    # Method di bawah hanya dipanggil oleh thread kontrol atau method internal lain.
    def _log(self, text: str) -> None:
        self._messages.append(f"{time.strftime('%H:%M:%S')}  {text}")

    def _set_error(self, text: str) -> None:
        with self._lock:
            self._error = text
        if text:
            self._log(text)

    def _run(self) -> None:
        # Loop utama: sambungkan Pixhawk, baca pesan masuk, proses permintaan,
        # hitung throttle, lalu kirim setpoint sesuai CONTROL_RATE_HZ.
        period = 1.0 / max(1.0, float(CONTROL_RATE_HZ))
        last_send = 0.0
        last_gcs_heartbeat = 0.0
        while not self._stop_event.is_set():
            if self._master is None:
                if not self._try_connect():
                    self._stop_event.wait(2.0)
                continue
            try:
                self._read_messages()
                self._process_requests()
                now = time.monotonic()
                throttle = self._compute_output(now)
                if now - last_send >= period:
                    self._send_throttle(throttle)
                    last_send = now
                if now - last_gcs_heartbeat >= 1.0:
                    self._send_gcs_heartbeat()
                    last_gcs_heartbeat = now
                with self._lock:
                    self._connected = (now - self._last_heartbeat) <= HEARTBEAT_TIMEOUT_S
            except Exception as exc:  # port dicabut, dll.
                self._set_error(f"Link Pixhawk error: {exc}. Mencoba sambung ulang...")
                self._close_master()
            time.sleep(0.01)
        self._shutdown()

    # ---- MENGHUBUNGKAN PIXHAWK
    def _import_mavutil(self):
        if self._mavutil is None:
            from pymavlink import mavutil  # lazy import

            self._mavutil = mavutil
        return self._mavutil

    def _candidate_devices(self) -> list[str]:
        # Jika config.py berisi "auto", cari port serial yang tampak seperti Pixhawk.
        # Jika berisi COMx atau alamat serial lain, gunakan alamat itu saja.
        if self.connection.lower() != "auto":
            return [self.connection]
        try:
            from serial.tools import list_ports
        except ImportError as exc:
            raise RuntimeError("pyserial belum terinstal: pip install pyserial") from exc

        found: list[str] = []
        others: list[str] = []
        for port in list_ports.comports():
            text = " ".join(
                str(x) for x in (port.description, port.manufacturer, port.product, port.hwid) if x
            ).lower()
            if (port.vid in _PIXHAWK_USB_VIDS) or any(k in text for k in _PIXHAWK_KEYWORDS):
                found.append(port.device)
            else:
                others.append(f"{port.device} ({port.description})")
        if not found:
            raise RuntimeError(
                "Pixhawk tidak ditemukan otomatis. Port yang ada: "
                + (", ".join(others) or "tidak ada")
                + ". Isi MAVLINK_CONNECTION di config.py (mis. 'COM5' atau '/dev/ttyACM0')."
            )
        return sorted(found, key=lambda d: (len(d), d))

    def _resolve_autopilot(self, hb) -> str:
        # Identifikasi firmware dari field autopilot pada pesan HEARTBEAT.
        if self._autopilot_setting in ("px4", "ardupilot"):
            return self._autopilot_setting
        if int(hb.autopilot) == _MAV_AUTOPILOT_PX4:
            return "px4"
        return "ardupilot"

    def _try_connect(self) -> bool:
        # Buka koneksi dan tunggu HEARTBEAT. HEARTBEAT memastikan perangkat MAVLink
        # benar-benar merespons, bukan sekadar port COM yang berhasil dibuka.
        try:
            mavutil = self._import_mavutil()
        except ImportError:
            self._set_error("pymavlink belum terinstal: pip install pymavlink pyserial")
            self._stop_event.wait(3.0)
            return False
        try:
            devices = self._candidate_devices()
        except Exception as exc:
            self._set_error(str(exc))
            return False

        for device in devices:
            if self._stop_event.is_set():
                return False
            master = None
            try:
                self._log(f"Menghubungkan ke Pixhawk: {device} ...")
                master = mavutil.mavlink_connection(
                    device,
                    baud=self.baud,
                    source_system=MAVLINK_SOURCE_SYSTEM,
                    source_component=MAVLINK_SOURCE_COMPONENT,
                )
                hb = self._wait_autopilot_heartbeat(master, timeout=5.0)
                if hb is None:
                    self._log(f"Tidak ada heartbeat dari {device}")
                    master.close()
                    continue
                master.target_system = hb.get_srcSystem()
                master.target_component = hb.get_srcComponent()
                self._master = master
                autopilot = self._resolve_autopilot(hb)
                with self._lock:
                    self._port = device
                    self._autopilot = autopilot
                    self._connected = True
                    self._vehicle_type = int(hb.type)
                    self._last_heartbeat = time.monotonic()
                    self._armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self._mode = mavutil.mode_string_v10(hb)
                self._telemetry.reset()
                self._request_telemetry_streams()
                self._ro_stick_map = None
                self._stick_map_request_time = time.monotonic()
                if autopilot == "px4":
                    self._request_rover_stick_map()
                self._set_error("")
                self._log(
                    f"Terhubung {device} · {autopilot.upper()} · sysid {master.target_system} · mode {self._mode}"
                )
                if int(hb.type) not in (
                    mavutil.mavlink.MAV_TYPE_SURFACE_BOAT,
                    mavutil.mavlink.MAV_TYPE_GROUND_ROVER,
                ):
                    self._log("PERINGATAN: kendaraan bukan Rover/Boat. Periksa Airframe di QGC.")
                return True
            except Exception as exc:
                self._log(f"Gagal buka {device}: {exc}")
                if master is not None:
                    try:
                        master.close()
                    except Exception:
                        pass
        self._set_error("Pixhawk belum terhubung. Tutup QGC/Mission Planner, cek kabel USB / port di config.py.")
        return False

    def _wait_autopilot_heartbeat(self, master, timeout: float):
        # Kirim heartbeat bertipe GCS, lalu tunggu heartbeat dari autopilot.
        mavutil = self._mavutil
        deadline = time.monotonic() + timeout
        try:
            master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
            )
        except Exception:
            pass
        while time.monotonic() < deadline and not self._stop_event.is_set():
            msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                continue
            if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                continue
            return msg
        return None

    def _close_master(self) -> None:
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
        self._master = None
        self._telemetry.reset()
        self._ro_stick_map = None
        self._stick_map_request_time = 0.0
        with self._lock:
            self._connected = False
            self._armed = False

    def _request_telemetry_streams(self) -> None:
        # Minta autopilot mengirim data GPS, attitude, dan baterai dengan frekuensi tertentu.
        """Ask the autopilot for GPS, battery and attitude updates (best effort)."""
        if self._master is None:
            return
        # MAV_CMD_SET_MESSAGE_INTERVAL = 511; interval is in microseconds.
        message_rates_hz = {
            24: 2,    # GPS_RAW_INT
            30: 10,   # ATTITUDE
            33: 5,    # GLOBAL_POSITION_INT
            1: 2,     # SYS_STATUS
            147: 2,   # BATTERY_STATUS
        }
        for message_id, rate_hz in message_rates_hz.items():
            try:
                self._master.mav.command_long_send(
                    self._master.target_system,
                    self._master.target_component,
                    511,
                    0,
                    message_id,
                    int(1_000_000 / rate_hz),
                    0, 0, 0, 0, 0,
                )
            except Exception as exc:
                self._log(f"Tidak dapat meminta stream MAVLink {message_id}: {exc}")

    def _request_rover_stick_map(self) -> None:
        # Minta parameter pemetaan joystick PX4 Rover agar sumbu kontrol tidak ditebak.
        """Baca RO_STICK_MAP agar sumbu maju-mundur sesuai konfigurasi PX4 Rover."""
        if self._master is None:
            return
        try:
            self._master.mav.param_request_read_send(
                self._master.target_system,
                self._master.target_component,
                b"RO_STICK_MAP",
                -1,
            )
            self._log("Meminta parameter PX4 RO_STICK_MAP...")
        except Exception as exc:
            self._log(f"Tidak dapat meminta RO_STICK_MAP: {exc}; akan memakai default PX4 (3)")

    def _active_px4_stick_map(self) -> int:
        # Kembalikan pemetaan yang sudah terbaca. Selama menunggu jawaban, nilai 0
        # menandakan bahwa pengiriman tenaga non-netral belum boleh dilakukan.
        """Gunakan parameter yang dibaca; fallback ke default PX4 Rover (3) setelah 2 detik."""
        if self._ro_stick_map in (1, 2, 3, 4):
            return int(self._ro_stick_map)
        if self._stick_map_request_time and time.monotonic() - self._stick_map_request_time >= 2.0:
            self._ro_stick_map = 3
            self._log("RO_STICK_MAP tidak diterima; memakai default PX4 Rover = 3 (maju melalui sumbu z)")
            return 3
        # Selama menunggu jawaban parameter, jangan kirim tenaga non-netral pada sumbu yang belum pasti.
        return 0

    # ---- MEMBACA PESAN DARI PIXHAWK
    def _read_messages(self) -> None:
        # Ambil pesan MAVLink yang tersedia tanpa menahan loop kontrol terlalu lama.
        # HEARTBEAT memperbarui status koneksi/mode/ARM; PARAM_VALUE menyimpan parameter;
        # STATUSTEXT dan COMMAND_ACK membantu diagnosis pesan yang ditolak.
        mavutil = self._mavutil
        master = self._master
        for _ in range(200):
            msg = master.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "BAD_DATA" or msg.get_srcSystem() != master.target_system:
                continue
            # Semua telemetri dibaca dari koneksi yang sama dengan kontrol thruster.
            self._telemetry.update(msg)
            if mtype == "HEARTBEAT":
                if msg.get_srcComponent() != master.target_component:
                    continue
                with self._lock:
                    self._last_heartbeat = time.monotonic()
                    was_armed = self._armed
                    self._armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    mode = mavutil.mode_string_v10(msg)
                    mode_changed = mode != self._mode
                    self._mode = mode
                if was_armed != self._armed:
                    self._log("ARMED" if self._armed else "DISARMED")
                if mode_changed:
                    self._log(f"Mode: {mode}")
            elif mtype == "PARAM_VALUE":
                raw_id = getattr(msg, "param_id", b"")
                if isinstance(raw_id, bytes):
                    param_id = raw_id.decode("ascii", errors="ignore").rstrip("\x00")
                else:
                    param_id = str(raw_id).rstrip("\x00")
                if param_id == "RO_STICK_MAP":
                    value = int(round(float(msg.param_value)))
                    if value in (1, 2, 3, 4):
                        self._ro_stick_map = value
                        self._log(
                            f"PX4 RO_STICK_MAP={value}: perintah maju-mundur memakai "
                            + ("MANUAL_CONTROL.x (pitch)" if value in (2, 4) else "MANUAL_CONTROL.z (throttle)")
                        )
                    else:
                        self._log(f"Nilai RO_STICK_MAP tidak dikenal ({msg.param_value}); memakai default PX4 = 3")
            elif mtype == "STATUSTEXT":
                self._log(f"Pixhawk: {msg.text}")
            elif mtype == "COMMAND_ACK":
                ok = msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
                if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    self._log(
                        "Perintah ARM/DISARM diterima" if ok
                        else f"ARM/DISARM DITOLAK (result={msg.result}). Lihat pesan Pixhawk di atas."
                    )
                elif msg.command == _MAV_CMD_DO_SET_MODE:
                    self._log("Ganti mode diterima" if ok else f"Ganti mode DITOLAK (result={msg.result})")

    # ---- MEMPROSES PERMINTAAN ARM / DISARM / BERHENTI DARURAT
    def _process_requests(self) -> None:
        while True:
            try:
                req = self._requests.get_nowait()
            except queue.Empty:
                return
            if req == "arm":
                self._send_set_mode(VEHICLE_MODE)
                self._send_arm(True)
            elif req == "disarm":
                self._send_throttle(0.0)
                self._send_arm(False)
            elif req == "estop":
                self._send_throttle(0.0)
                self._send_arm(False, force=True)
                self._log("EMERGENCY STOP: netral + force disarm")

    def _send_set_mode(self, mode_name: str) -> None:
        # Format penggantian mode berbeda antara PX4 dan ArduPilot, sehingga jalurnya dipisah.
        mavutil = self._mavutil
        name = mode_name.upper()
        if self._autopilot == "px4":
            main_mode = _PX4_MAIN_MODES.get(name)
            if main_mode is None:
                self._set_error(f"Mode PX4 {mode_name} tidak dikenal")
                return
            self._master.mav.command_long_send(
                self._master.target_system,
                self._master.target_component,
                _MAV_CMD_DO_SET_MODE,
                0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                main_mode,
                0, 0, 0, 0, 0,
            )
        else:
            mapping = None
            if self._vehicle_type is not None:
                try:
                    mapping = mavutil.mode_mapping_byname(self._vehicle_type)
                except Exception:
                    mapping = None
            mode_id = (mapping or _ROVER_MODES).get(name)
            if mode_id is None:
                self._set_error(f"Mode {mode_name} tidak dikenal")
                return
            self._master.mav.set_mode_send(
                self._master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                int(mode_id),
            )
        self._log(f"Minta mode {name}")

    def _send_arm(self, arm: bool, force: bool = False) -> None:
        # MAV_CMD_COMPONENT_ARM_DISARM: parameter pertama 1 untuk ARM, 0 untuk DISARM.
        mavutil = self._mavutil
        self._master.mav.command_long_send(
            self._master.target_system,
            self._master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1 if arm else 0,
            _FORCE_DISARM_MAGIC if force else 0,
            0, 0, 0, 0, 0,
        )
        self._log("Minta ARM" if arm else ("Minta FORCE DISARM" if force else "Minta DISARM"))

    # ---- MENGHITUNG DAN MENGIRIM OUTPUT THRUSTER
    def _compute_output(self, now: float) -> float:
        # Tentukan perintah efektif. Watchdog dan jeda pergantian arah selalu
        # dapat mengubah MAJU/MUNDUR menjadi NETRAL demi keselamatan.
        with self._lock:
            command = self._command
            command_time = self._command_time
            percent = self._thrust_percent

        watchdog = now - command_time > COMMAND_TIMEOUT_S
        if watchdog:
            command = NEUTRAL

        effective = NEUTRAL
        if command in MOVING:
            opposite_recent = (
                self._last_dir in MOVING
                and command != self._last_dir
                and now - self._last_dir_time < DIRECTION_CHANGE_PAUSE_S
            )
            if not opposite_recent:
                effective = command
                self._last_dir = command
                self._last_dir_time = now

        throttle = throttle_for(effective, percent)
        with self._lock:
            if watchdog and not self._watchdog_active and self._output != NEUTRAL:
                self._log("Watchdog: tidak ada perintah baru -> NETRAL")
            self._watchdog_active = watchdog
            self._output = effective
            self._throttle = throttle
            self._pwm = pwm_from_throttle(throttle)
            if self._autopilot == "px4":
                stick_map = self._ro_stick_map if self._ro_stick_map in (1, 2, 3, 4) else None
                if stick_map in (2, 4):
                    x, _, z, _ = px4_manual_control_axes(throttle, stick_map)
                    self._signal = f"MANUAL_CONTROL x={x} z={z} (RO_STICK_MAP={stick_map})"
                elif stick_map in (1, 3):
                    x, _, z, _ = px4_manual_control_axes(throttle, stick_map)
                    self._signal = f"MANUAL_CONTROL x={x} z={z} (RO_STICK_MAP={stick_map})"
                else:
                    self._signal = "Menunggu parameter RO_STICK_MAP PX4"
            else:
                self._signal = f"PWM {self._pwm}"
        return throttle

    def _send_throttle(self, throttle: float) -> None:
        # Kirim kontrol ke firmware yang terdeteksi:
        # - PX4: MANUAL_CONTROL dengan sumbu sesuai RO_STICK_MAP.
        # - ArduPilot: RC_CHANNELS_OVERRIDE pada channel throttle yang dikonfigurasi.
        if self._autopilot == "px4":
            # PX4 Rover dapat memakai sumbu z (RO_STICK_MAP 1/3) atau x (2/4).
            stick_map = self._active_px4_stick_map()
            if stick_map == 0:
                # Aman: tetap kirim netral sampai pemetaan input berhasil dibaca.
                x, y, z, r = 0, 0, 500, 0
            else:
                x, y, z, r = px4_manual_control_axes(throttle, stick_map)
            # Argumen MANUAL_CONTROL: target system, x, y, z, r, buttons.
            # Nilai netral sumbu x adalah 0 dan netral sumbu z adalah 500.
            self._master.mav.manual_control_send(
                self._master.target_system, x, y, z, r, 0
            )
        else:
            # 0 = lepas channel ke remote RC asli (hanya throttle yang diambil alih).
            channels = [0] * 8
            channels[int(THROTTLE_RC_CHANNEL) - 1] = pwm_from_throttle(throttle)
            # Kirim delapan channel override; channel yang tidak digunakan bernilai 0
            # agar autopilot tidak mengambil alih channel lain dari RC fisik.
            self._master.mav.rc_channels_override_send(
                self._master.target_system, self._master.target_component, *channels
            )

    def _release_override(self) -> None:
        if self._autopilot == "px4":
            return  # PX4: cukup berhenti mengirim MANUAL_CONTROL
        self._master.mav.rc_channels_override_send(
            self._master.target_system, self._master.target_component, *([0] * 8)
        )

    def _send_gcs_heartbeat(self) -> None:
        mavutil = self._mavutil
        self._master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
        )

    def _shutdown(self) -> None:
        # Prosedur penutupan: kirim netral beberapa kali, (opsional) DISARM,
        # lepaskan override, kemudian tutup koneksi serial/UDP.
        if self._master is None:
            return
        try:
            for _ in range(5):
                self._send_throttle(0.0)
                time.sleep(0.05)
            if self._disarm_on_exit:
                self._send_arm(False)
                for _ in range(4):
                    self._send_throttle(0.0)
                    time.sleep(0.05)
            self._release_override()
        except Exception:
            pass
        with self._lock:
            self._throttle = 0.0
            self._pwm = PWM_NEUTRAL
            self._output = NEUTRAL
        self._close_master()
        self._log("Koneksi Pixhawk ditutup")
