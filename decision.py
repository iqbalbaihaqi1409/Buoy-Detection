"""Aturan keputusan thruster dari satu kamera.

Aturan:
    - Buoy HIJAU saja terlihat           -> MAJU
    - Buoy MERAH saja terlihat           -> MUNDUR
    - Tidak ada buoy                     -> NETRAL
    - Merah DAN hijau terlihat bersamaan -> NETRAL
    - Kamera putus / data basi           -> NETRAL

Modul ini murni Python (tanpa Qt / MAVLink) sehingga mudah diuji.
"""
from __future__ import annotations

from dataclasses import dataclass, field

FORWARD = "forward"
REVERSE = "reverse"
NEUTRAL = "neutral"
MOVING = (FORWARD, REVERSE)

COMMAND_LABELS = {
    FORWARD: "MAJU",
    REVERSE: "MUNDUR",
    NEUTRAL: "NETRAL",
}


@dataclass
class ThrustDecision:
    """Mengubah hasil deteksi satu kamera menjadi perintah thruster stabil."""

    confirm_time_s: float = 0.3
    lost_hold_s: float = 0.3
    stale_timeout_s: float = 1.0

    _red: int = field(default=0, init=False)
    _green: int = field(default=0, init=False)
    _timestamp: float = field(default=float("-inf"), init=False)
    _active: str = field(default=NEUTRAL, init=False)
    _candidate: str = field(default=NEUTRAL, init=False)
    _candidate_since: float = field(default=0.0, init=False)
    _last_support: float = field(default=float("-inf"), init=False)
    reason: str = field(default="Belum ada data kamera", init=False)

    def update(self, red: int, green: int, now: float) -> None:
        """Simpan hasil deteksi terbaru dari kamera utama."""
        self._red = max(0, int(red))
        self._green = max(0, int(green))
        self._timestamp = float(now)

    def forget(self) -> None:
        """Hapus data kamera, misalnya ketika worker dihentikan."""
        self._red = 0
        self._green = 0
        self._timestamp = float("-inf")

    def reset(self) -> None:
        self.forget()
        self._active = NEUTRAL
        self._candidate = NEUTRAL
        self._candidate_since = 0.0
        self._last_support = float("-inf")
        self.reason = "Reset"

    def totals(self, now: float) -> tuple[int, int, bool]:
        """Kembalikan jumlah buoy dan status kesegaran data kamera."""
        fresh = now - self._timestamp <= self.stale_timeout_s
        if not fresh:
            return 0, 0, False
        return self._red, self._green, True

    def _raw_command(self, now: float) -> tuple[str, str]:
        red, green, fresh = self.totals(now)
        if not fresh:
            return NEUTRAL, "no_camera"
        if green > 0 and red > 0:
            return NEUTRAL, "both"
        if green > 0:
            return FORWARD, "green"
        if red > 0:
            return REVERSE, "red"
        return NEUTRAL, "none"

    def compute(self, now: float) -> str:
        """Hitung perintah thruster (FORWARD / REVERSE / NEUTRAL)."""
        raw, why = self._raw_command(now)

        if raw != self._candidate:
            self._candidate = raw
            self._candidate_since = now

        if raw in MOVING:
            if raw == self._active:
                self._last_support = now
                self.reason = self._reason_text(why)
            else:
                if self._active in MOVING:
                    # Arah berlawanan muncul -> berhenti dulu, baru konfirmasi.
                    self._active = NEUTRAL
                if now - self._candidate_since >= self.confirm_time_s:
                    self._active = raw
                    self._last_support = now
                    self.reason = self._reason_text(why)
                else:
                    self.reason = f"Konfirmasi {COMMAND_LABELS[raw]}..."
        else:
            if why in ("both", "no_camera"):
                # Kondisi tidak aman -> netral seketika.
                self._active = NEUTRAL
                self.reason = self._reason_text(why)
            elif self._active in MOVING and now - self._last_support <= self.lost_hold_s:
                self.reason = "Buoy hilang sesaat, tahan aksi"
            else:
                self._active = NEUTRAL
                self.reason = self._reason_text(why)

        return self._active

    @staticmethod
    def _reason_text(why: str) -> str:
        return {
            "green": "Buoy HIJAU terdeteksi",
            "red": "Buoy MERAH terdeteksi",
            "both": "Merah & hijau terlihat -> netral",
            "none": "Tidak ada buoy",
            "no_camera": "Tidak ada data kamera",
        }.get(why, why)

    @property
    def active(self) -> str:
        return self._active
