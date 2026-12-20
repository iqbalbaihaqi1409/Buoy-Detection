"""Thread-safe MAVLink telemetry parser.

This module deliberately does not open a second serial/UDP connection. The
ThrusterController already owns the Pixhawk connection; it forwards received
MAVLink messages here so telemetry and thruster control share one link safely.
"""
from __future__ import annotations

import math
import threading
import time
from typing import Any


class MAVLinkTelemetry:
    """Decode GPS, battery and attitude messages into a UI-friendly snapshot."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self._lat: float | None = None
            self._lon: float | None = None
            self._gps_fix_type: int | None = None
            self._satellites: int | None = None
            self._gps_time: float | None = None

            self._battery_percent: int | None = None
            self._battery_voltage_v: float | None = None
            self._battery_current_a: float | None = None
            self._battery_fault_mask: int | None = None
            self._battery_time: float | None = None

            self._roll_deg: float | None = None
            self._pitch_deg: float | None = None
            self._yaw_deg: float | None = None
            self._attitude_time: float | None = None
            self._last_update: float | None = None

    @staticmethod
    def _number(value: Any) -> float | None:
        try:
            result = float(value)
        except (TypeError, ValueError):
            return None
        return result if math.isfinite(result) else None

    def update(self, message: Any, received_at: float | None = None) -> None:
        """Consume one pymavlink message. Safe to call from the link thread."""
        now = time.monotonic() if received_at is None else float(received_at)
        try:
            message_type = message.get_type()
        except Exception:
            return

        with self._lock:
            changed = False

            if message_type == "GPS_RAW_INT":
                lat = self._number(getattr(message, "lat", None))
                lon = self._number(getattr(message, "lon", None))
                if lat is not None and lon is not None:
                    self._lat, self._lon = lat / 1e7, lon / 1e7
                    self._gps_time = now
                    changed = True
                fix = getattr(message, "fix_type", None)
                sats = getattr(message, "satellites_visible", None)
                if fix is not None:
                    self._gps_fix_type = int(fix)
                    changed = True
                if sats is not None and int(sats) >= 0:
                    self._satellites = int(sats)
                    changed = True

            elif message_type == "GLOBAL_POSITION_INT":
                lat = self._number(getattr(message, "lat", None))
                lon = self._number(getattr(message, "lon", None))
                if lat is not None and lon is not None:
                    self._lat, self._lon = lat / 1e7, lon / 1e7
                    self._gps_time = now
                    changed = True

            elif message_type == "SYS_STATUS":
                remaining = getattr(message, "battery_remaining", None)
                if remaining is not None and 0 <= int(remaining) <= 100:
                    self._battery_percent = int(remaining)
                    changed = True
                voltage = self._number(getattr(message, "voltage_battery", None))
                if voltage is not None and 0 < voltage < 65535:
                    self._battery_voltage_v = voltage / 1000.0
                    changed = True
                current = self._number(getattr(message, "current_battery", None))
                if current is not None and current >= 0:
                    # MAVLink SYS_STATUS current_battery is centi-amperes.
                    self._battery_current_a = current / 100.0
                    changed = True
                if changed:
                    self._battery_time = now

            elif message_type == "BATTERY_STATUS":
                remaining = getattr(message, "battery_remaining", None)
                if remaining is not None and 0 <= int(remaining) <= 100:
                    self._battery_percent = int(remaining)
                voltages = getattr(message, "voltages", None)
                if voltages is not None:
                    valid_mv = [int(v) for v in voltages if v is not None and 0 < int(v) < 65535]
                    if valid_mv:
                        self._battery_voltage_v = sum(valid_mv) / 1000.0
                current = self._number(getattr(message, "current_battery", None))
                if current is not None and current >= 0:
                    # MAVLink BATTERY_STATUS current_battery is centi-amperes.
                    self._battery_current_a = current / 100.0
                fault_mask = getattr(message, "fault_bitmask", None)
                if fault_mask is not None:
                    self._battery_fault_mask = int(fault_mask)
                self._battery_time = now
                changed = True

            elif message_type == "ATTITUDE":
                roll = self._number(getattr(message, "roll", None))
                pitch = self._number(getattr(message, "pitch", None))
                yaw = self._number(getattr(message, "yaw", None))
                if roll is not None and pitch is not None and yaw is not None:
                    self._roll_deg = math.degrees(roll)
                    self._pitch_deg = math.degrees(pitch)
                    self._yaw_deg = math.degrees(yaw) % 360.0
                    self._attitude_time = now
                    changed = True

            if changed:
                self._last_update = now

    def snapshot(self) -> dict[str, Any]:
        """Return a detached snapshot; ages are measured using monotonic time."""
        now = time.monotonic()
        with self._lock:
            def age(timestamp: float | None) -> float | None:
                return None if timestamp is None else max(0.0, now - timestamp)

            gps_age = age(self._gps_time)
            fix_ok = self._gps_fix_type is None or self._gps_fix_type >= 2
            gps_valid = (
                self._lat is not None
                and self._lon is not None
                and -90.0 <= self._lat <= 90.0
                and -180.0 <= self._lon <= 180.0
                and not (abs(self._lat) < 1e-9 and abs(self._lon) < 1e-9)
                and fix_ok
                and gps_age is not None
                and gps_age <= 10.0
            )
            battery_age = age(self._battery_time)
            if self._battery_fault_mask is None:
                health = "UNKNOWN"
            elif self._battery_fault_mask != 0:
                health = "FAULT"
            else:
                health = "NORMAL"
            if battery_age is not None and battery_age > 10.0:
                health = "STALE"

            return {
                "gps": {
                    "lat": self._lat,
                    "lon": self._lon,
                    "valid": gps_valid,
                    "fix_type": self._gps_fix_type,
                    "satellites": self._satellites,
                    "age_s": age(self._gps_time),
                },
                "battery": {
                    "percent": self._battery_percent,
                    "voltage_v": self._battery_voltage_v,
                    "current_a": self._battery_current_a,
                    "health": health,
                    "fault_bitmask": self._battery_fault_mask,
                    "age_s": age(self._battery_time),
                },
                "attitude": {
                    "roll_deg": self._roll_deg,
                    "pitch_deg": self._pitch_deg,
                    "yaw_deg": self._yaw_deg,
                    "age_s": age(self._attitude_time),
                },
                "last_update_age_s": age(self._last_update),
            }
