"""PySide6 desktop interface: satu kamera + kontrol thruster Pixhawk."""
from __future__ import annotations

import time
from datetime import datetime

import cv2
from PySide6.QtCore import Qt, QSize, QTimer
from PySide6.QtGui import QCloseEvent, QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QProgressBar,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from camera_manager import CameraManager
from config import (
    AVAILABLE_IMAGE_SIZES,
    CAMERA_INDEX,
    CAMERA_STALE_S,
    CAPTURES_DIR,
    CONFIRM_TIME_S,
    DEFAULT_CONFIDENCE,
    DEFAULT_IMAGE_SIZE,
    DEFAULT_THRUST_PERCENT,
    LOST_HOLD_S,
    MAVLINK_CONNECTION,
    MAX_THRUST_PERCENT,
    MODEL_PATH,
)
from decision import COMMAND_LABELS, FORWARD, NEUTRAL, REVERSE, ThrustDecision
from thruster_controller import ThrusterController
from worker import DetectionWorker

try:
    from PySide6.QtWebEngineWidgets import QWebEngineView
except ImportError:  # GUI tetap bisa dibuka; requirements menyertakan PySide6 yang memiliki WebEngine.
    QWebEngineView = None

NOT_USED = -1

LEAFLET_HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"
 integrity="sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY=" crossorigin=""/>
<style>
html, body, #map { height:100%; width:100%; margin:0; background:#0a1928; }
.leaflet-container { background:#0a1928; font-family:Segoe UI, sans-serif; }
.leaflet-control-attribution { background:rgba(7,19,33,.82)!important; color:#b7c9d9!important; }
.leaflet-control-attribution a { color:#7bc9f1!important; }
.vehicle-pin { filter: drop-shadow(0 2px 5px rgba(0,0,0,.55)); }
</style>
</head>
<body>
<div id="map"></div>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"
 integrity="sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo=" crossorigin=""></script>
<script>
const map = L.map('map', {zoomControl:true}).setView([0, 0], 2);
L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
  maxZoom: 19, attribution: '&copy; OpenStreetMap contributors'
}).addTo(map);
let vehicleMarker = null;
let hasCentered = false;
window.updateVehiclePosition = function(lat, lon, fix, satellites) {
  const point = L.latLng(lat, lon);
  const popup = `ASV / Pixhawk<br>${lat.toFixed(6)}, ${lon.toFixed(6)}<br>Fix: ${fix ?? '—'} · Satelit: ${satellites ?? '—'}`;
  if (!vehicleMarker) {
    vehicleMarker = L.marker(point, {title:'ASV position'}).addTo(map);
    vehicleMarker.bindPopup(popup);
  } else {
    vehicleMarker.setLatLng(point);
    vehicleMarker.setPopupContent(popup);
  }
  if (!hasCentered) {
    map.setView(point, 16);
    hasCentered = true;
  } else if (map.getCenter().distanceTo(point) > 900) {
    map.panTo(point, {animate:true, duration:0.5});
  }
};
window.invalidateVehicleMap = function() { map.invalidateSize(); };
setTimeout(() => map.invalidateSize(), 400);
</script>
</body>
</html>"""

APP_STYLE = """
QWidget { background-color: #071321; color: #e8f0f8; font-family: 'Segoe UI'; font-size: 10pt; }
QFrame#header { background: #0b1d31; border: 1px solid #1b3855; border-radius: 14px; }
QFrame#panel { background: #0c1d2e; border: 1px solid #1a3550; border-radius: 14px; }
QFrame#videoPanel { background: #050d16; border: 1px solid #1b3a56; border-radius: 14px; }
QLabel#appTitle { color: #f4f8fc; font-size: 19pt; font-weight: 800; letter-spacing: 1px; }
QLabel#subtitle { color: #91a9c0; font-size: 9pt; }
QLabel#sectionTitle { color: #84a7c7; font-size: 9pt; font-weight: 700; letter-spacing: 1px; }
QLabel#videoTitle { color: #84a7c7; font-size: 9pt; font-weight: 800; letter-spacing: 1px; background: transparent; }
QLabel#fieldLabel { color: #a9bfd3; font-size: 9pt; font-weight: 600; }
QLabel#statusPill { background: #183a55; color: #80d7ff; border-radius: 9px; padding: 7px 13px; font-weight: 800; }
QLabel#statusPill[state='running'] { background: #123e34; color: #63e6ae; }
QLabel#statusPill[state='error'] { background: #4b2029; color: #ff8793; }
QLabel#videoPlaceholder { color: #6e879e; font-size: 13pt; font-weight: 700; background: transparent; }
QFrame#metricCard { background: #10263a; border: 1px solid #20415f; border-radius: 12px; padding: 4px; }
QLabel#metricLabel { color: #8ea8bf; font-size: 8pt; font-weight: 700; letter-spacing: 1px; }
QLabel#metricValue { color: #f1f7fc; font-size: 22pt; font-weight: 800; }
QLabel#redValue { color: #ff6675; font-size: 22pt; font-weight: 800; }
QLabel#greenValue { color: #5de3a1; font-size: 22pt; font-weight: 800; }
QLabel#commandValue { color: #c9d6e2; font-size: 22pt; font-weight: 900; }
QLabel#smallInfo { color: #8ea8bf; font-size: 8pt; }
QLabel#linkInfo { color: #c9d6e2; font-size: 9pt; background: #071625; border: 1px solid #1c3a54; border-radius: 8px; padding: 7px; }
QComboBox { background: #071625; border: 1px solid #294966; border-radius: 8px; padding: 7px; min-height: 18px; }
QComboBox:hover { border-color: #3d83b4; }
QComboBox QAbstractItemView { background: #10263a; selection-background-color: #1d5276; color: #e8f0f8; }
QPushButton { background: #153d5e; color: #f4f8fc; border: 1px solid #2b638d; border-radius: 9px; padding: 9px 10px; font-weight: 700; }
QPushButton:hover { background: #1b527b; }
QPushButton:disabled { color: #60758a; background: #162536; border-color: #243648; }
QPushButton#startButton { background: #137a5a; border-color: #23a77e; }
QPushButton#startButton:hover { background: #18936b; }
QPushButton#stopButton { background: #682d38; border-color: #9b4656; }
QPushButton#stopButton:hover { background: #833b49; }
QPushButton#captureButton { background: #25486a; border-color: #467eaa; }
QPushButton#autoButton:checked { background: #137a5a; border-color: #2fd39b; }
QPushButton#estopButton { background: #b3132b; border: 2px solid #ff5a6e; border-radius: 11px; padding: 14px; font-size: 13pt; font-weight: 900; }
QPushButton#estopButton:hover { background: #d0193a; }
QSlider::groove:horizontal { height: 6px; background: #1b354c; border-radius: 3px; }
QSlider::handle:horizontal { background: #49b6e8; width: 16px; margin: -5px 0; border-radius: 8px; }
QListWidget { background: #071625; border: 1px solid #1c3a54; border-radius: 8px; padding: 4px; color: #b8c9d8; font-size: 8pt; }
QListWidget::item { padding: 3px; border-bottom: 1px solid #162c40; }
QFrame#footer { background: #091a29; border: 1px solid #18344d; border-radius: 9px; }
QLabel#footerText { color: #7f9ab2; font-size: 8pt; }
QProgressBar { background: #071625; border: 1px solid #294966; border-radius: 5px; height: 10px; text-align: center; }
QProgressBar::chunk { background: #35bf91; border-radius: 4px; }
QLabel#telemetryValue { color: #f1f7fc; font-size: 18pt; font-weight: 800; }
QLabel#telemetrySmall { color: #93abc0; font-size: 8pt; }
QLabel#healthValue { color: #c9d6e2; font-size: 10pt; font-weight: 800; }
"""

COMMAND_COLORS = {FORWARD: "#5de3a1", REVERSE: "#ff6675", NEUTRAL: "#c9d6e2"}
COMMAND_ARROWS = {FORWARD: "▲", REVERSE: "▼", NEUTRAL: "■"}


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Buoy Detection System · Thruster Control")
        self.setMinimumSize(QSize(1280, 760))
        self.resize(1500, 900)
        self.setStyleSheet(APP_STYLE)

        # Hanya ada satu worker, satu frame preview, dan satu data kamera.
        self.worker: DetectionWorker | None = None
        self.last_image: QImage | None = None
        self.last_stats: dict | None = None
        self.active_camera_index = CAMERA_INDEX
        self.camera_error = ""
        self.closing = False
        self._leaflet_ready = False
        self._last_telemetry: dict | None = None
        self._last_map_position: tuple[float, float] | None = None

        self.decision = ThrustDecision(
            confirm_time_s=CONFIRM_TIME_S,
            lost_hold_s=LOST_HOLD_S,
            stale_timeout_s=CAMERA_STALE_S,
        )
        self.controller: ThrusterController | None = None
        self.last_decision = NEUTRAL

        self._build_interface()
        self._refresh_model_path_status()
        self.refresh_cameras()

        # Loop kontrol 10 Hz: hitung keputusan & kirim ke thruster.
        self.control_timer = QTimer(self)
        self.control_timer.timeout.connect(self._control_tick)
        self.control_timer.start(100)

        # ESC = EMERGENCY STOP (berfungsi di mana pun fokus keyboard berada).
        self.estop_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self.estop_shortcut.setContext(Qt.ShortcutContext.ApplicationShortcut)
        self.estop_shortcut.activated.connect(self.emergency_stop)

    # ================================================================ UI
    def _build_interface(self) -> None:
        root = QWidget()
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(16, 14, 16, 12)
        root_layout.setSpacing(10)

        header = QFrame(objectName="header")
        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(20, 11, 20, 11)
        title_box = QVBoxLayout()
        title_box.addWidget(QLabel("BUOY DETECTION SYSTEM", objectName="appTitle"))
        title_box.addWidget(
            QLabel(
                "YOLOv8 · 1 KAMERA · PIXHAWK THRUSTER CONTROL "
                "(HIJAU = MAJU, MERAH = MUNDUR)",
                objectName="subtitle",
            )
        )
        header_layout.addLayout(title_box)
        header_layout.addStretch(1)
        self.system_status = QLabel("READY", objectName="statusPill")
        self.system_status.setProperty("state", "ready")
        header_layout.addWidget(self.system_status, 0, Qt.AlignmentFlag.AlignVCenter)
        root_layout.addWidget(header)

        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self._build_sidebar())
        body.addLayout(self._build_center(), 1)
        body.addWidget(self._build_thruster_panel())
        root_layout.addLayout(body, 1)

        footer = QFrame(objectName="footer")
        footer_layout = QHBoxLayout(footer)
        footer_layout.setContentsMargins(12, 7, 12, 7)
        self.footer_camera = QLabel("CAMERA: DISCONNECTED", objectName="footerText")
        self.footer_model = QLabel("MODEL: CHECKING", objectName="footerText")
        self.footer_thruster = QLabel("PIXHAWK: DISCONNECTED", objectName="footerText")
        footer_layout.addWidget(self.footer_camera)
        footer_layout.addStretch(1)
        footer_layout.addWidget(self.footer_model)
        footer_layout.addStretch(1)
        footer_layout.addWidget(self.footer_thruster)
        root_layout.addWidget(footer)

        self.setCentralWidget(root)

    def _build_sidebar(self) -> QFrame:
        sidebar = QFrame(objectName="panel")
        sidebar.setFixedWidth(260)
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(14, 14, 14, 14)
        side.setSpacing(8)

        side.addWidget(QLabel("CAMERA CONTROL", objectName="sectionTitle"))
        side.addWidget(QLabel("Kamera utama", objectName="fieldLabel"))
        self.camera_combo = QComboBox()
        side.addWidget(self.camera_combo)
        self.refresh_button = QPushButton("↻  Refresh Camera")
        self.refresh_button.clicked.connect(self.refresh_cameras)
        side.addWidget(self.refresh_button)
        self.camera_info = QLabel("Camera: not selected", objectName="smallInfo")
        self.camera_info.setWordWrap(True)
        side.addWidget(self.camera_info)

        self._add_separator(side)
        side.addWidget(QLabel("DETECTION SETTINGS", objectName="sectionTitle"))
        conf_row = QHBoxLayout()
        conf_row.addWidget(QLabel("Confidence threshold", objectName="fieldLabel"))
        conf_row.addStretch(1)
        self.confidence_value = QLabel(f"{int(DEFAULT_CONFIDENCE * 100)}%")
        self.confidence_value.setStyleSheet("color: #5cc8f2; font-weight: 800;")
        conf_row.addWidget(self.confidence_value)
        side.addLayout(conf_row)
        self.confidence_slider = QSlider(Qt.Orientation.Horizontal)
        self.confidence_slider.setRange(10, 95)
        self.confidence_slider.setValue(int(DEFAULT_CONFIDENCE * 100))
        self.confidence_slider.valueChanged.connect(self._on_confidence_changed)
        side.addWidget(self.confidence_slider)
        side.addWidget(QLabel("Model input size", objectName="fieldLabel"))
        self.image_size_combo = QComboBox()
        for size in AVAILABLE_IMAGE_SIZES:
            self.image_size_combo.addItem(f"{size} × {size}", size)
        default_index = self.image_size_combo.findData(DEFAULT_IMAGE_SIZE)
        self.image_size_combo.setCurrentIndex(max(0, default_index))
        self.image_size_combo.currentIndexChanged.connect(self._on_settings_changed)
        side.addWidget(self.image_size_combo)

        self._add_separator(side)
        side.addWidget(QLabel("MODEL INFORMATION", objectName="sectionTitle"))
        self.model_status_label = QLabel("MODEL: NOT LOADED", objectName="smallInfo")
        self.model_status_label.setWordWrap(True)
        side.addWidget(self.model_status_label)
        self.model_path_label = QLabel(f"Weights: {MODEL_PATH.name}", objectName="smallInfo")
        self.model_path_label.setWordWrap(True)
        side.addWidget(self.model_path_label)
        self.device_label = QLabel("Device: -", objectName="smallInfo")
        self.device_label.setWordWrap(True)
        side.addWidget(self.device_label)

        self._add_separator(side)
        side.addWidget(QLabel("SYSTEM ACTIONS", objectName="sectionTitle"))
        self.start_button = QPushButton("▶  Start Detection", objectName="startButton")
        self.start_button.clicked.connect(self.start_detection)
        side.addWidget(self.start_button)
        self.stop_button = QPushButton("■  Stop Detection", objectName="stopButton")
        self.stop_button.clicked.connect(self.stop_detection)
        self.stop_button.setEnabled(False)
        side.addWidget(self.stop_button)
        self.capture_button = QPushButton("◎  Capture Image", objectName="captureButton")
        self.capture_button.clicked.connect(self.capture_image)
        self.capture_button.setEnabled(False)
        side.addWidget(self.capture_button)
        side.addStretch(1)
        side.addWidget(QLabel("LOCAL INFERENCE · YOLO / OPENCV", objectName="smallInfo"))
        return sidebar

    def _build_center(self) -> QVBoxLayout:
        center = QVBoxLayout()
        center.setSpacing(9)

        # Media row: video remains the primary view; GPS map occupies a compact side panel.
        media_row = QHBoxLayout()
        media_row.setSpacing(9)

        video_panel = QFrame(objectName="videoPanel")
        video_layout = QVBoxLayout(video_panel)
        video_layout.setContentsMargins(8, 6, 8, 8)
        video_layout.setSpacing(5)
        self.video_title = QLabel("KAMERA 1 · OFF", objectName="videoTitle")
        video_layout.addWidget(self.video_title)
        self.video_label = QLabel("NO CAMERA")
        self.video_label.setObjectName("videoPlaceholder")
        self.video_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.video_label.setMinimumSize(390, 300)
        self.video_label.setStyleSheet("background: #050d16; border-radius: 9px;")
        video_layout.addWidget(self.video_label, 1)
        media_row.addWidget(video_panel, 2)

        map_panel = QFrame(objectName="panel")
        map_layout = QVBoxLayout(map_panel)
        map_layout.setContentsMargins(9, 7, 9, 9)
        map_layout.setSpacing(5)
        map_header = QHBoxLayout()
        map_header.addWidget(QLabel("GPS POSITION · LEAFLET", objectName="videoTitle"))
        map_header.addStretch(1)
        self.gps_state_label = QLabel("NO GPS", objectName="statusPill")
        map_header.addWidget(self.gps_state_label)
        map_layout.addLayout(map_header)
        if QWebEngineView is not None:
            self.map_view = QWebEngineView()
            self.map_view.setMinimumSize(230, 300)
            self.map_view.loadFinished.connect(self._on_map_loaded)
            self.map_view.setHtml(LEAFLET_HTML)
            map_layout.addWidget(self.map_view, 1)
        else:
            self.map_view = None
            fallback = QLabel(
                "Leaflet map membutuhkan Qt WebEngine.\n\n"
                "Pastikan PySide6 terpasang lengkap, lalu instal ulang requirements.txt.",
                objectName="smallInfo",
            )
            fallback.setAlignment(Qt.AlignmentFlag.AlignCenter)
            fallback.setWordWrap(True)
            fallback.setMinimumSize(230, 300)
            map_layout.addWidget(fallback, 1)
        self.gps_info_label = QLabel("Menunggu koordinat GPS dari Pixhawk", objectName="smallInfo")
        self.gps_info_label.setWordWrap(True)
        map_layout.addWidget(self.gps_info_label)
        media_row.addWidget(map_panel, 1)
        center.addLayout(media_row, 5)

        # Telemetry row: battery condition and aircraft attitude.
        telemetry_row = QHBoxLayout()
        telemetry_row.setSpacing(9)

        battery_panel = QFrame(objectName="panel")
        battery_layout = QVBoxLayout(battery_panel)
        battery_layout.setContentsMargins(12, 9, 12, 9)
        battery_layout.setSpacing(5)
        battery_layout.addWidget(QLabel("BATTERY", objectName="sectionTitle"))
        battery_top = QHBoxLayout()
        self.battery_value = QLabel("—", objectName="telemetryValue")
        battery_top.addWidget(self.battery_value)
        battery_top.addStretch(1)
        self.battery_health_value = QLabel("HEALTH: UNKNOWN", objectName="healthValue")
        battery_top.addWidget(self.battery_health_value, 0, Qt.AlignmentFlag.AlignVCenter)
        battery_layout.addLayout(battery_top)
        self.battery_progress = QProgressBar()
        self.battery_progress.setRange(0, 100)
        self.battery_progress.setValue(0)
        self.battery_progress.setFormat(" ")
        battery_layout.addWidget(self.battery_progress)
        self.battery_detail = QLabel("Voltage: — · Current: —", objectName="telemetrySmall")
        battery_layout.addWidget(self.battery_detail)
        battery_layout.addWidget(QLabel("Health memakai fault status MAVLink; bukan estimasi kapasitas SOH.", objectName="telemetrySmall"))
        telemetry_row.addWidget(battery_panel, 1)

        attitude_panel = QFrame(objectName="panel")
        attitude_layout = QVBoxLayout(attitude_panel)
        attitude_layout.setContentsMargins(12, 9, 12, 9)
        attitude_layout.setSpacing(5)
        attitude_layout.addWidget(QLabel("VEHICLE ATTITUDE", objectName="sectionTitle"))
        attitude_values = QHBoxLayout()
        attitude_values.setSpacing(8)
        self.roll_value = self._attitude_card(attitude_values, "ROLL")
        self.pitch_value = self._attitude_card(attitude_values, "PITCH")
        self.yaw_value = self._attitude_card(attitude_values, "YAW")
        attitude_layout.addLayout(attitude_values)
        self.attitude_status = QLabel("Menunggu pesan ATTITUDE", objectName="telemetrySmall")
        attitude_layout.addWidget(self.attitude_status)
        telemetry_row.addWidget(attitude_panel, 1)
        center.addLayout(telemetry_row, 1)

        # Detection counters remain visible but compact.
        metrics = QHBoxLayout()
        metrics.setSpacing(8)
        self.red_metric = self._metric_card("RED BUOY", "0", "redValue")
        self.green_metric = self._metric_card("GREEN BUOY", "0", "greenValue")
        self.total_metric = self._metric_card("TOTAL", "0", "metricValue")
        self.fps_metric = self._metric_card("FPS", "0", "metricValue")
        self.command_metric = self._metric_card("KEPUTUSAN", "■ NETRAL", "commandValue")
        for card in (self.red_metric, self.green_metric, self.total_metric, self.fps_metric, self.command_metric):
            metrics.addWidget(card, 1)
        center.addLayout(metrics)
        return center

    @staticmethod
    def _attitude_card(layout, title: str) -> QLabel:
        card = QFrame(objectName="metricCard")
        card_layout = QVBoxLayout(card)
        card_layout.setContentsMargins(9, 5, 9, 5)
        card_layout.setSpacing(1)
        card_layout.addWidget(QLabel(title, objectName="metricLabel"))
        value = QLabel("—°", objectName="telemetryValue")
        card_layout.addWidget(value)
        layout.addWidget(card, 1)
        return value

    def _on_map_loaded(self, ok: bool) -> None:
        self._leaflet_ready = bool(ok)
        if not ok:
            self._log("Leaflet map gagal dimuat. Periksa koneksi internet / akses tile OpenStreetMap.")
            return
        latest = getattr(self, "_last_telemetry", None)
        if latest:
            self._update_telemetry(latest)

    def _update_telemetry(self, telemetry: dict) -> None:
        self._last_telemetry = telemetry
        battery = telemetry.get("battery", {})
        percent = battery.get("percent")
        if percent is None:
            self.battery_value.setText("—")
            self.battery_progress.setValue(0)
        else:
            self.battery_value.setText(f"{int(percent)}%")
            self.battery_progress.setValue(max(0, min(100, int(percent))))
        voltage = battery.get("voltage_v")
        current = battery.get("current_a")
        voltage_text = f"{voltage:.2f} V" if voltage is not None else "— V"
        current_text = f"{current:.2f} A" if current is not None else "— A"
        self.battery_detail.setText(f"Voltage: {voltage_text} · Current: {current_text}")

        health = str(battery.get("health", "UNKNOWN"))
        health_labels = {
            "NORMAL": ("NO FAULT REPORTED", "#5de3a1"),
            "FAULT": (f"FAULT · MASK {battery.get('fault_bitmask')}", "#ff6675"),
            "UNKNOWN": ("HEALTH: UNKNOWN", "#c9d6e2"),
            "STALE": ("BATTERY DATA STALE", "#f0bf65"),
        }
        battery_age = battery.get("age_s")
        if battery_age is not None and battery_age > 10.0:
            health = "STALE"
        health_text, health_color = health_labels.get(health, (health, "#c9d6e2"))
        self.battery_health_value.setText(health_text)
        self.battery_health_value.setStyleSheet(f"color: {health_color}; font-weight: 800;")
        self.battery_health_value.setToolTip(
            "Status fault_bitmask BATTERY_STATUS. NORMAL berarti tidak ada fault yang dilaporkan, "
            "bukan pengukuran kapasitas baterai / State of Health."
        )

        attitude = telemetry.get("attitude", {})
        def angle_text(key: str, signed: bool = True) -> str:
            value = attitude.get(key)
            if value is None or attitude.get("age_s") is None or attitude.get("age_s") > 5.0:
                return "—°"
            return f"{value:+.1f}°" if signed else f"{value:.1f}°"
        self.roll_value.setText(angle_text("roll_deg"))
        self.pitch_value.setText(angle_text("pitch_deg"))
        self.yaw_value.setText(angle_text("yaw_deg", signed=False))
        attitude_age = attitude.get("age_s")
        self.attitude_status.setText(
            f"ATTITUDE update: {attitude_age:.1f}s lalu" if attitude_age is not None else "Menunggu pesan ATTITUDE"
        )

        gps = telemetry.get("gps", {})
        if gps.get("valid"):
            lat, lon = gps.get("lat"), gps.get("lon")
            fix, sats = gps.get("fix_type"), gps.get("satellites")
            self.gps_state_label.setText("GPS FIX")
            self.gps_state_label.setProperty("state", "running")
            self.gps_state_label.style().unpolish(self.gps_state_label)
            self.gps_state_label.style().polish(self.gps_state_label)
            self.gps_info_label.setText(
                f"{lat:.6f}, {lon:.6f} · Fix {fix if fix is not None else '—'} · Satelit {sats if sats is not None else '—'}"
            )
            if self.map_view is not None and self._leaflet_ready:
                position = (round(float(lat), 7), round(float(lon), 7))
                previous = getattr(self, "_last_map_position", None)
                if previous is None or position != previous:
                    fix_js = "null" if fix is None else str(int(fix))
                    sats_js = "null" if sats is None else str(int(sats))
                    self.map_view.page().runJavaScript(
                        f"window.updateVehiclePosition({position[0]}, {position[1]}, {fix_js}, {sats_js});"
                    )
                    self._last_map_position = position
        else:
            self.gps_state_label.setText("NO GPS")
            self.gps_state_label.setProperty("state", "ready")
            self.gps_state_label.style().unpolish(self.gps_state_label)
            self.gps_state_label.style().polish(self.gps_state_label)
            self.gps_info_label.setText("Menunggu koordinat GPS valid dari Pixhawk")

    def _build_thruster_panel(self) -> QFrame:
        panel = QFrame(objectName="panel")
        panel.setFixedWidth(300)
        right = QVBoxLayout(panel)
        right.setContentsMargins(14, 14, 14, 14)
        right.setSpacing(8)

        right.addWidget(QLabel("PIXHAWK / THRUSTER", objectName="sectionTitle"))
        self.link_label = QLabel(f"Port: {MAVLINK_CONNECTION}\nStatus: DISCONNECTED", objectName="linkInfo")
        self.link_label.setWordWrap(True)
        right.addWidget(self.link_label)

        self.connect_button = QPushButton("⟳  Connect Pixhawk")
        self.connect_button.clicked.connect(self.toggle_pixhawk_connection)
        right.addWidget(self.connect_button)

        arm_row = QHBoxLayout()
        self.arm_button = QPushButton("ARM", objectName="startButton")
        self.arm_button.clicked.connect(self.arm_vehicle)
        self.disarm_button = QPushButton("DISARM", objectName="stopButton")
        self.disarm_button.clicked.connect(self.disarm_vehicle)
        arm_row.addWidget(self.arm_button)
        arm_row.addWidget(self.disarm_button)
        right.addLayout(arm_row)

        self.auto_button = QPushButton("AUTO THRUST: OFF", objectName="autoButton")
        self.auto_button.setCheckable(True)
        self.auto_button.toggled.connect(self._on_auto_toggled)
        right.addWidget(self.auto_button)

        thrust_row = QHBoxLayout()
        thrust_row.addWidget(QLabel("Tenaga thruster", objectName="fieldLabel"))
        thrust_row.addStretch(1)
        self.thrust_value = QLabel(f"{DEFAULT_THRUST_PERCENT}%")
        self.thrust_value.setStyleSheet("color: #5cc8f2; font-weight: 800;")
        thrust_row.addWidget(self.thrust_value)
        right.addLayout(thrust_row)
        self.thrust_slider = QSlider(Qt.Orientation.Horizontal)
        self.thrust_slider.setRange(0, int(MAX_THRUST_PERCENT))
        self.thrust_slider.setValue(int(DEFAULT_THRUST_PERCENT))
        self.thrust_slider.valueChanged.connect(self._on_thrust_changed)
        right.addWidget(self.thrust_slider)

        self.output_label = QLabel("Output: - · NETRAL", objectName="linkInfo")
        self.output_label.setWordWrap(True)
        right.addWidget(self.output_label)

        self.estop_button = QPushButton("⛔  EMERGENCY STOP  (Esc)", objectName="estopButton")
        self.estop_button.clicked.connect(self.emergency_stop)
        right.addWidget(self.estop_button)

        self._add_separator(right)
        right.addWidget(QLabel("EVENT LOG", objectName="sectionTitle"))
        self.event_log = QListWidget()
        self.event_log.setMinimumHeight(150)
        right.addWidget(self.event_log, 1)
        self._update_thruster_buttons()
        return panel

    @staticmethod
    def _add_separator(layout) -> None:
        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setStyleSheet("color: #203b53; background: #203b53; max-height: 1px;")
        layout.addWidget(line)

    @staticmethod
    def _metric_card(title: str, value: str, value_object_name: str) -> QFrame:
        card = QFrame(objectName="metricCard")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 8, 14, 8)
        layout.setSpacing(2)
        label = QLabel(title, objectName="metricLabel")
        number = QLabel(value, objectName=value_object_name)
        layout.addWidget(label)
        layout.addWidget(number)
        card.value_label = number
        return card

    def _log(self, text: str, with_time: bool = True) -> None:
        line = f"{datetime.now().strftime('%H:%M:%S')}  {text}" if with_time else text
        self.event_log.insertItem(0, line)
        while self.event_log.count() > 60:
            self.event_log.takeItem(self.event_log.count() - 1)

    # =========================================================== kamera
    def _refresh_model_path_status(self) -> None:
        if MODEL_PATH.is_file():
            self.model_path_label.setText(f"Weights found: {MODEL_PATH.name}")
            self.model_status_label.setText("MODEL: READY TO LOAD")
            self.footer_model.setText("MODEL: FILE FOUND")
        else:
            self.model_path_label.setText(f"Missing: {MODEL_PATH}")
            self.model_status_label.setText("MODEL: best.pt belum ditemukan. Preview kamera tetap bisa digunakan.")
            self.footer_model.setText("MODEL: FILE NOT FOUND")

    def refresh_cameras(self) -> None:
        if self.worker is not None:
            return
        previous = self.camera_combo.currentData()
        wanted = previous if previous not in (None, NOT_USED) else CAMERA_INDEX
        self.camera_combo.clear()
        self.camera_info.setText("Scanning camera indexes...")
        self.refresh_button.setEnabled(False)
        try:
            cameras = CameraManager.list_available_cameras()
            if not cameras:
                self.camera_combo.addItem("— Tidak ada kamera —", NOT_USED)
                self.camera_info.setText("Tidak ada kamera. Colokkan kamera lalu Refresh.")
                return

            for camera in cameras:
                index = int(camera["index"])
                self.camera_combo.addItem(
                    f"{camera['name']}  ·  {camera['backend']}",
                    index,
                )
            selected_index = self.camera_combo.findData(wanted)
            if selected_index < 0:
                selected_index = self.camera_combo.findData(CAMERA_INDEX)
            if selected_index < 0:
                selected_index = 0
            self.camera_combo.setCurrentIndex(selected_index)
            self.camera_info.setText(
                f"{len(cameras)} perangkat kamera ditemukan. Hanya satu kamera yang digunakan saat deteksi."
            )
        except Exception as exc:
            self.camera_combo.addItem("— Gagal memindai kamera —", NOT_USED)
            self.camera_info.setText(f"Camera scan error: {exc}")
        finally:
            self.refresh_button.setEnabled(True)

    def _on_confidence_changed(self, value: int) -> None:
        self.confidence_value.setText(f"{value}%")
        self._on_settings_changed()

    def _on_settings_changed(self, *_args) -> None:
        if self.worker is not None and self.worker.isRunning():
            self.worker.update_settings(
                self.confidence_slider.value() / 100.0,
                int(self.image_size_combo.currentData()),
            )

    def start_detection(self) -> None:
        if self.worker is not None:
            return
        camera_index = self.camera_combo.currentData()
        if camera_index in (None, NOT_USED):
            QMessageBox.warning(self, "Camera", "Pilih satu kamera utama terlebih dahulu.")
            return

        self.camera_error = ""
        self.last_stats = None
        self.last_image = None
        self.decision.reset()
        self.active_camera_index = int(camera_index)
        self.video_label.clear()
        self.video_label.setText("OPENING CAMERA...")
        self.video_title.setText(f"KAMERA 1 · OPENING INDEX {self.active_camera_index}")

        worker = DetectionWorker(
            camera_index=self.active_camera_index,
            confidence=self.confidence_slider.value() / 100.0,
            image_size=int(self.image_size_combo.currentData()),
        )
        worker.frame_ready.connect(self._on_frame_ready)
        worker.stats_updated.connect(self._on_stats_updated)
        worker.model_status.connect(self._on_model_status)
        worker.camera_status.connect(self._on_camera_status)
        worker.error_occurred.connect(self._on_worker_error)
        worker.finished.connect(self._on_worker_finished)
        self.worker = worker
        worker.start()

        self.start_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self.refresh_button.setEnabled(False)
        self.camera_combo.setEnabled(False)
        self._set_status("STARTING", "ready")

    def stop_detection(self) -> None:
        if self.worker is not None and self.worker.isRunning():
            self.worker.stop()
            self.stop_button.setEnabled(False)
            self._set_status("STOPPING", "ready")
        else:
            self._set_idle_state()

    def _on_frame_ready(self, image: QImage) -> None:
        self.last_image = image
        self._show_image()
        self.capture_button.setEnabled(True)

    def _show_image(self) -> None:
        if self.last_image is None:
            return
        self.video_label.setPixmap(
            QPixmap.fromImage(self.last_image).scaled(
                self.video_label.size(),
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
        )

    def _on_stats_updated(self, stats: dict) -> None:
        stats = dict(stats)
        stats["received"] = time.monotonic()
        self.last_stats = stats
        self.decision.update(
            int(stats.get("red", 0)),
            int(stats.get("green", 0)),
            stats["received"],
        )
        self.device_label.setText(f"Device: {stats.get('device', '-')}")
        self.video_title.setText(
            f"KAMERA 1 · R {stats.get('red', 0)}  G {stats.get('green', 0)} · "
            f"{float(stats.get('fps', 0.0)):.1f} FPS"
        )

    def _on_model_status(self, loaded: bool, message: str) -> None:
        self.model_status_label.setText(message)
        self.footer_model.setText("MODEL: LOADED" if loaded else "MODEL: ERROR / MISSING")
        if not loaded:
            self._log(message)

    def _on_camera_status(self, message: str) -> None:
        self.footer_camera.setText(message)
        if "CONNECTED" in message:
            self._set_status("RUNNING", "running")

    def _on_worker_error(self, message: str) -> None:
        self.camera_error = message
        self._set_status("ERROR", "error")
        self._log(message)

    def _on_worker_finished(self) -> None:
        worker = self.worker
        self.worker = None
        if worker is not None:
            worker.deleteLater()
        self.decision.forget()
        self.last_stats = None
        self.last_image = None
        self.video_label.clear()
        self.video_label.setText("NO CAMERA")
        self.video_title.setText("KAMERA 1 · OFF")
        if self.closing:
            return

        if self.camera_error:
            self._set_status("ERROR", "error")
        else:
            self._set_idle_state()
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.capture_button.setEnabled(False)
        self.refresh_button.setEnabled(True)
        self.camera_combo.setEnabled(True)

    def _set_idle_state(self) -> None:
        self._set_status("READY", "ready")
        self.footer_camera.setText("CAMERA: DISCONNECTED")
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.capture_button.setEnabled(False)

    def _set_status(self, text: str, state: str) -> None:
        self.system_status.setText(text)
        self.system_status.setProperty("state", state)
        self.system_status.style().unpolish(self.system_status)
        self.system_status.style().polish(self.system_status)

    def capture_image(self) -> None:
        if self.worker is None:
            QMessageBox.information(self, "Capture", "Kamera belum berjalan.")
            return
        frame = self.worker.get_latest_frame()
        if frame is None:
            QMessageBox.information(self, "Capture", "Belum ada frame kamera untuk disimpan.")
            return

        CAPTURES_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"buoy_camera{self.active_camera_index}_{stamp}.jpg"
        if cv2.imwrite(str(CAPTURES_DIR / filename), frame):
            self._log(f"CAPTURE: {filename}")
        else:
            QMessageBox.warning(self, "Capture", "Gagal menyimpan gambar.")

    # ========================================================== thruster
    def toggle_pixhawk_connection(self) -> None:
        if self.controller is None:
            self.controller = ThrusterController(thrust_percent=self.thrust_slider.value())
            self.controller.start()
            self._log(f"Menghubungkan Pixhawk ({MAVLINK_CONNECTION})...")
        else:
            self.auto_button.setChecked(False)
            self.controller.stop(disarm=True)
            for msg in self.controller.pop_messages():
                self._log(msg, with_time=False)
            self.controller = None
            self._log("Pixhawk diputus (netral + disarm)")
        self._update_thruster_buttons()

    def _controller_connected(self) -> bool:
        return self.controller is not None and bool(self.controller.status().get("connected"))

    def arm_vehicle(self) -> None:
        if not self._controller_connected():
            QMessageBox.warning(self, "Pixhawk", "Pixhawk belum terhubung.")
            return
        answer = QMessageBox.question(
            self,
            "ARM thruster",
            "Pastikan tidak ada tangan/benda di dekat baling-baling thruster.\n"
            "ARM sekarang? (thruster tetap NETRAL sampai AUTO THRUST dinyalakan)",
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.controller.arm()

    def disarm_vehicle(self) -> None:
        self.auto_button.setChecked(False)
        if self.controller is not None:
            self.controller.disarm()

    def emergency_stop(self) -> None:
        self.auto_button.setChecked(False)
        if self.controller is not None:
            self.controller.emergency_stop()
        self._log("⛔ EMERGENCY STOP")

    def _on_auto_toggled(self, checked: bool) -> None:
        if checked and not self._controller_connected():
            self.auto_button.blockSignals(True)
            self.auto_button.setChecked(False)
            self.auto_button.blockSignals(False)
            QMessageBox.warning(self, "Auto thrust", "Hubungkan Pixhawk terlebih dahulu.")
            return
        self.auto_button.setText("AUTO THRUST: ON" if checked else "AUTO THRUST: OFF")
        self._log("AUTO THRUST ON" if checked else "AUTO THRUST OFF (netral)")

    def _on_thrust_changed(self, value: int) -> None:
        self.thrust_value.setText(f"{value}%")
        if self.controller is not None:
            self.controller.set_thrust_percent(value)

    def _update_thruster_buttons(self) -> None:
        has = self.controller is not None
        self.connect_button.setText("✕  Disconnect Pixhawk" if has else "⟳  Connect Pixhawk")
        self.arm_button.setEnabled(has)
        self.disarm_button.setEnabled(has)
        self.auto_button.setEnabled(has)

    def _control_tick(self) -> None:
        now = time.monotonic()
        command = self.decision.compute(now)

        if command != self.last_decision:
            self._log(f"Keputusan: {COMMAND_LABELS[command]} ({self.decision.reason})")
            self.last_decision = command

        red, green, fresh = self.decision.totals(now)
        total = red + green if fresh else 0
        fps = 0.0
        if fresh and self.last_stats is not None:
            fps = float(self.last_stats.get("fps", 0.0))
        self.red_metric.value_label.setText(str(red))
        self.green_metric.value_label.setText(str(green))
        self.total_metric.value_label.setText(str(total))
        self.fps_metric.value_label.setText(f"{fps:.0f}")
        command_label = self.command_metric.value_label
        command_label.setText(f"{COMMAND_ARROWS[command]} {COMMAND_LABELS[command]}")
        command_label.setStyleSheet(f"color: {COMMAND_COLORS[command]};")
        command_label.setToolTip(self.decision.reason)

        # Kirim perintah ke thruster (tetap kirim netral saat AUTO OFF).
        if self.controller is not None:
            auto = self.auto_button.isChecked()
            self.controller.set_command(command if auto else NEUTRAL)
            status = self.controller.status()
            self._update_telemetry(status.get("telemetry", {}))
            for msg in self.controller.pop_messages():
                self._log(msg, with_time=False)
            if auto and not status["connected"]:
                self.auto_button.setChecked(False)
                self._log("Link Pixhawk putus -> AUTO OFF")

            link = "CONNECTED" if status["connected"] else "MENCARI / PUTUS"
            self.link_label.setText(
                f"Port: {status['port'] or MAVLINK_CONNECTION}\n"
                f"Status: {link} · {status['autopilot'].upper()}\n"
                f"Mode: {status['mode']} · {'ARMED' if status['armed'] else 'DISARMED'}"
                + (f"\n⚠ {status['error']}" if status["error"] and not status["connected"] else "")
            )
            output = status["output"]
            extra = " · WATCHDOG" if status["watchdog"] else ""
            self.output_label.setText(
                f"Output: {status['signal']} · {COMMAND_LABELS.get(output, output)}{extra}\n"
                f"Alasan: {self.decision.reason if auto else 'AUTO OFF'}"
            )
            self.output_label.setStyleSheet(f"color: {COMMAND_COLORS.get(output, '#c9d6e2')};")
            self.footer_thruster.setText(
                f"PIXHAWK: {link} · {status['mode']} · "
                f"{'ARMED' if status['armed'] else 'DISARMED'} · {status['signal']}"
            )
        else:
            self.link_label.setText(f"Port: {MAVLINK_CONNECTION}\nStatus: DISCONNECTED")
            self.output_label.setText("Output: - (Pixhawk belum terhubung)")
            self.footer_thruster.setText("PIXHAWK: DISCONNECTED")
            self._update_telemetry({})

    # ============================================================ window
    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._show_image()
        if self.map_view is not None and self._leaflet_ready:
            self.map_view.page().runJavaScript(
                "if (window.invalidateVehicleMap) window.invalidateVehicleMap();"
            )

    def closeEvent(self, event: QCloseEvent) -> None:
        self.closing = True
        self.control_timer.stop()
        if self.controller is not None:
            self.controller.stop(disarm=True)
            self.controller = None
        worker = self.worker
        if worker is not None:
            if worker.isRunning():
                worker.stop()
                # Worker me-release VideoCapture pada blok finally sebelum keluar.
                worker.wait()
            self.worker = None
        event.accept()
