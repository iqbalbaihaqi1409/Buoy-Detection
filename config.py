"""Central configuration for the Buoy Detection System."""
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent

# Model dan folder hasil capture.
MODEL_PATH = PROJECT_DIR / "weights" / "best.pt"
CAPTURES_DIR = PROJECT_DIR / "captures"

# Hanya satu kamera yang aktif pada satu waktu.
# Indeks 0 umumnya merupakan kamera utama / kamera bawaan laptop.
# Dropdown GUI dan argumen --camera pada mode headless dapat memilih indeks lain,
# tetapi aplikasi tetap hanya membuka satu kamera.
CAMERA_INDEX = 0
# Rentang ini hanya dipakai untuk mendeteksi pilihan kamera yang tersedia.
# Kamera yang sedang tidak dipakai akan langsung di-release setelah proses scan.
CAMERA_SCAN_RANGE = range(0, 6)

# Resolusi capture.
CAMERA_FRAME_WIDTH = 1280
CAMERA_FRAME_HEIGHT = 720
# Balik horizontal pada hasil preview karena kamera saat ini mengirim gambar mirror.
CAMERA_FLIP_HORIZONTAL = True

# Detection defaults.
DEFAULT_CONFIDENCE = 0.45
DEFAULT_IMAGE_SIZE = 640
AVAILABLE_IMAGE_SIZES = (320, 416, 512, 640, 800, 960)

# Optional explicit mapping from the EXACT class names in your model to a
# canonical target. Use lowercase keys; accepted values are "red" or "green".
CLASS_NAME_MAP = {"red_buoy": "red", "green_buoy": "green"}

# Automatic aliases are checked after CLASS_NAME_MAP.
RED_CLASS_ALIASES = (
    "red buoy", "buoy red", "red", "buoy merah", "merah", "red_buoy",
    "buoy_red", "redbuoy",
)
GREEN_CLASS_ALIASES = (
    "green buoy", "buoy green", "green", "buoy hijau", "hijau", "green_buoy",
    "buoy_green", "greenbuoy",
)

# OpenCV camera backend preference on Windows.
CAMERA_BACKENDS = ("DSHOW", "MSMF", "ANY")

# Keep the video preview responsive on high-resolution displays.
MAX_PREVIEW_WIDTH = 1200
MAX_PREVIEW_HEIGHT = 900

# ===========================================================================
# PIXHAWK / MAVLINK
# ===========================================================================
# "auto" = cari port USB Pixhawk otomatis.
# Contoh manual: "COM5", "/dev/ttyACM0", atau "udpin:0.0.0.0:14550".
MAVLINK_CONNECTION = "auto"
MAVLINK_BAUD = 115200
MAVLINK_SOURCE_SYSTEM = 255
MAVLINK_SOURCE_COMPONENT = 190
HEARTBEAT_TIMEOUT_S = 3.0

# "auto", "px4", atau "ardupilot".
AUTOPILOT = "auto"
VEHICLE_MODE = "MANUAL"
CONTROL_RATE_HZ = 20

# ===========================================================================
# THRUSTER (1 thruster, ESC bidirectional)
# ===========================================================================
DEFAULT_THRUST_PERCENT = 30
MAX_THRUST_PERCENT = 100
REVERSE_THRUSTER_DIRECTION = False

# Khusus ArduRover.
THROTTLE_RC_CHANNEL = 3
PWM_NEUTRAL = 1500
PWM_MIN = 1100
PWM_MAX = 1900

COMMAND_TIMEOUT_S = 0.7
DIRECTION_CHANGE_PAUSE_S = 0.5

# ===========================================================================
# LOGIKA KEPUTUSAN (satu kamera)
# ===========================================================================
CONFIRM_TIME_S = 0.3
LOST_HOLD_S = 0.3
CAMERA_STALE_S = 1.0
