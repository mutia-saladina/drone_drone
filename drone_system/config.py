"""
config.py — Konfigurasi koneksi MAVLink
Ganti MODE untuk beralih antara simulasi Gazebo/PX4 dan drone fisik.

PERBEDAAN KONEKSI SIMULASI vs DRONE FISIK:
─────────────────────────────────────────────
| Aspek         | Gazebo/PX4 (SITL)        | Drone Fisik (Hardware)       |
|───────────────|──────────────────────────|──────────────────────────────|
| Connection    | udp:127.0.0.1:14550      | /dev/ttyUSB0 atau COM3       |
| Baud Rate     | Tidak relevan (UDP)       | 57600 atau 115200            |
| Latency       | Hampir 0 (loopback)       | Ada latency radio            |
| GPS Fix       | Langsung tersedia         | Perlu waktu cold/warm start  |
| Arming        | Bisa tanpa pre-arm check  | Pre-arm check ketat          |
| EKF           | Simulasi ideal            | Perlu kalibrasi sensor nyata |
| Failsafe      | Tidak berbahaya jika test | KRITIS — selalu aktifkan     |
─────────────────────────────────────────────
"""

# ─── Pilih mode: 'simulation' atau 'hardware' ───
MODE = 'simulation'

# ─── Konfigurasi per mode ───
CONNECTIONS = {
    'simulation': {
        'connection_string': 'udp:127.0.0.1:14550',  # QGroundControl default SITL port
        'baud': None,          # UDP tidak butuh baud rate
        'description': 'Gazebo PX4 SITL via UDP'
    },
    'hardware': {
        'connection_string': '/dev/ttyUSB0',  # Sesuaikan port radio kamu
        'baud': 57600,         # Sesuaikan baud rate radio (57600 atau 115200)
        'description': 'Drone Fisik via Radio Telemetry'
    }
}

# ─── Docking Station Koordinat (WGS84) ───
DOCKING_STATION = {
    'lat': -6.914744,    # Ganti dengan koordinat docking station kamu
    'lng': 107.608032,   # Ganti dengan koordinat docking station kamu
    'alt': 5.0           # Ketinggian approach docking (meter, relative)
}

# ─── Threshold Baterai ───
BATTERY_LOW_THRESHOLD = 20      # % — Mulai auto-return ke docking
BATTERY_CRITICAL_THRESHOLD = 10 # % — Emergency landing langsung

# ─── Parameter Penerbangan Default ───
DEFAULT_TAKEOFF_ALT = 10.0  # meter
DEFAULT_CRUISE_SPEED = 5.0  # m/s

# ─── Ambil konfigurasi aktif ───
def get_connection():
    cfg = CONNECTIONS[MODE]
    conn_str = cfg['connection_string']
    baud = cfg['baud']
    print(f"[CONFIG] Mode: {MODE.upper()} — {cfg['description']}")
    print(f"[CONFIG] Connecting to: {conn_str}" + (f" @ {baud} baud" if baud else " (UDP)"))
    return conn_str, baud