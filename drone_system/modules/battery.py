"""
battery.py — Monitor Baterai & Auto-Docking
Memantau level baterai secara real-time dan memicu return-to-docking
saat baterai di bawah threshold yang ditentukan di config.py.

Logic:
  > 20%  → Normal operation
  20–10% → Auto-return ke docking station
  < 10%  → Emergency landing langsung
"""

from pymavlink import mavutil
from config import BATTERY_LOW_THRESHOLD, BATTERY_CRITICAL_THRESHOLD, DOCKING_STATION
import time
import threading


class BatteryMonitor:
    def __init__(self, connection, socketio=None):
        self.connection = connection
        self.socketio = socketio  # Untuk emit ke frontend
        self.level = 100
        self.voltage = 0.0
        self.current = 0.0
        self.status = "normal"       # normal | low | critical
        self._docking_triggered = False
        self._emergency_triggered = False
        self._lock = threading.Lock()

    def get_battery_data(self) -> dict:
        """Baca data baterai dari pesan SYS_STATUS atau BATTERY_STATUS."""
        # Coba BATTERY_STATUS dulu (lebih detail)
        msg = self.connection.recv_match(type='BATTERY_STATUS', blocking=False)
        if msg:
            # voltage dalam mV, current dalam cA
            voltage = msg.voltages[0] / 1000.0 if msg.voltages[0] != 65535 else 0
            current = msg.current_battery / 100.0 if msg.current_battery != -1 else 0
            remaining = msg.battery_remaining  # %
            return {'voltage': voltage, 'current': current, 'remaining': remaining}

        # Fallback ke SYS_STATUS
        msg = self.connection.recv_match(type='SYS_STATUS', blocking=False)
        if msg:
            voltage = msg.voltage_battery / 1000.0  # mV → V
            current = msg.current_battery / 100.0   # cA → A
            remaining = msg.battery_remaining        # %
            return {'voltage': voltage, 'current': current, 'remaining': remaining}

        return None

    def update(self) -> dict | None:
        """Update state baterai dan cek threshold."""
        data = self.get_battery_data()
        if not data:
            return None

        with self._lock:
            self.level = data['remaining']
            self.voltage = data['voltage']
            self.current = data['current']

            prev_status = self.status

            if self.level <= BATTERY_CRITICAL_THRESHOLD:
                self.status = "critical"
            elif self.level <= BATTERY_LOW_THRESHOLD:
                self.status = "low"
            else:
                self.status = "normal"

            # Emit ke frontend jika socketio tersedia
            battery_payload = {
                'level': self.level,
                'voltage': round(self.voltage, 2),
                'current': round(self.current, 2),
                'status': self.status
            }

            if self.socketio:
                self.socketio.emit('battery_data', battery_payload)

            # Log jika status berubah
            if self.status != prev_status:
                print(f"[BATTERY] ⚡ Status berubah: {prev_status.upper()} → {self.status.upper()}")

            print(f"[BATTERY] {self.level}% | {self.voltage:.2f}V | {self.current:.2f}A | Status: {self.status}")

        return battery_payload

    def check_and_respond(self, connection) -> str | None:
        """
        Cek level baterai dan ambil tindakan jika diperlukan.
        Dipanggil dari background thread di backend.py.

        Returns:
            'docking_triggered' | 'emergency_triggered' | None
        """
        with self._lock:
            if self.status == "critical" and not self._emergency_triggered:
                self._emergency_triggered = True
                print("[BATTERY] 🆘 KRITIS! Memulai EMERGENCY LANDING sekarang!")
                if self.socketio:
                    self.socketio.emit('alert', {
                        'type': 'emergency',
                        'message': f'Baterai KRITIS ({self.level}%)! Emergency landing!'
                    })
                return 'emergency_triggered'

            elif self.status == "low" and not self._docking_triggered:
                self._docking_triggered = True
                print(f"[BATTERY] ⚠️  Baterai rendah ({self.level}%) — Menuju docking station!")
                if self.socketio:
                    self.socketio.emit('alert', {
                        'type': 'warning',
                        'message': f'Baterai rendah ({self.level}%)! Auto-return ke docking station.'
                    })
                return 'docking_triggered'

        return None

    def reset_flags(self):
        """Reset flag setelah drone berhasil docking/charged."""
        with self._lock:
            self._docking_triggered = False
            self._emergency_triggered = False
            self.status = "normal"


def navigate_to_docking(connection, socketio=None):
    """
    Navigasi drone ke docking station menggunakan waypoint.
    Dipanggil otomatis saat baterai rendah.
    """
    from modules.takeoff import set_mode
    import math

    lat = DOCKING_STATION['lat']
    lng = DOCKING_STATION['lng']
    alt = DOCKING_STATION['alt']

    print(f"[BATTERY] 🏠 Navigasi ke docking station: ({lat:.6f}, {lng:.6f}) alt={alt}m")

    if socketio:
        socketio.emit('alert', {
            'type': 'info',
            'message': f'Menuju docking station di ({lat:.5f}, {lng:.5f})'
        })

    # Pastikan mode GUIDED
    set_mode(connection, 'GUIDED')
    time.sleep(1)

    # Kirim waypoint ke docking station
    connection.mav.set_position_target_global_int_send(
        0,                                          # time_boot_ms
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,                         # type_mask: hanya posisi
        int(lat * 1e7),                             # lat (degE7)
        int(lng * 1e7),                             # lng (degE7)
        alt,                                        # alt relative (m)
        0, 0, 0,                                    # velocity
        0, 0, 0,                                    # acceleration
        0, 0                                        # yaw, yaw_rate
    )

    print("[BATTERY] 📍 Waypoint docking dikirim — drone dalam perjalanan...")

    # Monitor jarak ke docking station
    while True:
        pos = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=3)
        if pos:
            curr_lat = pos.lat / 1e7
            curr_lng = pos.lon / 1e7
            curr_alt = pos.relative_alt / 1000.0

            # Hitung jarak (Haversine sederhana)
            dlat = abs(curr_lat - lat) * 111000  # ~111km per degree
            dlng = abs(curr_lng - lng) * 111000 * math.cos(math.radians(lat))
            distance = math.sqrt(dlat**2 + dlng**2)

            print(f"[BATTERY] Jarak ke docking: {distance:.1f}m | Alt: {curr_alt:.1f}m")

            if socketio:
                socketio.emit('docking_progress', {
                    'distance': round(distance, 1),
                    'altitude': round(curr_alt, 1)
                })

            if distance < 2.0:  # Dalam radius 2 meter
                print("[BATTERY] ✅ Tiba di docking station! Memulai landing...")
                from modules.landing import land
                land(connection)
                break

        time.sleep(1)


from pymavlink import mavutil  # noqa — diperlukan di navigate_to_docking