"""
suhu.py — Monitor Suhu Drone
Membaca data suhu dari: IMU, Barometer, ESC, dan environment sensor.
ArduPilot/PX4 mengirim suhu via RAW_IMU, SCALED_PRESSURE, dan ESC_TELEMETRY_*.

Catatan:
- Data suhu ESC hanya tersedia jika FC mendukung ESC telemetry (BLHeli_32, etc.)
- Simulasi SITL mungkin tidak mensimulasikan suhu ESC secara akurat
"""

from pymavlink import mavutil
import time
import threading


# Threshold suhu (Celsius)
TEMP_THRESHOLDS = {
    'imu_warn': 70,
    'imu_critical': 85,
    'esc_warn': 80,
    'esc_critical': 100,
    'baro_warn': 60,
}


class TemperatureMonitor:
    def __init__(self, connection, socketio=None):
        self.connection = connection
        self.socketio = socketio
        self.data = {
            'imu_temp': None,
            'baro_temp': None,
            'esc_temps': [],
            'status': 'normal'
        }
        self._lock = threading.Lock()

    def read_imu_temp(self) -> float | None:
        """Baca suhu IMU dari RAW_IMU (dalam 0.01 derajat Celsius)."""
        msg = self.connection.recv_match(type='RAW_IMU', blocking=False)
        if msg and hasattr(msg, 'temperature') and msg.temperature != 0:
            return msg.temperature / 100.0  # cdeg → deg
        return None

    def read_baro_temp(self) -> float | None:
        """Baca suhu barometer dari SCALED_PRESSURE."""
        msg = self.connection.recv_match(type='SCALED_PRESSURE', blocking=False)
        if msg and hasattr(msg, 'temperature'):
            return msg.temperature / 100.0  # cdeg → deg
        return None

    def read_esc_temps(self) -> list[float]:
        """
        Baca suhu ESC dari ESC_TELEMETRY_1_TO_4 dan ESC_TELEMETRY_5_TO_8.
        Hanya tersedia jika FC mendukung ESC telemetry.
        """
        temps = []
        for msg_type in ['ESC_TELEMETRY_1_TO_4', 'ESC_TELEMETRY_5_TO_8']:
            msg = self.connection.recv_match(type=msg_type, blocking=False)
            if msg and hasattr(msg, 'temperature'):
                for t in msg.temperature:
                    if t > 0:
                        temps.append(t)  # Sudah dalam Celsius
        return temps

    def get_status(self, imu_temp, baro_temp, esc_temps) -> str:
        """Tentukan status keseluruhan berdasarkan semua suhu."""
        if imu_temp and imu_temp >= TEMP_THRESHOLDS['imu_critical']:
            return 'critical'
        if esc_temps and any(t >= TEMP_THRESHOLDS['esc_critical'] for t in esc_temps):
            return 'critical'
        if imu_temp and imu_temp >= TEMP_THRESHOLDS['imu_warn']:
            return 'warning'
        if baro_temp and baro_temp >= TEMP_THRESHOLDS['baro_warn']:
            return 'warning'
        if esc_temps and any(t >= TEMP_THRESHOLDS['esc_warn'] for t in esc_temps):
            return 'warning'
        return 'normal'

    def update(self) -> dict:
        """Update semua data suhu dan emit ke frontend."""
        imu_temp = self.read_imu_temp()
        baro_temp = self.read_baro_temp()
        esc_temps = self.read_esc_temps()
        status = self.get_status(imu_temp, baro_temp, esc_temps)

        with self._lock:
            self.data = {
                'imu_temp': round(imu_temp, 1) if imu_temp else None,
                'baro_temp': round(baro_temp, 1) if baro_temp else None,
                'esc_temps': [round(t, 1) for t in esc_temps],
                'status': status,
                'thresholds': TEMP_THRESHOLDS
            }

        if self.socketio:
            self.socketio.emit('temperature_data', self.data)

        # Log jika ada warning
        if status == 'critical':
            print(f"[SUHU] 🔥 KRITIS! IMU:{imu_temp}°C Baro:{baro_temp}°C ESC:{esc_temps}")
            if self.socketio:
                self.socketio.emit('alert', {
                    'type': 'critical',
                    'message': f'Suhu KRITIS! IMU: {imu_temp}°C'
                })
        elif status == 'warning':
            print(f"[SUHU] ⚠️  Warning! IMU:{imu_temp}°C Baro:{baro_temp}°C ESC:{esc_temps}")
        else:
            print(f"[SUHU] 🌡 Normal — IMU:{imu_temp}°C | Baro:{baro_temp}°C | ESC:{esc_temps}")

        return self.data