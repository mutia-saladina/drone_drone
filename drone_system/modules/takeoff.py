"""
takeoff.py — Modul Takeoff Drone
Prosedur: Set mode GUIDED → ARM → Takeoff ke ketinggian target.

Simulasi vs Hardware:
- SITL: Mode GUIDED langsung bisa, tidak perlu pre-arm
- Hardware: Pastikan mode GUIDED, GPS fix (>6 satelit), EKF OK
"""

from pymavlink import mavutil
from modules.arming import arm_drone, check_arm_status
import time
import math


def set_mode(connection, mode_name: str, timeout: int = 10) -> bool:
    """Set flight mode drone."""
    if mode_name not in connection.mode_mapping():
        print(f"[TAKEOFF] ❌ Mode '{mode_name}' tidak dikenali")
        return False

    mode_id = connection.mode_mapping()[mode_name]
    connection.mav.set_mode_send(
        connection.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id
    )

    start = time.time()
    while time.time() - start < timeout:
        ack = connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print(f"[TAKEOFF] ✅ Mode berhasil diset ke {mode_name}")
                return True
    print(f"[TAKEOFF] ⏱ Timeout set mode {mode_name}")
    return False


def takeoff(connection, altitude: float = 10.0, timeout: int = 30) -> bool:
    """
    Prosedur takeoff lengkap.

    Args:
        connection: Koneksi MAVLink aktif
        altitude: Target ketinggian dalam meter (relative)
        timeout: Waktu tunggu takeoff berhasil (detik)

    Returns:
        True jika takeoff berhasil mencapai ketinggian target
    """
    print(f"[TAKEOFF] 🚀 Memulai takeoff ke {altitude}m...")

    # 1. Set ke mode GUIDED
    if not set_mode(connection, 'GUIDED'):
        return False
    time.sleep(1)

    # 2. Arm jika belum
    if not check_arm_status(connection):
        if not arm_drone(connection):
            print("[TAKEOFF] ❌ Gagal arm — takeoff dibatalkan")
            return False
    time.sleep(1)

    # 3. Kirim perintah takeoff
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0, 0, 0, 0,     # params tidak dipakai
        0, 0,           # lat, lng (0 = posisi saat ini)
        altitude        # param7: target altitude (meter, relative)
    )
    print(f"[TAKEOFF] Perintah takeoff dikirim — target {altitude}m")

    # 4. Monitor ketinggian
    start = time.time()
    while time.time() - start < timeout:
        msg = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=2)
        if msg:
            current_alt = msg.relative_alt / 1000.0  # mm → meter
            progress = min(100, int((current_alt / altitude) * 100))
            print(f"[TAKEOFF] Ketinggian: {current_alt:.1f}m / {altitude}m ({progress}%)")

            if current_alt >= altitude * 0.95:  # 95% dari target = berhasil
                print(f"[TAKEOFF] ✅ Takeoff berhasil! Ketinggian: {current_alt:.1f}m")
                return True

    print("[TAKEOFF] ⏱ Timeout mencapai ketinggian target")
    return False


if __name__ == "__main__":
    from config import get_connection
    conn_str, baud = get_connection()
    conn = mavutil.mavlink_connection(conn_str, baud=baud) if baud else mavutil.mavlink_connection(conn_str)
    conn.wait_heartbeat()
    takeoff(conn, altitude=10.0)