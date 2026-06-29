"""
arming.py — Modul Arming Drone
Mengirim perintah MAV_CMD_COMPONENT_ARM_DISARM untuk meng-arm motor.

Catatan Simulasi vs Hardware:
- SITL: Arming biasanya langsung berhasil tanpa pre-arm check ketat
- Hardware: Pastikan semua pre-arm check hijau (GPS fix, kalibrasi, dll)
"""

from pymavlink import mavutil
import time


def arm_drone(connection: mavutil.mavudp | mavutil.mavserial, timeout: int = 10) -> bool:
    """
    Meng-arm motor drone.

    Args:
        connection: Objek koneksi MAVLink aktif
        timeout: Waktu tunggu konfirmasi (detik)

    Returns:
        True jika berhasil arm, False jika gagal
    """
    print("[ARMING] Mengirim perintah ARM...")

    # Kirim perintah ARM
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,      # confirmation
        1,      # param1: 1 = ARM, 0 = DISARM
        0, 0, 0, 0, 0, 0  # params tidak dipakai
    )

    # Tunggu ACK dari drone
    start = time.time()
    while time.time() - start < timeout:
        ack = connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("[ARMING] ✅ Drone berhasil di-ARM!")
                return True
            else:
                result_map = {
                    1: "TEMPORARILY_REJECTED",
                    2: "DENIED",
                    3: "UNSUPPORTED",
                    4: "FAILED",
                    5: "IN_PROGRESS"
                }
                reason = result_map.get(ack.result, f"UNKNOWN({ack.result})")
                print(f"[ARMING] ❌ ARM ditolak: {reason}")
                return False

    print("[ARMING] ⏱ Timeout — tidak ada ACK dari drone")
    return False


def check_arm_status(connection) -> bool:
    """Cek apakah drone saat ini sudah di-arm."""
    msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=3)
    if msg:
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        print(f"[ARMING] Status arm: {'ARMED ✅' if armed else 'DISARMED 🔒'}")
        return armed
    return False


if __name__ == "__main__":
    from config import get_connection
    from pymavlink import mavutil

    conn_str, baud = get_connection()
    conn = mavutil.mavlink_connection(conn_str, baud=baud) if baud else mavutil.mavlink_connection(conn_str)

    print("Waiting for heartbeat...")
    conn.wait_heartbeat()
    print(f"Heartbeat dari system {conn.target_system}")

    arm_drone(conn)