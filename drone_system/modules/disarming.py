"""
disarming.py — Modul Disarming Drone
Mematikan motor drone secara aman setelah landing atau darurat.

⚠️  FORCE DISARM (param2=21196) akan langsung mematikan motor
     meskipun drone masih terbang — HANYA untuk keadaan darurat!
"""

from pymavlink import mavutil
import time


def disarm_drone(connection, force: bool = False, timeout: int = 10) -> bool:
    """
    Meng-disarm motor drone.

    Args:
        connection: Objek koneksi MAVLink aktif
        force: Jika True, paksa disarm meskipun masih terbang (DARURAT)
        timeout: Waktu tunggu konfirmasi (detik)

    Returns:
        True jika berhasil disarm, False jika gagal
    """
    if force:
        print("[DISARM] ⚠️  FORCE DISARM — Motor akan mati paksa!")
    else:
        print("[DISARM] Mengirim perintah DISARM...")

    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0,              # param1: 0 = DISARM
        21196 if force else 0,  # param2: 21196 = magic number untuk force disarm
        0, 0, 0, 0, 0
    )

    start = time.time()
    while time.time() - start < timeout:
        ack = connection.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("[DISARM] ✅ Drone berhasil di-DISARM!")
                return True
            else:
                result_map = {1: "TEMPORARILY_REJECTED", 2: "DENIED", 4: "FAILED"}
                reason = result_map.get(ack.result, f"CODE_{ack.result}")
                print(f"[DISARM] ❌ DISARM ditolak: {reason}")
                if not force:
                    print("[DISARM] 💡 Pastikan drone sudah landing sebelum disarm")
                return False

    print("[DISARM] ⏱ Timeout — tidak ada ACK")
    return False


if __name__ == "__main__":
    from config import get_connection
    conn_str, baud = get_connection()
    conn = mavutil.mavlink_connection(conn_str, baud=baud) if baud else mavutil.mavlink_connection(conn_str)
    conn.wait_heartbeat()
    disarm_drone(conn)