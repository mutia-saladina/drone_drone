"""
landing.py — Modul Landing Drone
Mendukung dua mode: AUTO LAND (turun di posisi saat ini) dan
RTL / Return-to-Launch (pulang ke home, lalu landing).
"""

from pymavlink import mavutil
from modules.takeoff import set_mode
import time


def land(connection, timeout: int = 60) -> bool:
    """
    Landing di posisi saat ini menggunakan mode LAND.

    Args:
        connection: Koneksi MAVLink aktif
        timeout: Maks waktu tunggu hingga touchdown (detik)

    Returns:
        True jika landing selesai
    """
    print("[LANDING] 🛬 Memulai prosedur LAND...")

    if not set_mode(connection, 'LAND'):
        print("[LANDING] ❌ Gagal set mode LAND")
        return False

    start = time.time()
    while time.time() - start < timeout:
        msg = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=2)
        if msg:
            alt = msg.relative_alt / 1000.0
            print(f"[LANDING] Ketinggian: {alt:.1f}m")
            if alt <= 0.3:
                print("[LANDING] ✅ Touchdown!")
                time.sleep(2)
                return True

        # Cek EXTENDED_SYS_STATE untuk landed state
        ext = connection.recv_match(type='EXTENDED_SYS_STATE', blocking=False)
        if ext and ext.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND:
            print("[LANDING] ✅ Drone confirmed di tanah!")
            return True

    print("[LANDING] ⏱ Timeout landing")
    return False


def return_to_launch(connection, timeout: int = 120) -> bool:
    """
    Return-to-Launch: drone pulang ke titik home dan landing otomatis.

    Args:
        connection: Koneksi MAVLink aktif
        timeout: Maks waktu tunggu RTL selesai (detik)

    Returns:
        True jika berhasil kembali dan landing
    """
    print("[LANDING] 🏠 Memulai RTL (Return to Launch)...")

    if not set_mode(connection, 'RTL'):
        print("[LANDING] ❌ Gagal set mode RTL")
        return False

    start = time.time()
    while time.time() - start < timeout:
        msg = connection.recv_match(type='EXTENDED_SYS_STATE', blocking=True, timeout=2)
        if msg and msg.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND:
            print("[LANDING] ✅ RTL selesai — drone sudah di tanah!")
            return True

        # Print progress
        pos = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if pos:
            alt = pos.relative_alt / 1000.0
            print(f"[LANDING] RTL dalam proses — Ketinggian: {alt:.1f}m")

        time.sleep(2)

    print("[LANDING] ⏱ Timeout RTL")
    return False


def precision_land(connection) -> bool:
    """
    Precision landing menggunakan MAV_CMD_NAV_LAND dengan koordinat spesifik.
    Berguna untuk landing di docking station.
    """
    from config import DOCKING_STATION
    lat = DOCKING_STATION['lat']
    lng = DOCKING_STATION['lng']
    alt = DOCKING_STATION['alt']

    print(f"[LANDING] 🎯 Precision land ke docking station ({lat}, {lng})")

    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0,
        0, 0, 0, 0,
        int(lat * 1e7),
        int(lng * 1e7),
        alt
    )

    return True


if __name__ == "__main__":
    from config import get_connection
    conn_str, baud = get_connection()
    conn = mavutil.mavlink_connection(conn_str, baud=baud) if baud else mavutil.mavlink_connection(conn_str)
    conn.wait_heartbeat()
    land(conn)