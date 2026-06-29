"""
mission.py — Upload & Eksekusi Waypoint Mission
Mendukung: upload waypoint list, start, pause, resume, dan clear mission.

Format waypoint:
    [{'lat': -6.914744, 'lng': 107.608032, 'alt': 15.0}, ...]
"""

from pymavlink import mavutil
import time


def upload_mission(connection, waypoints: list[dict], default_alt: float = 10.0) -> bool:
    """
    Upload daftar waypoint ke drone.

    Args:
        connection: Koneksi MAVLink aktif
        waypoints: List dict {'lat', 'lng', 'alt'(opsional)}
        default_alt: Ketinggian default jika tidak ada di waypoint (meter)

    Returns:
        True jika upload berhasil
    """
    if not waypoints:
        print("[MISSION] ❌ Daftar waypoint kosong")
        return False

    total = len(waypoints) + 1  # +1 untuk home waypoint
    print(f"[MISSION] 📤 Mengupload {len(waypoints)} waypoint...")

    # 1. Kirim jumlah item
    connection.mav.mission_count_send(
        connection.target_system,
        connection.target_component,
        total,
        mavutil.mavlink.MAV_MISSION_TYPE_MISSION
    )

    # 2. Kirim setiap item saat diminta
    for i in range(total):
        request = connection.recv_match(type='MISSION_REQUEST', blocking=True, timeout=5)
        if not request:
            print(f"[MISSION] ⏱ Timeout menunggu MISSION_REQUEST item {i}")
            return False

        seq = request.seq
        print(f"[MISSION] Mengirim item {seq}/{total-1}")

        if seq == 0:
            # Home position (current position)
            connection.mav.mission_item_int_send(
                connection.target_system,
                connection.target_component,
                0,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                1,  # current = 1 (home)
                1,  # autocontinue
                0, 0, 0, 0, 0, 0, 0,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION
            )
        else:
            wp = waypoints[seq - 1]
            alt = wp.get('alt', default_alt)
            connection.mav.mission_item_int_send(
                connection.target_system,
                connection.target_component,
                seq,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0,  # current
                1,  # autocontinue
                0,   # hold time
                2.0, # acceptance radius (meter)
                0,   # pass radius
                float('nan'),  # yaw (NaN = auto)
                int(wp['lat'] * 1e7),
                int(wp['lng'] * 1e7),
                alt,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION
            )

    # 3. Tunggu ACK
    ack = connection.recv_match(type='MISSION_ACK', blocking=True, timeout=5)
    if ack and ack.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
        print(f"[MISSION] ✅ Mission upload berhasil! ({len(waypoints)} waypoint)")
        return True
    else:
        print(f"[MISSION] ❌ Mission upload gagal: {ack.type if ack else 'No ACK'}")
        return False


def start_mission(connection) -> bool:
    """Mulai eksekusi mission (set mode AUTO)."""
    from modules.takeoff import set_mode
    print("[MISSION] ▶️  Memulai mission...")

    if not set_mode(connection, 'AUTO'):
        return False

    # Kirim MAV_CMD_MISSION_START
    connection.mav.command_long_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_CMD_MISSION_START,
        0, 0, 0, 0, 0, 0, 0, 0
    )

    print("[MISSION] ✅ Mission dimulai dalam mode AUTO")
    return True


def pause_mission(connection) -> bool:
    """Pause mission — drone hover di posisi saat ini."""
    from modules.takeoff import set_mode
    print("[MISSION] ⏸ Pause mission...")
    return set_mode(connection, 'GUIDED')


def resume_mission(connection) -> bool:
    """Resume mission setelah pause."""
    print("[MISSION] ▶️  Resume mission...")
    return start_mission(connection)


def clear_mission(connection) -> bool:
    """Hapus semua waypoint dari drone."""
    print("[MISSION] 🗑 Menghapus mission...")
    connection.mav.mission_clear_all_send(
        connection.target_system,
        connection.target_component,
        mavutil.mavlink.MAV_MISSION_TYPE_MISSION
    )

    ack = connection.recv_match(type='MISSION_ACK', blocking=True, timeout=5)
    if ack:
        print("[MISSION] ✅ Mission dihapus")
        return True
    return False


def monitor_mission(connection, socketio=None):
    """
    Monitor progres waypoint mission secara real-time.
    Emit data ke frontend via SocketIO.
    """
    print("[MISSION] 👁 Monitoring mission progress...")
    while True:
        msg = connection.recv_match(type='MISSION_CURRENT', blocking=True, timeout=3)
        if msg:
            wp_index = msg.seq
            print(f"[MISSION] Waypoint saat ini: #{wp_index}")
            if socketio:
                socketio.emit('mission_progress', {'current_wp': wp_index})

        reached = connection.recv_match(type='MISSION_ITEM_REACHED', blocking=False)
        if reached:
            print(f"[MISSION] 📍 Waypoint #{reached.seq} tercapai!")
            if socketio:
                socketio.emit('waypoint_reached', {'seq': reached.seq})

        time.sleep(0.5)