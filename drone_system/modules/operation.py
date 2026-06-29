"""
operation.py — Operasi Darurat & Kontrol Khusus
Berisi: Emergency Landing, Killswitch, Loiter, Geofence breach handler,
         dan perintah operasional lainnya.

⚠️  PERINGATAN:
    - Killswitch akan LANGSUNG mematikan motor di udara
    - Gunakan HANYA jika drone akan menyebabkan bahaya lebih besar jika dibiarkan terbang
    - Dalam simulasi Gazebo, ini aman untuk ditest
    - Pada drone fisik, ini AKAN menjatuhkan drone vertikal
"""

from pymavlink import mavutil
from modules.takeoff import set_mode
from modules.landing import land, return_to_launch
from modules.disarming import disarm_drone
import time


# ──────────────────────────────────────────
#  EMERGENCY OPERATIONS
# ──────────────────────────────────────────

def emergency_land(connection, socketio=None) -> bool:
    """
    Emergency landing: langsung turun di posisi saat ini.
    Lebih cepat dari RTL karena tidak pulang ke home dulu.
    """
    print("[OPS] 🚨 EMERGENCY LAND dipicu!")
    if socketio:
        socketio.emit('alert', {'type': 'emergency', 'message': 'EMERGENCY LANDING dipicu!'})

    if not set_mode(connection, 'LAND'):
        print("[OPS] ❌ Gagal set LAND mode — mencoba via command")
        connection.mav.command_long_send(
            connection.target_system,
            connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    return True


def killswitch(connection, socketio=None) -> bool:
    """
    ⚠️  KILLSWITCH — Paksa disarm motor seketika.

    Motor AKAN mati langsung, drone AKAN jatuh bebas.
    Gunakan HANYA jika:
    - Drone malfunction total
    - Drone akan menabrak orang/infrastruktur
    - Tidak ada pilihan lain

    Returns:
        True jika perintah terkirim
    """
    print("[OPS] ☠️  KILLSWITCH DIPICU! Motor dimatikan paksa!")
    if socketio:
        socketio.emit('alert', {
            'type': 'killswitch',
            'message': '⚠️ KILLSWITCH! Motor dimatikan paksa!'
        })

    return disarm_drone(connection, force=True)


def loiter(connection, socketio=None) -> bool:
    """
    Loiter: drone hover di posisi saat ini (mode LOITER / POSHOLD).
    Berguna untuk pause mendadak tanpa RTL.
    """
    print("[OPS] 🔄 LOITER — drone hover di posisi saat ini")
    if socketio:
        socketio.emit('alert', {'type': 'info', 'message': 'Drone hovering (LOITER mode)'})

    # Coba LOITER dulu, fallback ke GUIDED
    if not set_mode(connection, 'LOITER'):
        print("[OPS] Fallback ke mode GUIDED")
        return set_mode(connection, 'GUIDED')
    return True


def return_home(connection, socketio=None) -> bool:
    """RTL — Return to Launch (Home)."""
    print("[OPS] 🏠 RTL dipicu")
    if socketio:
        socketio.emit('alert', {'type': 'warning', 'message': 'Return to Launch dipicu!'})
    return set_mode(connection, 'RTL')


def set_geofence(connection, max_radius: float = 100.0, max_alt: float = 50.0) -> bool:
    """
    Set geofence sederhana via parameter.

    Args:
        max_radius: Radius maksimum dari home (meter)
        max_alt: Ketinggian maksimum (meter, relative)
    """
    params = [
        ('FENCE_ENABLE', 1),
        ('FENCE_TYPE', 3),      # 1=circle, 2=altitude, 3=both
        ('FENCE_RADIUS', max_radius),
        ('FENCE_ALT_MAX', max_alt),
        ('FENCE_ACTION', 1),    # 0=report, 1=RTL, 2=hover
    ]

    for param_id, value in params:
        connection.mav.param_set_send(
            connection.target_system,
            connection.target_component,
            param_id.encode('utf-8'),
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )
        time.sleep(0.1)

    print(f"[OPS] 🔵 Geofence aktif: radius={max_radius}m, alt_max={max_alt}m")
    return True


def pause_all(connection, socketio=None) -> bool:
    """
    Pause semua operasi — drone hover di posisi saat ini.
    Alias untuk loiter, friendly name untuk UI.
    """
    return loiter(connection, socketio)


def handle_geofence_breach(connection, socketio=None):
    """
    Handler jika drone melanggar geofence.
    Dipanggil dari background monitor di backend.
    """
    msg = connection.recv_match(type='FENCE_STATUS', blocking=False)
    if msg and msg.breach_status == 1:
        print(f"[OPS] ⚠️  GEOFENCE BREACH! Type: {msg.breach_type}")
        if socketio:
            socketio.emit('alert', {
                'type': 'warning',
                'message': f'Geofence dilanggar! Tipe: {msg.breach_type}'
            })
        # Auto RTL saat breach
        return_home(connection, socketio)
        return True
    return False


# Daftar semua operasi tersedia untuk API/UI
AVAILABLE_OPERATIONS = {
    'emergency_land': {
        'fn': emergency_land,
        'label': 'Emergency Landing',
        'description': 'Turun darurat di posisi saat ini',
        'danger': True
    },
    'killswitch': {
        'fn': killswitch,
        'label': 'Killswitch',
        'description': 'Matikan motor paksa — drone akan jatuh!',
        'danger': True
    },
    'loiter': {
        'fn': loiter,
        'label': 'Loiter / Hover',
        'description': 'Drone hover di posisi saat ini',
        'danger': False
    },
    'return_home': {
        'fn': return_home,
        'label': 'Return Home (RTL)',
        'description': 'Pulang ke titik home dan landing',
        'danger': False
    },
    'pause_all': {
        'fn': pause_all,
        'label': 'Pause Semua',
        'description': 'Pause operasi, hover di tempat',
        'danger': False
    },
}