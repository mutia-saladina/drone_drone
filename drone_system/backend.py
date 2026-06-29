"""
backend.py — Server Utama Flask + SocketIO
Mengintegrasikan semua modul drone: telemetry, battery, suhu, kamera, operasi.

Cara jalankan:
    python backend.py

Lalu buka browser ke: http://localhost:5000
"""

from flask import Flask, jsonify, request
from flask_socketio import SocketIO
from flask_cors import CORS
from pymavlink import mavutil
import threading
import time
import sys
import os

# Tambahkan root ke path
sys.path.insert(0, os.path.dirname(__file__))

from config import get_connection, BATTERY_LOW_THRESHOLD, BATTERY_CRITICAL_THRESHOLD
from modules.arming import arm_drone, check_arm_status
from modules.disarming import disarm_drone
from modules.takeoff import takeoff, set_mode
from modules.landing import land, return_to_launch
from modules.mission import upload_mission, start_mission, pause_mission, clear_mission
from modules.battery import BatteryMonitor, navigate_to_docking
from modules.suhu import TemperatureMonitor
from modules.operation import (
    emergency_land, killswitch, loiter, return_home, AVAILABLE_OPERATIONS
)
from modules.camera import CameraController

# ─── Setup Flask & SocketIO ──────────────────────────────────────────────────
app = Flask(__name__, template_folder='templates', static_folder='static')
CORS(app)
socketio = SocketIO(app, cors_allowed_origins="*", async_mode='threading')

# ─── State Global ────────────────────────────────────────────────────────────
connection = None
battery_monitor = None
temp_monitor = None
camera_ctrl = None
telemetry_state = {}  # Cache telemetry terakhir
_mission_thread = None

# ─── Inisialisasi Koneksi MAVLink ────────────────────────────────────────────
def init_connection():
    global connection, battery_monitor, temp_monitor, camera_ctrl
    conn_str, baud = get_connection()

    print("[BACKEND] 🔌 Menginisialisasi koneksi MAVLink...")
    if baud:
        connection = mavutil.mavlink_connection(conn_str, baud=baud)
    else:
        connection = mavutil.mavlink_connection(conn_str)

    print("[BACKEND] Waiting for heartbeat...")
    connection.wait_heartbeat()
    print(f"[BACKEND] ✅ Heartbeat dari system {connection.target_system} component {connection.target_component}")

    # Inisialisasi monitor
    battery_monitor = BatteryMonitor(connection, socketio)
    temp_monitor = TemperatureMonitor(connection, socketio)
    camera_ctrl = CameraController(connection, socketio)

    socketio.emit('connected', {'message': 'Drone terhubung!', 'system': connection.target_system})

# ─── Thread: Fetch Telemetry ─────────────────────────────────────────────────
def fetch_telemetry():
    """Background thread — membaca semua telemetry dan emit ke frontend."""
    global telemetry_state
    init_connection()

    while True:
        try:
            # ── Attitude (Roll, Pitch, Yaw) ──
            msg_att = connection.recv_match(type='ATTITUDE', blocking=True, timeout=1)

            # ── Posisi GPS ──
            msg_pos = connection.recv_match(type='GLOBAL_POSITION_INT', blocking=False)

            # ── Kecepatan ──
            msg_vfr = connection.recv_match(type='VFR_HUD', blocking=False)

            # ── Mode & Arm status ──
            msg_hb = connection.recv_match(type='HEARTBEAT', blocking=False)

            # ── Bangun payload telemetry ──
            telemetry = {
                'roll': 0, 'pitch': 0, 'yaw': 0,
                'lat': 0, 'lng': 0, 'alt': 0,
                'groundspeed': 0, 'airspeed': 0, 'heading': 0,
                'armed': False, 'mode': 'UNKNOWN',
                'timestamp': time.time()
            }

            if msg_att:
                import math
                telemetry['roll'] = round(math.degrees(msg_att.roll), 2)
                telemetry['pitch'] = round(math.degrees(msg_att.pitch), 2)
                telemetry['yaw'] = round(math.degrees(msg_att.yaw), 2)

            if msg_pos:
                telemetry['lat'] = msg_pos.lat / 1e7
                telemetry['lng'] = msg_pos.lon / 1e7
                telemetry['alt'] = round(msg_pos.relative_alt / 1000.0, 2)

            if msg_vfr:
                telemetry['groundspeed'] = round(msg_vfr.groundspeed, 1)
                telemetry['airspeed'] = round(msg_vfr.airspeed, 1)
                telemetry['heading'] = msg_vfr.heading

            if msg_hb:
                telemetry['armed'] = bool(msg_hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                mode_mapping = {v: k for k, v in connection.mode_mapping().items()}
                telemetry['mode'] = mode_mapping.get(msg_hb.custom_mode, 'UNKNOWN')

            telemetry_state = telemetry
            socketio.emit('telemetry_data', telemetry)

            # ── Battery Monitor ──
            battery_data = battery_monitor.update()
            if battery_data:
                action = battery_monitor.check_and_respond(connection)
                if action == 'docking_triggered':
                    threading.Thread(
                        target=navigate_to_docking,
                        args=(connection, socketio),
                        daemon=True
                    ).start()
                elif action == 'emergency_triggered':
                    emergency_land(connection, socketio)

            # ── Suhu Monitor ──
            temp_monitor.update()

            # ── Geofence check ──
            from modules.operation import handle_geofence_breach
            handle_geofence_breach(connection, socketio)

        except Exception as e:
            print(f"[BACKEND] ❌ Error telemetry: {e}")
            time.sleep(1)

        time.sleep(0.1)  # 10 Hz

# ─── REST API Endpoints ──────────────────────────────────────────────────────

@app.route('/api/status')
def api_status():
    return jsonify({'status': 'ok', 'telemetry': telemetry_state})

@app.route('/api/arm', methods=['POST'])
def api_arm():
    success = arm_drone(connection)
    return jsonify({'success': success, 'message': 'Armed' if success else 'Arm gagal'})

@app.route('/api/disarm', methods=['POST'])
def api_disarm():
    success = disarm_drone(connection)
    return jsonify({'success': success})

@app.route('/api/takeoff', methods=['POST'])
def api_takeoff():
    data = request.get_json() or {}
    alt = float(data.get('altitude', 10.0))
    def _takeoff(): takeoff(connection, altitude=alt)
    threading.Thread(target=_takeoff, daemon=True).start()
    return jsonify({'success': True, 'message': f'Takeoff ke {alt}m dimulai'})

@app.route('/api/land', methods=['POST'])
def api_land():
    threading.Thread(target=land, args=(connection,), daemon=True).start()
    return jsonify({'success': True, 'message': 'Landing dimulai'})

@app.route('/api/rtl', methods=['POST'])
def api_rtl():
    success = return_home(connection, socketio)
    return jsonify({'success': success})

@app.route('/api/mission/upload', methods=['POST'])
def api_mission_upload():
    data = request.get_json() or {}
    waypoints = data.get('waypoints', [])
    if not waypoints:
        return jsonify({'success': False, 'message': 'Waypoints kosong'})
    success = upload_mission(connection, waypoints)
    return jsonify({'success': success})

@app.route('/api/mission/start', methods=['POST'])
def api_mission_start():
    success = start_mission(connection)
    return jsonify({'success': success})

@app.route('/api/mission/pause', methods=['POST'])
def api_mission_pause():
    success = pause_mission(connection)
    return jsonify({'success': success})

@app.route('/api/mission/clear', methods=['POST'])
def api_mission_clear():
    success = clear_mission(connection)
    return jsonify({'success': success})

@app.route('/api/operation/<op_name>', methods=['POST'])
def api_operation(op_name):
    if op_name not in AVAILABLE_OPERATIONS:
        return jsonify({'success': False, 'message': f'Operasi {op_name} tidak dikenal'})
    fn = AVAILABLE_OPERATIONS[op_name]['fn']
    result = fn(connection, socketio)
    return jsonify({'success': bool(result), 'operation': op_name})

@app.route('/api/gimbal', methods=['POST'])
def api_gimbal():
    data = request.get_json() or {}
    pitch = float(data.get('pitch', 0))
    yaw = float(data.get('yaw', 0))
    camera_ctrl.set_gimbal_angle(pitch, yaw)
    return jsonify({'success': True})

@app.route('/api/camera/photo', methods=['POST'])
def api_photo():
    camera_ctrl.take_photo()
    return jsonify({'success': True, 'count': camera_ctrl.photo_count})

@app.route('/api/camera/record', methods=['POST'])
def api_record():
    data = request.get_json() or {}
    action = data.get('action', 'start')
    if action == 'start':
        camera_ctrl.start_recording()
    else:
        camera_ctrl.stop_recording()
    return jsonify({'success': True, 'is_recording': camera_ctrl.is_recording})

@app.route('/api/camera/stream', methods=['GET'])
def api_stream_info():
    info = camera_ctrl.get_stream_info()
    return jsonify(info)

@app.route('/api/operations/list', methods=['GET'])
def api_operations_list():
    ops = {k: {'label': v['label'], 'description': v['description'], 'danger': v['danger']}
           for k, v in AVAILABLE_OPERATIONS.items()}
    return jsonify(ops)

# ─── SocketIO Events ──────────────────────────────────────────────────────────

@socketio.on('connect')
def on_connect():
    print("[BACKEND] 🌐 Client terhubung ke SocketIO")
    socketio.emit('telemetry_data', telemetry_state)

@socketio.on('disconnect')
def on_disconnect():
    print("[BACKEND] 🔌 Client disconnect")

@socketio.on('command')
def on_command(data):
    """Handle real-time command via SocketIO."""
    cmd = data.get('cmd')
    print(f"[BACKEND] Command via WS: {cmd}")

    if cmd == 'arm':
        arm_drone(connection)
    elif cmd == 'disarm':
        disarm_drone(connection)
    elif cmd == 'emergency_land':
        emergency_land(connection, socketio)
    elif cmd == 'killswitch':
        killswitch(connection, socketio)
    elif cmd == 'loiter':
        loiter(connection, socketio)
    elif cmd == 'rtl':
        return_home(connection, socketio)

# ─── Entrypoint ──────────────────────────────────────────────────────────────
if __name__ == '__main__':
    # Start telemetry thread
    tel_thread = threading.Thread(target=fetch_telemetry, daemon=True)
    tel_thread.start()

    print("[BACKEND] 🚀 Server berjalan di http://0.0.0.0:5000")
    socketio.run(app, host='0.0.0.0', port=5000, debug=False, use_reloader=False)