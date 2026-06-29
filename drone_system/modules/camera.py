"""
camera.py — Kontrol Kamera & Gimbal
Mendukung: kontrol gimbal (pitch/yaw), foto, rekam video,
           dan streaming via MAVLink camera protocol.

Catatan Simulasi:
- Gazebo SITL mendukung kamera simulasi via plugin gazebo-camera
- Video stream dari SITL bisa diakses via GStreamer / RTP
- Pada hardware, sesuaikan dengan tipe kamera (Sony, Flir, dll)
"""

from pymavlink import mavutil
import time
import threading


class CameraController:
    def __init__(self, connection, socketio=None):
        self.connection = connection
        self.socketio = socketio
        self.gimbal_pitch = 0.0   # derajat, -90 (bawah) hingga +30 (atas)
        self.gimbal_yaw = 0.0     # derajat, -180 hingga +180
        self.is_recording = False
        self.photo_count = 0
        self._lock = threading.Lock()

    # ─── Gimbal Control ───────────────────────────────────────

    def set_gimbal_angle(self, pitch: float, yaw: float = 0.0, roll: float = 0.0) -> bool:
        """
        Set sudut gimbal.

        Args:
            pitch: Sudut pitch (-90 bawah, 0 lurus, +30 atas)
            yaw:   Sudut yaw relatif terhadap drone (-180 hingga 180)
            roll:  Sudut roll (biasanya 0)

        Returns:
            True jika perintah terkirim
        """
        pitch = max(-90.0, min(30.0, pitch))
        yaw = max(-180.0, min(180.0, yaw))

        print(f"[CAMERA] 🎥 Gimbal → Pitch:{pitch}° Yaw:{yaw}° Roll:{roll}°")

        # MAV_CMD_DO_MOUNT_CONTROL
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
            0,
            pitch,   # param1: pitch
            roll,    # param2: roll
            yaw,     # param3: yaw
            0, 0, 0,
            mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
        )

        with self._lock:
            self.gimbal_pitch = pitch
            self.gimbal_yaw = yaw

        if self.socketio:
            self.socketio.emit('gimbal_status', {
                'pitch': pitch, 'yaw': yaw, 'roll': roll
            })

        return True

    def look_down(self) -> bool:
        """Arahkan kamera ke bawah (straight down, nadir)."""
        return self.set_gimbal_angle(pitch=-90.0)

    def look_forward(self) -> bool:
        """Arahkan kamera ke depan."""
        return self.set_gimbal_angle(pitch=0.0)

    def stabilize_gimbal(self) -> bool:
        """Aktifkan mode stabilisasi gimbal (MAV_MOUNT_MODE_GPS_POINT)."""
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE,
            0,
            mavutil.mavlink.MAV_MOUNT_MODE_RC_TARGETING,  # mode
            1,   # stabilize roll
            1,   # stabilize pitch
            1,   # stabilize yaw
            0, 0, 0
        )
        print("[CAMERA] 🎯 Gimbal stabilization aktif")
        return True

    # ─── Foto & Rekam Video ──────────────────────────────────

    def take_photo(self, storage_id: int = 1) -> bool:
        """
        Ambil foto.

        Args:
            storage_id: ID storage (1 = SD card internal)
        """
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_IMAGE_START_CAPTURE,
            0,
            0,           # interval (0 = sekali)
            1,           # total images (1 = satu foto)
            storage_id,
            0, 0, 0, 0
        )

        with self._lock:
            self.photo_count += 1
            count = self.photo_count

        print(f"[CAMERA] 📸 Foto #{count} diambil!")

        if self.socketio:
            self.socketio.emit('camera_event', {
                'event': 'photo_taken',
                'count': count
            })

        return True

    def start_recording(self) -> bool:
        """Mulai rekam video."""
        if self.is_recording:
            print("[CAMERA] Sudah merekam!")
            return True

        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_VIDEO_START_CAPTURE,
            0,
            0, 0, 0, 0, 0, 0, 0
        )

        self.is_recording = True
        print("[CAMERA] 🔴 Rekaman video dimulai")

        if self.socketio:
            self.socketio.emit('camera_event', {
                'event': 'recording_started',
                'is_recording': True
            })

        return True

    def stop_recording(self) -> bool:
        """Stop rekam video."""
        if not self.is_recording:
            return True

        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_VIDEO_STOP_CAPTURE,
            0, 0, 0, 0, 0, 0, 0, 0
        )

        self.is_recording = False
        print("[CAMERA] ⏹ Rekaman video dihentikan")

        if self.socketio:
            self.socketio.emit('camera_event', {
                'event': 'recording_stopped',
                'is_recording': False
            })

        return True

    # ─── Stream Info ─────────────────────────────────────────

    def get_stream_info(self) -> dict:
        """
        Minta info video stream dari kamera.
        Untuk Gazebo SITL: stream biasanya di udp://127.0.0.1:5600 (GStreamer).
        """
        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION,
            0,
            0,   # stream_id (0 = all)
            0, 0, 0, 0, 0, 0
        )

        msg = self.connection.recv_match(type='VIDEO_STREAM_INFORMATION', blocking=True, timeout=3)
        if msg:
            info = {
                'stream_id': msg.stream_id,
                'uri': msg.uri,
                'framerate': msg.framerate,
                'resolution_h': msg.resolution_h,
                'resolution_v': msg.resolution_v,
                'bitrate': msg.bitrate
            }
            print(f"[CAMERA] Stream info: {info}")
            return info

        # Default SITL stream URI
        print("[CAMERA] Tidak ada info stream — default SITL URI")
        return {
            'stream_id': 1,
            'uri': 'udp://127.0.0.1:5600',  # Default Gazebo camera stream
            'note': 'Gunakan GStreamer: gst-launch-1.0 udpsrc port=5600 ...'
        }

    def monitor_camera_feedback(self):
        """Monitor feedback kamera (CAMERA_IMAGE_CAPTURED) di background."""
        while True:
            msg = self.connection.recv_match(type='CAMERA_IMAGE_CAPTURED', blocking=True, timeout=5)
            if msg:
                print(f"[CAMERA] 📷 Foto tersimpan: lat={msg.lat/1e7:.5f}, lng={msg.lon/1e7:.5f}")
                if self.socketio:
                    self.socketio.emit('photo_captured', {
                        'lat': msg.lat / 1e7,
                        'lng': msg.lon / 1e7,
                        'alt': msg.alt / 1000.0,
                        'image_index': msg.image_index,
                        'file_url': msg.file_url if hasattr(msg, 'file_url') else ''
                    })
            time.sleep(0.2)