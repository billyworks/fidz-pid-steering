import csv
import math
import os
import struct
from datetime import datetime

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float32, Float32MultiArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

qos = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE
)

try:
    import pandas as pd
    PANDAS_AVAILABLE = True
except ImportError:
    PANDAS_AVAILABLE = False

try:
    import can
    CAN_AVAILABLE = True
except ImportError:
    CAN_AVAILABLE = False

# Titik referensi geometri belokan (Sudut Dalam Antar-Pelurusan = 60.0 deg)
REFERENCE_WAYPOINTS_GEO = [
    ("WP1", -7.766950, 110.375260),  # Start Lurus
    ("WP2", -7.767180, 110.375060),  # Masuk Tikungan
    ("WP3", -7.767300, 110.374980),  # Puncak Tikungan / Apex
    ("WP4", -7.767339, 110.375166),  # Keluar Tikungan
    ("WP5", -7.767401, 110.375496),  # Arah Finish Lurus (panjang diatur oleh exit_straight_len_m)
]


class TurnPathController(Node):
    def __init__(self):
        super().__init__('turn_path_controller')

        # Parameter ROS 2 untuk label pengujian, format log, & dimensi lintasan (meter)
        self.declare_parameter('method_label', 'PID_FIDZ')
        self.declare_parameter('log_format', 'both')
        self.declare_parameter('log_dir', 'logs')
        self.declare_parameter('cte_tolerance_m', 0.50)
        self.declare_parameter('path_scale', 1.0)
        self.declare_parameter('exit_straight_len_m', 15.0)  # Jarak WP4 -> WP5 dalam meter
        self.declare_parameter('turn_direction', 'left')
        self.declare_parameter('init_heading_dist', 5.0)
        self.declare_parameter('lookahead_dist', 3.0)

        # Parameter ROS 2 untuk konfigurasi CAN Bus
        self.declare_parameter('enable_can', True)
        self.declare_parameter('can_interface', 'socketcan')
        self.declare_parameter('can_channel', 'can1')
        self.declare_parameter('can_id', 0x120)
        self.declare_parameter('can_feedback_id', 0x121)

        self.method_label = self.get_parameter('method_label').get_parameter_value().string_value
        self.log_format = self.get_parameter('log_format').get_parameter_value().string_value.lower()
        self.log_dir = self.get_parameter('log_dir').get_parameter_value().string_value
        self.cte_tolerance_m = self.get_parameter('cte_tolerance_m').get_parameter_value().double_value
        self.path_scale = self.get_parameter('path_scale').get_parameter_value().double_value
        self.exit_straight_len_m = self.get_parameter('exit_straight_len_m').get_parameter_value().double_value
        self.turn_direction = self.get_parameter('turn_direction').get_parameter_value().string_value.lower()
        self.init_heading_dist = self.get_parameter('init_heading_dist').get_parameter_value().double_value
        self.lookahead_dist = self.get_parameter('lookahead_dist').get_parameter_value().double_value

        self.enable_can = self.get_parameter('enable_can').get_parameter_value().bool_value
        self.can_interface = self.get_parameter('can_interface').get_parameter_value().string_value
        self.can_channel = self.get_parameter('can_channel').get_parameter_value().string_value
        self.can_id = self.get_parameter('can_id').get_parameter_value().integer_value
        self.can_feedback_id = self.get_parameter('can_feedback_id').get_parameter_value().integer_value

        # State Telemetri Sudut Kemudi dari ESP32
        self.steer_setpoint_deg = 0.0
        self.steer_actual_deg = 0.0

        # Inisialisasi CAN Bus
        self.can_bus = None
        self.alive_counter = 0
        self.setup_can()

        # Publisher & Subscriber ROS 2
        self.gnss_sub = self.create_subscription(NavSatFix, '/gnss/fix', self.gnss_callback, qos)
        self.steer_pub = self.create_publisher(Float32, '/steering_cmd', 10)
        self.cte_pub = self.create_publisher(Float32, '/cross_track_error', 10)
        self.steer_telem_pub = self.create_publisher(Float32MultiArray, '/steering_telemetry', 10)

        self.ref_path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.driven_path_pub = self.create_publisher(Path, '/driven_path', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/vehicle_pose', 10)

        # Timer 100 Hz untuk membaca feedback CAN dari ESP32 (ID 0x121)
        self.can_rx_timer = self.create_timer(0.01, self.poll_can_feedback)

        self.driven_path_msg = Path()
        self.driven_path_msg.header.frame_id = 'map'

        # Parameter Kendaraan & Kontroler (Pure Pursuit)
        self.wheelbase = 2.74
        self.max_road_wheel_deg = 36.0

        # State Kendaraan & Referensi Frame Lokal
        self.lat_origin = None
        self.lon_origin = None
        self.initial_heading = 0.0
        self.heading_initialized = False

        self.vehicle_state = "WAITING_FOR_GNSS"
        self.phase_progress_pct = 0.0
        self.overall_progress_pct = 0.0

        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.current_heading = 0.0
        self.EARTH_RADIUS = 6378137.0

        # Generate Lintasan Setpoint Belokan 60 Derajat (WP1 - WP5)
        (
            self.path,
            self.waypoints_local,
            self.cum_dist,
            self.s_start_turn,
            self.s_end_turn,
            self.total_path_len
        ) = self.generate_turn_path(step_m=0.5)
        self.current_target_index = 0
        self.closest_path_index = 0
        self.cte_history = []

        # Setup Data Logger
        self.start_time = self.get_clock().now().nanoseconds / 1e9
        self.setup_logger()

        direction_str = "KANAN (-Y)" if self.turn_direction == 'right' else "KIRI (+Y)"
        exit_len_actual = self.total_path_len - self.s_end_turn
        self.get_logger().info(
            f"Turn Path Controller 60 deg aktif [{self.method_label}] ({direction_str}, skala {self.path_scale:.2f}x) | "
            f"Total: {self.total_path_len:.1f}m | Tikungan: {self.s_start_turn:.1f}m -> {self.s_end_turn:.1f}m | "
            f"Pelurusan WP4-WP5: {exit_len_actual:.1f}m"
        )
        self.get_logger().info(f"Log telemetri disimpan di: {self.csv_path}")

    @staticmethod
    def _clamp_pct(value):
        return max(0.0, min(100.0, value))

    def set_state(self, new_state, detail=""):
        if self.vehicle_state != new_state:
            self.vehicle_state = new_state
            suffix = f" | {detail}" if detail else ""
            self.get_logger().info(f"[STATE -> {self.vehicle_state}]{suffix}")

    def compute_cte_and_closest_index(self):
        min_dist = float('inf')
        signed_cte = 0.0
        closest_idx = self.closest_path_index

        for i in range(self.closest_path_index, len(self.path) - 1):
            ax, ay = self.path[i]
            bx, by = self.path[i + 1]
            dx, dy = bx - ax, by - ay
            len_sq = dx * dx + dy * dy
            if len_sq == 0.0:
                continue

            px, py = self.current_x - ax, self.current_y - ay
            t = max(0.0, min(1.0, (px * dx + py * dy) / len_sq))
            cx, cy = ax + t * dx, ay + t * dy
            dist = math.hypot(self.current_x - cx, self.current_y - cy)

            if dist < min_dist:
                min_dist = dist
                cross = dx * py - dy * px
                signed_cte = dist if cross < 0.0 else -dist
                closest_idx = i
            elif dist > min_dist + 3.0:
                break

        self.closest_path_index = closest_idx
        return signed_cte, closest_idx

    def update_navigation_state(self):
        direction_str = "KANAN (-Y)" if self.turn_direction == 'right' else "KIRI (+Y)"
        s_now = self.cum_dist[self.closest_path_index]

        if self.total_path_len > 0:
            self.overall_progress_pct = self._clamp_pct((s_now / self.total_path_len) * 100.0)
        else:
            self.overall_progress_pct = 100.0

        if self.closest_path_index >= len(self.path) - 2:
            self.phase_progress_pct = 100.0
            self.overall_progress_pct = 100.0
            self.set_state(
                "PATH_COMPLETED",
                f"Lintasan skenario 60 deg selesai 100% (X: {self.current_x:.1f}m, Y: {self.current_y:.2f}m)"
            )
        elif s_now < self.s_start_turn:
            self.phase_progress_pct = (
                self._clamp_pct((s_now / self.s_start_turn) * 100.0)
                if self.s_start_turn > 0 else 100.0
            )
            self.set_state(
                "MOVING_FORWARD_INITIAL",
                f"Melaju lurus di jalur awal ({s_now:.1f}m / {self.s_start_turn:.1f}m)"
            )
        elif s_now < self.s_end_turn:
            turn_span = self.s_end_turn - self.s_start_turn
            self.phase_progress_pct = (
                self._clamp_pct(((s_now - self.s_start_turn) / turn_span) * 100.0)
                if turn_span > 0 else 100.0
            )
            self.set_state(
                "TURNING",
                f"Memulai belokan 60 deg ke {direction_str} ({s_now:.1f}m -> {self.s_end_turn:.1f}m)"
            )
        else:
            exit_span = self.total_path_len - self.s_end_turn
            self.phase_progress_pct = (
                self._clamp_pct(((s_now - self.s_end_turn) / exit_span) * 100.0)
                if exit_span > 0 else 100.0
            )
            self.set_state(
                "MOVING_FORWARD_FINAL",
                f"Belokan selesai, melaju lurus di jalur tujuan ({s_now:.1f}m / {self.total_path_len:.1f}m)"
            )

    def setup_can(self):
        if not self.enable_can:
            self.get_logger().info("Pengiriman CAN Bus dinonaktifkan (enable_can=False).")
            return
        if not CAN_AVAILABLE:
            self.get_logger().error("Library 'python-can' belum terpasang!")
            return
        try:
            self.can_bus = can.interface.Bus(
                channel=self.can_channel,
                interface=self.can_interface
            )
            self.get_logger().info(
                f"Terhubung ke CAN Bus: {self.can_channel} | TX ID: {hex(self.can_id)}, RX ID: {hex(self.can_feedback_id)}"
            )
        except Exception as e:
            self.get_logger().error(f"Gagal membuka koneksi CAN Bus ({self.can_channel}): {e}")
            self.can_bus = None

    def poll_can_feedback(self):
        if self.can_bus is None:
            return
        while True:
            msg = self.can_bus.recv(timeout=0.0)
            if msg is None:
                break
            if msg.arbitration_id == self.can_feedback_id and not msg.is_extended_id and len(msg.data) == 8:
                sp_deg, act_deg = struct.unpack('<ff', msg.data)
                self.steer_setpoint_deg = float(sp_deg)
                self.steer_actual_deg = float(act_deg)

                telem_msg = Float32MultiArray()
                telem_msg.data = [self.steer_setpoint_deg, self.steer_actual_deg]
                self.steer_telem_pub.publish(telem_msg)

    def send_steering_can(self, normalized_steering):
        if self.can_bus is None:
            return
        norm_clamped = max(-1.0, min(1.0, normalized_steering))
        steering_scaled = int(round(norm_clamped * 10000.0))

        payload = struct.pack('<hBB4x', steering_scaled, 1, self.alive_counter)
        self.alive_counter = (self.alive_counter + 1) % 256

        msg = can.Message(arbitration_id=self.can_id, data=payload, is_extended_id=False)
        try:
            self.can_bus.send(msg)
        except can.CanError as e:
            self.get_logger().warning(f"Gagal mengirim frame CAN: {e}")

    def close_can(self):
        if self.can_bus is not None:
            try:
                neutral_payload = struct.pack('<hBB4x', 0, 0, self.alive_counter)
                neutral_msg = can.Message(arbitration_id=self.can_id, data=neutral_payload, is_extended_id=False)
                self.can_bus.send(neutral_msg)
            except Exception:
                pass
            self.can_bus.shutdown()
            self.get_logger().info("Koneksi CAN Bus ditutup dengan aman.")

    def setup_logger(self):
        os.makedirs(self.log_dir, exist_ok=True)
        timestamp_str = datetime.now().strftime('%Y%m%d_%H%M%S')
        base_filename = f"turn_path_60deg_{self.method_label}_{timestamp_str}"

        self.csv_path = os.path.join(self.log_dir, f"{base_filename}.csv")
        self.path_csv_path = os.path.join(self.log_dir, f"planned_path_60deg_{timestamp_str}.csv")
        self.xlsx_path = os.path.join(self.log_dir, f"{base_filename}.xlsx")

        with open(self.path_csv_path, mode='w', newline='', encoding='utf-8') as pf:
            pw = csv.writer(pf)
            pw.writerow(['planned_x_m', 'planned_y_m'])
            for px, py in self.path:
                pw.writerow([round(float(px), 4), round(float(py), 4)])

        self.csv_file = open(self.csv_path, mode='w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file)

        self.csv_writer.writerow([
            'timestamp', 'elapsed_sec', 'method_label', 'vehicle_state',
            'phase_progress_pct', 'overall_progress_pct',
            'latitude', 'longitude', 'current_x_m', 'current_y_m',
            'target_x_m', 'target_y_m', 'cte_m', 'abs_cte_m',
            'heading_deg', 'alpha_deg', 'road_wheel_cmd_deg',
            'normalized_steering', 'steer_setpoint_deg',
            'steer_actual_deg', 'steer_error_deg'
        ])
        self.csv_file.flush()

    def log_data(self, cte_m, target_x, target_y, alpha, steering_rad, normalized_steering):
        now_sec = self.get_clock().now().nanoseconds / 1e9
        elapsed_sec = now_sec - self.start_time
        timestamp_now = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        steer_err = self.steer_setpoint_deg - self.steer_actual_deg

        self.csv_writer.writerow([
            timestamp_now, round(elapsed_sec, 4), self.method_label, self.vehicle_state,
            round(self.phase_progress_pct, 2), round(self.overall_progress_pct, 2),
            self.current_lat, self.current_lon,
            round(self.current_x, 4), round(self.current_y, 4),
            round(target_x, 4), round(target_y, 4),
            round(cte_m, 4), round(abs(cte_m), 4),
            round(math.degrees(self.current_heading), 3),
            round(math.degrees(alpha), 3),
            round(math.degrees(steering_rad), 3),
            round(normalized_steering, 4),
            round(self.steer_setpoint_deg, 2),
            round(self.steer_actual_deg, 2),
            round(steer_err, 2)
        ])
        self.csv_file.flush()

    def save_and_close_log(self):
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
            self.get_logger().info(f"File CSV telemetri disimpan: {self.csv_path}")

        if self.log_format in ('xlsx', 'both'):
            if PANDAS_AVAILABLE:
                try:
                    df_telem = pd.read_csv(self.csv_path)
                    df_path = pd.read_csv(self.path_csv_path)
                    with pd.ExcelWriter(self.xlsx_path, engine='openpyxl') as writer:
                        df_telem.to_excel(writer, index=False, sheet_name='Telemetry_Log')
                        df_path.to_excel(writer, index=False, sheet_name='Planned_Path')
                    self.get_logger().info(f"File XLSX diekspor: {self.xlsx_path}")
                    if self.log_format == 'xlsx':
                        if os.path.exists(self.csv_path):
                            os.remove(self.csv_path)
                        if os.path.exists(self.path_csv_path):
                            os.remove(self.path_csv_path)
                except Exception as e:
                    self.get_logger().error(f"Gagal mengonversi ke XLSX: {e}")

        if self.cte_history:
            arr = np.array(self.cte_history, dtype=float)
            rmse_cte = float(np.sqrt(np.mean(arr ** 2)))
            mae_cte = float(np.mean(np.abs(arr)))
            max_cte = float(np.max(np.abs(arr)))
            acc_pct = float(np.mean(np.abs(arr) <= self.cte_tolerance_m) * 100.0)
            self.get_logger().info(
                f"\n==================== REKAP EVALUASI 60 DEG [{self.method_label}] ====================\n"
                f"Total Sampel GNSS     : {len(arr)} titik\n"
                f"RMSE CTE              : {rmse_cte:.4f} meter\n"
                f"MAE CTE               : {mae_cte:.4f} meter\n"
                f"Max |CTE|             : {max_cte:.4f} meter\n"
                f"Akurasi (<= {self.cte_tolerance_m:.2f}m)    : {acc_pct:.2f} %\n"
                f"===================================================================================="
            )

    def generate_turn_path(self, step_m=0.5):
        """
        Membentuk lintasan belokan 5-waypoint (WP1 - WP5) sudut dalam 60.0 derajat
        dengan panjang pelurusan akhir WP4 -> WP5 sesuai parameter exit_straight_len_m.
        """
        lat0, lon0 = REFERENCE_WAYPOINTS_GEO[0][1], REFERENCE_WAYPOINTS_GEO[0][2]
        lat0_rad = math.radians(lat0)
        enu_pts = []
        for _, lat, lon in REFERENCE_WAYPOINTS_GEO:
            ex = self.EARTH_RADIUS * math.radians(lon - lon0) * math.cos(lat0_rad)
            ey = self.EARTH_RADIUS * math.radians(lat - lat0)
            enu_pts.append((ex, ey))

        psi_entry = math.atan2(enu_pts[1][1] - enu_pts[0][1], enu_pts[1][0] - enu_pts[0][0])
        cos_p = math.cos(psi_entry)
        sin_p = math.sin(psi_entry)
        sign_y = -1.0 if self.turn_direction == 'right' else 1.0

        wps = []
        for ex, ey in enu_pts:
            x_loc = (ex * cos_p + ey * sin_p) * self.path_scale
            y_loc = (-ex * sin_p + ey * cos_p) * self.path_scale * sign_y
            wps.append((x_loc, y_loc))

        wp1, wp2, wp3, wp4, wp5_raw = wps

        # Atur jarak WP4 -> WP5 tepat sebesar exit_straight_len_m (dalam meter)
        dx_out = wp5_raw[0] - wp4[0]
        dy_out = wp5_raw[1] - wp4[1]
        norm_out = math.hypot(dx_out, dy_out)
        if norm_out > 1e-6:
            wp5 = (
                wp4[0] + (dx_out / norm_out) * self.exit_straight_len_m,
                wp4[1] + (dy_out / norm_out) * self.exit_straight_len_m
            )
        else:
            wp5 = wp5_raw

        wps[4] = wp5
        path_pts = []

        # Segmen 1: Masuk Lurus (WP1 -> WP2)
        n1 = max(2, int(math.hypot(wp2[0] - wp1[0], wp2[1] - wp1[1]) / step_m))
        for t in np.linspace(0.0, 1.0, n1, endpoint=False):
            path_pts.append((
                wp1[0] + t * (wp2[0] - wp1[0]),
                wp1[1] + t * (wp2[1] - wp1[1])
            ))
        idx_start_turn = len(path_pts)

        # Segmen 2: Tikungan Kurva Bezier Kuadratik (WP2 -> WP3 -> WP4)
        est_turn_len = (
            math.hypot(wp3[0] - wp2[0], wp3[1] - wp2[1])
            + math.hypot(wp4[0] - wp3[0], wp4[1] - wp3[1])
        )
        n2 = max(12, int(est_turn_len / step_m))
        for t in np.linspace(0.0, 1.0, n2, endpoint=False):
            bx = ((1.0 - t) ** 2) * wp2[0] + 2.0 * (1.0 - t) * t * wp3[0] + (t ** 2) * wp4[0]
            by = ((1.0 - t) ** 2) * wp2[1] + 2.0 * (1.0 - t) * t * wp3[1] + (t ** 2) * wp4[1]
            path_pts.append((bx, by))
        idx_end_turn = len(path_pts)

        # Segmen 3: Pelurusan Keluar (WP4 -> WP5 sepanjang exit_straight_len_m)
        n3 = max(2, int(math.hypot(wp5[0] - wp4[0], wp5[1] - wp4[1]) / step_m))
        for t in np.linspace(0.0, 1.0, n3):
            path_pts.append((
                wp4[0] + t * (wp5[0] - wp4[0]),
                wp4[1] + t * (wp5[1] - wp4[1])
            ))

        cum_dist = [0.0]
        for i in range(1, len(path_pts)):
            ds = math.hypot(
                path_pts[i][0] - path_pts[i - 1][0],
                path_pts[i][1] - path_pts[i - 1][1]
            )
            cum_dist.append(cum_dist[-1] + ds)

        s_start_turn = cum_dist[idx_start_turn]
        s_end_turn = cum_dist[idx_end_turn]
        total_len = cum_dist[-1]

        return path_pts, wps, cum_dist, s_start_turn, s_end_turn, total_len

    def gnss_to_enu(self, lat, lon):
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        lat_ori_rad = math.radians(self.lat_origin)
        lon_ori_rad = math.radians(self.lon_origin)

        enu_x = self.EARTH_RADIUS * (lon_rad - lon_ori_rad) * math.cos(lat_ori_rad)
        enu_y = self.EARTH_RADIUS * (lat_rad - lat_ori_rad)
        return enu_x, enu_y

    def enu_to_vehicle_frame(self, enu_x, enu_y):
        cos_psi = math.cos(self.initial_heading)
        sin_psi = math.sin(self.initial_heading)

        x_local = enu_x * cos_psi + enu_y * sin_psi
        y_local = -enu_x * sin_psi + enu_y * cos_psi
        return x_local, y_local

    def gnss_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude

        if self.lat_origin is None:
            self.lat_origin = msg.latitude
            self.lon_origin = msg.longitude
            self.phase_progress_pct = 0.0
            self.overall_progress_pct = 0.0
            self.set_state(
                "CALIBRATING_HEADING",
                f"Origin GNSS dikunci ({self.lat_origin:.6f}, {self.lon_origin:.6f}). Menahan kemudi 0 deg."
            )
            return

        enu_x, enu_y = self.gnss_to_enu(msg.latitude, msg.longitude)

        if not self.heading_initialized:
            moved_dist = math.hypot(enu_x, enu_y)
            self.phase_progress_pct = (
                self._clamp_pct((moved_dist / self.init_heading_dist) * 100.0)
                if self.init_heading_dist > 0 else 100.0
            )
            if moved_dist < self.init_heading_dist:
                self.get_logger().info(
                    f"[{self.vehicle_state}] Kalibrasi: {self.phase_progress_pct:.1f}% "
                    f"({moved_dist:.2f}m / {self.init_heading_dist:.2f}m)",
                    throttle_duration_sec=1.0
                )
                self.send_steering_can(0.0)
                neutral_msg = Float32()
                neutral_msg.data = 0.0
                self.steer_pub.publish(neutral_msg)
                return

            self.initial_heading = math.atan2(enu_y, enu_x)
            self.heading_initialized = True
            self.current_x, self.current_y = self.enu_to_vehicle_frame(enu_x, enu_y)
            self.prev_x = self.current_x
            self.prev_y = self.current_y
            self.current_heading = 0.0
            self.get_logger().info(
                f"Sumbu +X terkunci pada heading kompas: {math.degrees(self.initial_heading):.2f} deg"
            )
            self.calculate_and_publish_steering()
            return

        self.current_x, self.current_y = self.enu_to_vehicle_frame(enu_x, enu_y)

        dx = self.current_x - self.prev_x
        dy = self.current_y - self.prev_y
        if math.hypot(dx, dy) > 0.1:
            self.current_heading = math.atan2(dy, dx)
            self.prev_x = self.current_x
            self.prev_y = self.current_y

        self.calculate_and_publish_steering()

    def get_lookahead_point(self, closest_idx):
        start_idx = max(self.current_target_index, closest_idx)
        for i in range(start_idx, len(self.path)):
            pt_x, pt_y = self.path[i]
            dist = math.hypot(pt_x - self.current_x, pt_y - self.current_y)
            if dist >= self.lookahead_dist:
                self.current_target_index = i
                return pt_x, pt_y

        self.current_target_index = len(self.path) - 1
        return self.path[-1]

    def calculate_and_publish_steering(self):
        cte_m, closest_idx = self.compute_cte_and_closest_index()
        self.cte_history.append(cte_m)
        self.update_navigation_state()

        target_x, target_y = self.get_lookahead_point(closest_idx)

        raw_alpha = math.atan2(target_y - self.current_y, target_x - self.current_x) - self.current_heading
        alpha = math.atan2(math.sin(raw_alpha), math.cos(raw_alpha))

        steering_rad = math.atan2(2.0 * self.wheelbase * math.sin(alpha), self.lookahead_dist)
        road_wheel_deg = math.degrees(steering_rad)

        normalized_steering = (road_wheel_deg / self.max_road_wheel_deg) * -1.0
        normalized_steering = max(-1.0, min(1.0, normalized_steering))

        if self.vehicle_state == "PATH_COMPLETED":
            normalized_steering = 0.0

        self.get_logger().info(
            f"[{self.vehicle_state} - {self.phase_progress_pct:.1f}%] "
            f"Pos: ({self.current_x:.2f}m, {self.current_y:.2f}m) | CTE: {cte_m:+.3f}m | "
            f"Steer SP: {self.steer_setpoint_deg:.1f} deg | Act: {self.steer_actual_deg:.1f} deg",
            throttle_duration_sec=1.0
        )

        self.send_steering_can(normalized_steering)

        msg = Float32()
        msg.data = float(normalized_steering)
        self.steer_pub.publish(msg)

        cte_msg = Float32()
        cte_msg.data = float(cte_m)
        self.cte_pub.publish(cte_msg)

        self.log_data(cte_m, target_x, target_y, alpha, steering_rad, normalized_steering)
        self.publish_visualization()

    def publish_visualization(self):
        now_stamp = self.get_clock().now().to_msg()

        ref_msg = Path()
        ref_msg.header.stamp = now_stamp
        ref_msg.header.frame_id = 'map'
        for x, y in self.path:
            p = PoseStamped()
            p.header = ref_msg.header
            p.pose.position.x = float(x)
            p.pose.position.y = float(y)
            p.pose.orientation.w = 1.0
            ref_msg.poses.append(p)
        self.ref_path_pub.publish(ref_msg)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = now_stamp
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x = float(self.current_x)
        pose_msg.pose.position.y = float(self.current_y)
        pose_msg.pose.orientation.z = math.sin(self.current_heading / 2.0)
        pose_msg.pose.orientation.w = math.cos(self.current_heading / 2.0)
        self.pose_pub.publish(pose_msg)

        self.driven_path_msg.header.stamp = now_stamp
        self.driven_path_msg.poses.append(pose_msg)
        self.driven_path_pub.publish(self.driven_path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TurnPathController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_can()
        node.save_and_close_log()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()