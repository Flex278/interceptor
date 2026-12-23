"""Петля перехвата: Калман -> LOS-rate -> PN -> velocity setpoint -> таран.

Машина состояний (см. README):
    TAKEOFF -> LOCK (непрерывный радар-подход по bearing/elev: скорость
    min(дальность, radar_v_approach) — быстро на подлёте, медленно у цели,
    чтобы камера успела взять её; >=lock_frames кадров -> STRIKE;
    дальность < lock_lost_range без захвата камерой -> REATTACK)
    -> STRIKE (PN) -> TERMINAL (bbox>0.35H, кроссфейд PN камеры -> истинный
    курс по радару) -> FINAL (r<=final_dist: таран по истинному курсу:
    v = v_ц + final_close_speed*u_ЛВ, оценка v_ц = v_self + v_rel по радару,
    модуль <= final_speed_max)
    -> HIT (контакт Gazebo «перехватчик-цель» ЛИБО gt_dist <= hit_gt_dist:
    глушим двигатели, оба борта падают) | CPA без контакта -> REATTACK
    (отход reattack_break_s, затем снова радар-подход).
    CAMERA_LOST: не «замираем», а продолжаем погоню по радарным
    bearing/elev (камера не нужна, чтобы догнать цель).

Честность: GT цели не входит в контур — только /interceptor/detections (bbox),
/interceptor/radar_range (+bearing/elev, GT+шум) и собственные состояния PX4.
GT-каналы /interceptor/gt_dist и контакты Gazebo — только метрика/событие HIT.
"""
from __future__ import annotations

import csv
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from std_msgs.msg import Float32, Float32MultiArray, String
from tf2_msgs.msg import TFMessage
from ros_gz_interfaces.msg import Contacts
from uav_msgs.msg import TargetDetection

from interceptor_demo.intercept_utils import (
    contact_between,
    lock_approach_speed,
    wrap_pi,
)
from interceptor_demo.pn_math import (
    BboxKalman4,
    accel_to_lat_vel,
    clamp_norm,
    collision_course_velocity,
    los_rate_from_px,
    ned_from_forward_right,
    pn_accel,
    rate_limit_step,
    roll_compensate_px,
    roll_from_quat,
    saturate,
    yaw_from_quat,
)

# Константы VehicleCommand (px4_msgs), как в uav_offboard.offboard_node
VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
VEHICLE_CMD_DO_SET_MODE = 176
ARMING_ACTION_ARM = 1
ARMING_ACTION_DISARM = 0
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
NAV_STATE_OFFBOARD = 14          # vehicle_status_s::NAVIGATION_STATE_OFFBOARD

NAN = float('nan')


def px4_qos() -> QoSProfile:
    """QoS-профиль топиков px4_msgs (Best Effort + VOLATILE)."""
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )


class SeekNode(Node):
    """Автомат перехвата: камера + радар -> PN -> velocity setpoints."""

    def __init__(self) -> None:
        super().__init__('interceptor_seek')
        self.declare_parameter('fmu_prefix', '')
        self.declare_parameter('detections_topic', '/interceptor/detections')
        self.declare_parameter('radar_topic', '/interceptor/radar_range')
        self.declare_parameter('min_dist_topic', '/interceptor/min_dist')
        self.declare_parameter('radar_bearing_topic',
                               '/interceptor/radar_bearing')
        self.declare_parameter('radar_elev_topic', '/interceptor/radar_elev')
        # GT-каналы (только метрика HIT, не контур):
        self.declare_parameter('gt_dist_topic', '/interceptor/gt_dist')
        self.declare_parameter('contacts_topic', '/world/interceptor/contact')
        self.declare_parameter('self_model_prefix', 'x500_depth_0')
        self.declare_parameter('target_model_prefix', 'x500_1')
        self.declare_parameter('hit_gt_dist', 1.0)
        # GT-поза перехватчика (ENU, PosePublisher) — высотный контур.
        self.declare_parameter('self_gt_topic', '/model/x500_depth_0/pose')
        self.declare_parameter('radar_v_approach', 8.0)
        self.declare_parameter('lock_lost_range', 6.0)
        self.declare_parameter('reattack_break_s', 2.0)
        self.declare_parameter('vz_max', 3.0)
        self.declare_parameter('terminal_dist', 25.0)
        self.declare_parameter('final_close_speed', 4.0)
        self.declare_parameter('terminal_close_speed', 8.0)
        self.declare_parameter('final_speed_max', 16.0)
        self.declare_parameter('cpa_max_range', 40.0)
        self.declare_parameter('state_topic', '/interceptor/state')
        self.declare_parameter('log_dir', '/tmp/interceptor_logs')
        self.declare_parameter('fx', 465.74)
        self.declare_parameter('img_w', 640)
        self.declare_parameter('img_h', 360)
        self.declare_parameter('n_pn', 4.0)
        self.declare_parameter('k_v', 1.5)
        self.declare_parameter('v_closing_tau', 0.3)
        self.declare_parameter('los_rate_tau', 0.5)
        self.declare_parameter('ang_rate_tau', 0.12)   # EMA радарных углов, с
        self.declare_parameter('base_speed', 6.0)
        self.declare_parameter('a_max', 10.0)
        self.declare_parameter('v_max', 12.0)
        self.declare_parameter('loop_hz', 30.0)
        self.declare_parameter('lock_frames', 5)
        self.declare_parameter('lost_frames', 5)
        self.declare_parameter('takeoff_alt', 20.0)
        self.declare_parameter('takeoff_speed', 2.0)
        self.declare_parameter('bbox_terminal_frac', 0.35)
        self.declare_parameter('crossfade_time', 0.5)
        self.declare_parameter('final_dist', 12.0)
        self.declare_parameter('cpa_confirm_time', 1.0)
        self.declare_parameter('engage_delay', 1.0)
        self.declare_parameter('camera_hz', 10.8)
        self.declare_parameter('csv_period', 0.25)     # период строк CSV, с

        p = self.get_parameter
        self._prefix = str(p('fmu_prefix').value)
        self._fx = float(p('fx').value)
        self._img_h = int(p('img_h').value)
        self._n_pn = float(p('n_pn').value)
        self._k_v = float(p('k_v').value)
        self._vc_tau = float(p('v_closing_tau').value)
        self._los_tau = float(p('los_rate_tau').value)
        self._ang_tau = float(p('ang_rate_tau').value)
        self._base_speed = float(p('base_speed').value)
        self._a_max = float(p('a_max').value)
        self._v_max = float(p('v_max').value)
        self._loop_dt = 1.0 / float(p('loop_hz').value)
        self._lock_need = int(p('lock_frames').value)
        self._lost_need = int(p('lost_frames').value)
        self._takeoff_alt = float(p('takeoff_alt').value)
        self._takeoff_speed = float(p('takeoff_speed').value)
        self._bbox_frac = float(p('bbox_terminal_frac').value)
        self._crossfade = float(p('crossfade_time').value)
        self._final_dist = float(p('final_dist').value)
        self._hit_gt_dist = float(p('hit_gt_dist').value)
        self._cpa_time = float(p('cpa_confirm_time').value)
        self._down = False          # падение: блокирует повторный ARM в _tick
        self._down_t: float | None = None
        self._t_offboard: float | None = None
        self._v_approach = float(p('radar_v_approach').value)
        self._lock_lost = float(p('lock_lost_range').value)
        self._break_s = float(p('reattack_break_s').value)
        self._vz_max = float(p('vz_max').value)
        self._terminal_dist = float(p('terminal_dist').value)
        self._final_close = float(p('final_close_speed').value)
        self._terminal_close = float(p('terminal_close_speed').value)
        self._final_speed_max = float(p('final_speed_max').value)
        self._cpa_max_range = float(p('cpa_max_range').value)
        self._self_model = str(p('self_model_prefix').value)
        self._target_model = str(p('target_model_prefix').value)
        self._engage_delay = float(p('engage_delay').value)
        self._cam_period = 1.0 / float(p('camera_hz').value)
        self._csv_period = float(p('csv_period').value)
        self._csv_next = 0.0

        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,

        # --- Оценки состояния ---
        self._kf = BboxKalman4(q_accel=900.0, r_meas=25.0)
        self._det_t: float | None = None
        self._bbox_w = 0.0
        self._bbox_h = 0.0
        self._lock_streak = 0
        self._lost_streak = 0
        self._cam_lost = False
        self._los_yaw = 0.0          # EMA угловой скорости ЛВ по рысканию, rad/с
        self._los_pitch = 0.0        # EMA по тангажу, rad/с
        self._vc = float('nan')      # EMA скорости сближения, м/с
        self._roll = 0.0
        self._yaw = 0.0
        self._z = NAN                # высота NED перехватчика (z<0 в воздухе)
        # Горизонтальная скорость перехватчика (NED, EKF v_xy_valid):
        # нужна финальному тарану для оценки скорости цели (v_self + v_rel).
        self._vx = 0.0
        self._vy = 0.0
        # GT-высота перехватчика (ENU, из Gazebo): EKF-z в gz SITL дрейфует на
        # сотни метров -> высотный контур строим по GT-позе модели (как радар).
        self._gt_z = 0.0
        self._range: float | None = None
        self._range_prev: float | None = None
        self._range_t_prev: float | None = None
        self._range_rate = float('nan')
        # Радар с углами (radar-approach в LOCK): азимут/угол места цели.
        self._bearing: float | None = None
        self._elev: float | None = None
        self._ang_t: float | None = None      # время последнего угла (ROS)
        # Скорости вращения ЛВ по радарным углам (rad/s) — для PN в FINAL:
        # радар 30 Гц без EMA-лага камеры (τ=0.5 с на последних метрах
        # запаздывал на метры и давал промах 3-5 м).
        self._bearing_rate = 0.0
        self._elev_rate = 0.0
        self._cpa_accum = 0.0        # накопленное время роста дальности
        self._min_dist = float('inf')
        # Метрика HIT (в контур не входит): GT-дистанция без шума и
        # событие контакта Gazebo «перехватчик — цель».
        self._gt_dist: float | None = None
        self._gt_dist_t: float | None = None
        self._contact_hit = False

        # --- Автомат состояний ---
        self._state = 'TAKEOFF'
        self._alpha = 1.0            # вес PN-команды (кроссфейд в TERMINAL)
        self._attempts = 0
        # Ретраи ввода в offboard (см. target_mission_node): ARM и
        # DO_SET_MODE повторяются до подтверждения по vehicle_status.
        self._arm_cmd_t: float | None = None
        self._mode_cmd_t: float | None = None
        self._arm_logged = False
        self._mode_logged = False
        self._offboard_logged = False
        self._is_armed = False
        self._in_offboard = False
        # Последняя команда (NED vx, vy, vz, yaw) — база rate-limiting и
        # «удержания» при CAMERA_LOST / TERMINAL / FINAL.
        self._cmd = (0.0, 0.0, -0.3, 0.0)
        self._cmd_prev = (0.0, 0.0, -0.3, 0.0)
        self._t0: float | None = None
        self._st0: float | None = None          # таймер текущего состояния
        self._yaw_cmd = 0.0                     # командное рыскание (трекинг ЛВ)

        # --- ROS I/O ---
        qos = px4_qos()
        pre = self._prefix
        self._mode_pub = self.create_publisher(
            OffboardControlMode, f'{pre}/fmu/in/offboard_control_mode', qos)
        self._sp_pub = self.create_publisher(
            TrajectorySetpoint, f'{pre}/fmu/in/trajectory_setpoint', qos)
        self._cmd_pub = self.create_publisher(
            VehicleCommand, f'{pre}/fmu/in/vehicle_command', qos)
        self._state_pub = self.create_publisher(
            String, str(p('state_topic').value), 10)
        self._dbg_pub = self.create_publisher(
            Float32MultiArray, f'{pre}/dbg', 10)
        self.create_subscription(TargetDetection,
                                 str(p('detections_topic').value),
                                 self._on_detection, 10)
        self.create_subscription(Float32, str(p('radar_topic').value),
                                 self._on_range, 10)
        self.create_subscription(Float32, str(p('min_dist_topic').value),
                                 self._on_min_dist, 10)
        self.create_subscription(Float32, str(p('radar_bearing_topic').value),
                                 self._on_bearing, 10)
        self.create_subscription(Float32, str(p('radar_elev_topic').value),
                                 self._on_elev, 10)
        self.create_subscription(Float32, str(p('gt_dist_topic').value),
                                 self._on_gt_dist, 10)
        # Контакты Gazebo (gz.msgs.Contacts -> ros_gz_interfaces/Contacts):
        # физический таран «перехватчик — цель» = событие HIT.
        self.create_subscription(Contacts, str(p('contacts_topic').value),
                                 self._on_contact, 10)
        self.create_subscription(VehicleAttitude,
                                 f'{pre}/fmu/out/vehicle_attitude',
                                 self._on_attitude, qos)
        self.create_subscription(VehicleLocalPosition,
                                 f'{pre}/fmu/out/vehicle_local_position',
                                 self._on_local_pos, qos)
        self.create_subscription(VehicleStatus,
                                 f'{pre}/fmu/out/vehicle_status',
                                 self._on_status, qos)
        # GT-поза перехватчика (pose_bridge, ENU): единственный достоверный
        # источник высоты (EKF-z vehicle_local_position в gz SITL дрейфует).
        self.create_subscription(TFMessage,
                                 str(p('self_gt_topic').value),
                                 self._on_gt, 10)
        self.create_timer(self._loop_dt, self._tick)

        # --- CSV-лог (t, state, event, range, min_dist, оценки, команды) ---
        log_dir = str(p('log_dir').value)
        os.makedirs(log_dir, exist_ok=True)
        fname = os.path.join(
            log_dir, f'seek_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        self._csv = open(fname, 'w', newline='')          # noqa: SIM115
        self._csv_wr = csv.writer(self._csv)
        self._csv_wr.writerow(
            ['t', 'state', 'event', 'range', 'min_dist', 'los_yaw',
             'los_pitch', 'v_closing', 'vx', 'vy', 'vz', 'yaw', 'alpha',
             'gt_dist'])
        self.get_logger().info(
            f'SeekNode: лог {fname}, prefix={pre or "(корень)"}')

    # ================= callbacks =================

    def _stamp(self, stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _on_detection(self, msg: TargetDetection) -> None:
        """Кадр с bbox: шаг Калмана, компенсация крена, EMA угловых скоростей."""
        u = 0.5 * (msg.x_min + msg.x_max)
        v = 0.5 * (msg.y_min + msg.y_max)
        t = self._stamp(msg.header.stamp)
        dt = self._cam_period
        if self._det_t is not None:
            dt = min(0.5, max(0.005, t - self._det_t))
        self._det_t = t
        self._bbox_w = float(msg.x_max - msg.x_min)
        self._bbox_h = float(msg.y_max - msg.y_min)
        self._kf.step(u, v, dt)
        du_c, dv_c = roll_compensate_px(self._kf.pixel_velocity[0],
                                        self._kf.pixel_velocity[1], self._roll)
        w_yaw = los_rate_from_px(du_c, self._fx)
        w_pit = los_rate_from_px(dv_c, self._fx)
        a = self._ema_alpha(self._los_tau, dt)
        self._los_yaw += a * (w_yaw - self._los_yaw)
        self._los_pitch += a * (w_pit - self._los_pitch)
        self._lock_streak += 1
        self._lost_streak = 0
        if self._cam_lost:
            self._log_event('CAMERA_REACQUIRED')
            self._cam_lost = False

    def _on_range(self, msg: Float32) -> None:
        """«Радар»: EMA производной дальности -> скорость сближения Vc."""
        r = float(msg.data)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._range_prev is not None and self._range_t_prev is not None:
            dt = now - self._range_t_prev
            if dt > 1e-3:
                dr = (r - self._range_prev) / dt          # м/с, не м/тик!
                self._range_rate = dr if math.isnan(self._range_rate) else \
                    self._range_rate + 0.2 * (dr - self._range_rate)
        self._range_t_prev = now
        self._range_prev = r
        self._range = r
        vc = -self._range_rate
        self._vc = vc if math.isnan(self._vc) else \
            self._vc + 0.1 * (vc - self._vc)

    def _on_min_dist(self, msg: Float32) -> None:
        self._min_dist = float(msg.data)

    def _on_bearing(self, msg: Float32) -> None:
        b = float(msg.data)
        now = self._now()
        if self._bearing is not None and self._ang_t is not None:
            dt = now - self._ang_t
            if dt > 1e-3:
                d = wrap_pi(b - self._bearing) / dt
                a = self._ema_alpha(self._ang_tau, dt)
                self._bearing_rate += a * (d - self._bearing_rate)
        self._bearing = b
        self._ang_t = now

    def _on_elev(self, msg: Float32) -> None:
        e = float(msg.data)
        now = self._now()
        if self._elev is not None and self._ang_t is not None:
            dt = now - self._ang_t
            if dt > 1e-3:
                d = (e - self._elev) / dt
                a = self._ema_alpha(self._ang_tau, dt)
                self._elev_rate += a * (d - self._elev_rate)
        self._elev = e
        self._ang_t = now

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _angles_fresh(self) -> bool:
        """Радарные углы свежи (радар шлёт 30 Гц; 1.5 с — уверенный порог)."""
        return (self._ang_t is not None
                and (self._now() - self._ang_t) < 1.5)

    def _on_attitude(self, msg: VehicleAttitude) -> None:
        self._roll = roll_from_quat(msg.q)
        self._yaw = yaw_from_quat(msg.q)

    def _on_local_pos(self, msg: VehicleLocalPosition) -> None:
        self._z = float(msg.z)
        # vx/vy — скорость в NED; в gz SITL валидны по горизонтали (проверено
        # по .ulg: vx/vy совпадают с d(x)/dt, v_xy_valid=1).
        if bool(msg.v_xy_valid):
            self._vx = float(msg.vx)
            self._vy = float(msg.vy)

    def _on_gt(self, msg: TFMessage) -> None:
        """GT-поза модели перехватчика (ENU, мир Gazebo) -> высота."""
        for tr in msg.transforms:
            self._gt_z = float(tr.transform.translation.z)

    def _on_gt_dist(self, msg: Float32) -> None:
        """GT-дистанция без шума (метрика HIT, в контур не входит)."""
        self._gt_dist = float(msg.data)
        self._gt_dist_t = self._now()

    def _on_contact(self, msg: Contacts) -> None:
        """Контакт Gazebo: таран «перехватчик — цель» -> событие HIT."""
        pairs = [(c.collision1.name, c.collision2.name) for c in msg.contacts]
        if contact_between(pairs, self._self_model, self._target_model):
            if not self._contact_hit:
                self.get_logger().info(
                    'КОНТАКТ: таран перехватчика и цели (Gazebo Contacts)')
            self._contact_hit = True

    def _on_status(self, msg: VehicleStatus) -> None:
        self._is_armed = int(msg.arming_state) == \
            int(VehicleStatus.ARMING_STATE_ARMED)
        self._in_offboard = int(msg.nav_state) == NAV_STATE_OFFBOARD



    # ================= helpers =================

    @staticmethod
    def _ema_alpha(tau: float, dt: float) -> float:
        """Коэффициент EMA-фильтра по постоянной времени tau."""
        return dt / max(1e-3, tau)

    def _log_event(self, event: str) -> None:
        self.get_logger().info(
            f'[{self._state}] {event} r={self._fmt(self._range)} '
            f'min_dist={self._fmt(self._min_dist)} '
            f'gt_dist={self._fmt(self._gt_dist)}')
        self._csv_row(event)

    def _fmt(self, x) -> str:
        if x is None or (isinstance(x, float) and math.isnan(x)):
            return 'n/a'
        if isinstance(x, float) and math.isinf(x):
            return 'inf'
        return f'{x:.1f}'

    def _csv_row(self, event: str = '') -> None:
        self._csv_wr.writerow([
            f'{self.get_clock().now().nanoseconds * 1e-9:.3f}', self._state,
            event, self._range, self._min_dist,
            f'{self._los_yaw:.4f}', f'{self._los_pitch:.4f}',
            f'{self._vc:.2f}',
            f'{self._cmd[0]:.2f}', f'{self._cmd[1]:.2f}',
            f'{self._cmd[2]:.2f}', f'{self._cmd[3]:.2f}', f'{self._alpha:.2f}',
            f'{self._gt_dist:.2f}' if self._gt_dist is not None else '',
        ])
        self._csv.flush()

    def _ts(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _send_command(self, cmd: int, params: list[float]) -> None:
        m = VehicleCommand()
        m.timestamp = self._ts()
        m.command = cmd
        for i, val in enumerate(params[:7]):
            setattr(m, f'param{i + 1}', float(val))
        # target_system=0: адресация любой системе (см. target_mission_node).
        m.target_system = 0
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        self._cmd_pub.publish(m)

    def _publish_mode(self) -> None:
        m = OffboardControlMode()
        m.timestamp = self._ts()
        m.position = False
        m.velocity = True
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        self._mode_pub.publish(m)

    def _publish_setpoint(self, vx: float, vy: float, vz: float,
                          yaw: float) -> None:
        sp = TrajectorySetpoint()
        sp.timestamp = self._ts()
        sp.position = [NAN, NAN, NAN]
        sp.velocity = [vx, vy, vz]
        sp.acceleration = [NAN, NAN, NAN]
        sp.jerk = [NAN, NAN, NAN]
        sp.yaw = float(yaw)
        sp.yawspeed = NAN
        self._sp_pub.publish(sp)

    def _transition_state(self, new_state: str) -> None:
        self._state = new_state
        self._log_event(f'-> {new_state}')

    # ================= главный цикл =================

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t0 is None:
            self._t0 = now
        t = now - self._t0

        self._publish_mode()

        # Ввод в offboard: стрим setpoints -> ARM -> DO_SET_MODE(OFFBOARD),
        # обе команды ретраятся до подтверждения по vehicle_status.
        # После сбития (HIT -> DISARM) повторный ARM запрещён.
        if self._down:
            pass
        elif not self._is_armed:
            if self._arm_cmd_t is None or t - self._arm_cmd_t >= 1.0:
                self._send_command(VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                   [float(ARMING_ACTION_ARM)])
                self._arm_cmd_t = t
                if not self._arm_logged:
                    self._arm_logged = True
                    self.get_logger().info('Перехватчик: команда ARM отправлена')
        elif not self._down and not self._in_offboard:
            if self._mode_cmd_t is None or t - self._mode_cmd_t >= 1.0:
                self._send_command(VEHICLE_CMD_DO_SET_MODE,
                                   [1.0, float(PX4_CUSTOM_MAIN_MODE_OFFBOARD)])
                self._mode_cmd_t = t
                if not self._mode_logged:
                    self._mode_logged = True
                    self.get_logger().info(
                        'Перехватчик: режим OFFBOARD запрошен')
        if self._in_offboard and not self._offboard_logged:
            self._offboard_logged = True
            self._st0 = t
            self._t_offboard = t
            self._transition_state('TAKEOFF')
        if not self._in_offboard:
            self._publish_setpoint(*self._cmd)
            return

        # Потеря камеры: нет детекций дольше lost_frames периодов кадра.
        if self._det_t is not None and not self._cam_lost and \
                t - self._det_t > self._cam_period * self._lost_need:
            self._cam_lost = True
            self._lock_streak = 0
            self._kf.reset()
            self._log_event('CAMERA_LOST')

        hgt = 0.0 if math.isnan(self._gt_z) else self._gt_z

        # Глобальный триггер HIT (событие, а не наведение): физический контакт
        # «перехватчик — цель» (Gazebo Contacts) либо GT-дистанция без шума
        # <= hit_gt_dist (метрика /interceptor/gt_dist, в контур не входит).
        if self._state not in ('TAKEOFF', 'HIT', 'DOWN') and self._hit_now():
            self._transition_state('HIT')

        # Трекинг ЛВ рысканием (камера доворачивается на цель) в активных фазах.
        if self._state in ('STRIKE', 'TERMINAL', 'FINAL') and not self._cam_lost:
            self._yaw_cmd += saturate(self._los_yaw, 0.8) * self._loop_dt

        if self._state == 'TAKEOFF':
            self._st_takeoff(t, hgt)
        elif self._state == 'LOCK':
            self._st_lock(t)
        elif self._state == 'STRIKE':
            self._st_strike(t)
        elif self._state == 'TERMINAL':
            self._st_terminal(t)
        elif self._state == 'FINAL':
            self._st_final(t)
        elif self._state == 'REATTACK':
            self._st_reattack(t)
        elif self._state == 'DOWN':
            self._st_down()
        else:                                     # HIT
            self._st_hover(t)

        self._apply_and_publish()
        dbg = Float32MultiArray()
        dbg.data = [
            float('nan') if self._range is None else self._range,
            float('nan') if self._range_rate is None else self._range_rate,
            self._cpa_accum,
            1.0 if self._cam_lost else 0.0,
            float(self._attempts),
        ]
        self._dbg_pub.publish(dbg)
        # Периодическая строка CSV (телеметрия петли, а не только события).
        if t >= self._csv_next:
            self._csv_next = t + self._csv_period
            self._csv_row('')


    def _apply_and_publish(self) -> None:
        """Ограничение скачка команды за шаг и публикация setpoint/state."""
        dv = self._a_max * self._loop_dt
        vx = rate_limit_step(self._cmd_prev[0], self._cmd[0], dv)
        vy = rate_limit_step(self._cmd_prev[1], self._cmd[1], dv)
        vz = rate_limit_step(self._cmd_prev[2], self._cmd[2],
                             self._vz_max * self._loop_dt)
        self._cmd_prev = (vx, vy, vz, self._cmd[3])
        self._publish_setpoint(vx, vy, vz, self._cmd[3])
        self._state_pub.publish(String(data=self._state))

    # ================= состояния =================

    def _hit_now(self) -> bool:
        """Событие HIT: контакт Gazebo либо GT-дистанция <= hit_gt_dist."""
        if self._contact_hit:
            return True
        fresh = (self._gt_dist_t is not None
                 and self._now() - self._gt_dist_t < 1.0)
        return (fresh and self._gt_dist is not None
                and self._gt_dist <= self._hit_gt_dist)

    def _vz_to_target(self) -> float:
        """Вертикальная команда: к цели по elev*r, иначе — высота взлёта."""
        if self._range is not None and self._elev is not None:
            err_z = self._elev * self._range
        else:
            err_z = self._takeoff_alt - self._gt_z
        return -saturate(0.8 * err_z, self._vz_max)

    def _radar_chase(self, speed: float, slow_near: bool = True) -> bool:
        """Погоня по радарным углам (когда камеры нет): азимут + elev.

        Возвращает False, если свежих радарных углов нет (команду не меняем).
        slow_near=True — скорость как в LOCK: min(дальность, speed) (не
        проскакиваем цель); False — полный ход speed (финальный таран).
        """
        if not self._angles_fresh() or self._bearing is None:
            return False
        self._yaw_cmd = self._bearing
        if self._range is None or not slow_near:
            v_fwd = speed
        else:
            v_fwd = lock_approach_speed(self._range, speed)
        vx, vy = ned_from_forward_right(self._yaw_cmd, v_fwd, 0.0)
        self._cmd = (vx, vy, self._vz_to_target(), self._yaw_cmd)
        return True

    def _st_takeoff(self, t: float, hgt: float) -> None:
        vz = -saturate(0.8 * (self._takeoff_alt - hgt), self._takeoff_speed)
        self._cmd = (0.0, 0.0, vz, self._yaw)
        if hgt >= self._takeoff_alt - 0.5:
            self._st0 = t
            self._yaw_cmd = self._yaw
            self._transition_state('LOCK')

    def _st_lock(self, t: float) -> None:
        """Непрерывный радар-подход: быстро на подлёте, медленно у цели."""
        vz = self._vz_to_target()
        # Подход по радарному азимуту (камера смотрит вперёд по курсу):
        # v = min(дальность, radar_v_approach) — на 60 м полный ход 18 м/с,
        # на 10 м ~10 м/с: камере нужны ~0.5 с (lock_frames кадров), чтобы
        # взять цель, а не проскочить её на полном ходу.
        if self._angles_fresh() and self._range is not None:
            if self._bearing is not None:
                self._yaw_cmd = self._bearing
            v_fwd = lock_approach_speed(self._range, self._v_approach)
            vx, vy = ned_from_forward_right(self._yaw_cmd, v_fwd, 0.0)
            self._cmd = (vx, vy, vz, self._yaw_cmd)
        else:
            # Радарных углов нет — держим высоту и курс, ждём углы.
            self._cmd = (0.0, 0.0, vz, self._yaw_cmd)
        if self._lock_streak >= self._lock_need and not self._cam_lost:
            self._alpha = 1.0
            self._st0 = t
            self._log_event(f'LOCK: {self._lock_streak} кадров, Vc='
                            f'{self._fmt(self._vc)}')
            self._transition_state('STRIKE')
            return
        # Проскок без захвата камерой: подошли вплотную (r<=lock_lost_range),
        # а цель так и не взята — уходим на разворот и повторный заход
        # (слепой таран без камеры не засчитываем).
        if (self._range is not None
                and self._range <= self._lock_lost
                and self._lock_streak < self._lock_need):
            self._st0 = t
            self._attempts += 1
            self._lock_streak = 0
            self._log_event(f'LOCK: проскок без захвата '
                            f'(r<={self._lock_lost:.0f} м) — разворот')
            self._transition_state('REATTACK')

    def _st_strike(self, t: float) -> None:
        """Основное наведение: a = N * Vc * w_los, v_lat = a / k_v."""
        if self._cam_lost or math.isnan(self._vc):
            # Камеры нет — не замираем баллистически, а догоняем по
            # радарным bearing/elev (камера нужна для PN, не для погони).
            if not self._radar_chase(self._base_speed):
                self._hold()
            self._cpa_check(t)
            return
        # Терминальный триггер: bbox занял > bbox_terminal_frac высоты кадра
        # ЛИБО радарная дальность <= terminal_dist (25 м): на 18 м/с сближения
        # 25 м — это 1.5 с, минимальное время для доводки (bbox-триггер
        # срабатывает на ~11 м, когда остаётся 0.6 с — уже поздно).
        if (self._bbox_h > self._bbox_frac * self._img_h
                or (self._range is not None
                    and self._range <= self._terminal_dist)):
            self._alpha = 1.0
            self._st0 = t
            self._transition_state('TERMINAL')
            return
        a_cmd = saturate(
            pn_accel(self._n_pn, self._vc, self._los_yaw), self._a_max)
        v_lat = saturate(accel_to_lat_vel(a_cmd, self._k_v), self._v_max)
        vx, vy = ned_from_forward_right(self._yaw_cmd, self._base_speed, v_lat)
        # Высотный контур к цели: err_z = elev*r (цель выше -> vz вверх);
        # удержание в кадре на сближении (без углов — высота взлёта).
        vz = self._vz_to_target()
        self._cmd = (vx, vy, vz, self._yaw_cmd)
        # Триггер FINAL по дальности от «радара».
        if self._range is not None and self._range <= self._final_dist:
            self._st0 = t
            self._transition_state('FINAL')
            return
        self._cpa_check(t)

    def _st_terminal(self, t: float) -> None:
        """Терминальная фаза: кроссфейд PN камеры -> таран по истинному курсу.

        Камера даёт bbox (PN по los_yaw) на входе в TERMINAL, радар — углы
        30 Гц без EMA-лага: команда плавно (crossfade_time) переводится с
        камерной PN на радарный collision course (v = v_ц + close*u_ЛВ).
        Сближение здесь terminal_close_speed (быстрее FINAL): с 25 м до
        final_dist остаётся ~1.5 с, дальше FINAL тормозит сближение до
        final_close_speed, чтобы лаг контура скорости PX4 не давал промаха.
        """
        if self._cam_lost or math.isnan(self._vc):
            if not self._radar_chase(self._base_speed):
                self._hold()
            self._cpa_check(t)
            return
        self._alpha = max(0.0, 1.0 - (t - self._st0) / max(0.05, self._crossfade))
        a_cam = saturate(
            pn_accel(self._n_pn, self._vc, self._los_yaw), self._a_max)
        v_cam = saturate(accel_to_lat_vel(a_cam, self._k_v), self._v_max)
        vx_cam, vy_cam = ned_from_forward_right(
            self._yaw_cmd, self._endgame_forward_speed(self._vc), v_cam)
        vx_cam, vy_cam = clamp_norm(vx_cam, vy_cam, self._base_speed)
        vc = 0.0 if math.isnan(self._vc) else max(0.0, self._vc)
        if (self._angles_fresh() and self._bearing is not None
                and self._range is not None and self._elev is not None):
            self._yaw_cmd = self._bearing
            vx_rad, vy_rad = collision_course_velocity(
                self._vx, self._vy, self._bearing, self._elev, self._range,
                vc, self._bearing_rate, self._terminal_close,
                self._base_speed)
            err_z = self._elev * self._range
            vz = -saturate(1.2 * err_z + self._elev * vc, self._vz_max)
        else:
            # Радарных углов нет — остаёмся на камерной PN.
            vx_rad, vy_rad = vx_cam, vy_cam
            vz = self._vz_to_target()
        vx = self._alpha * vx_cam + (1.0 - self._alpha) * vx_rad
        vy = self._alpha * vy_cam + (1.0 - self._alpha) * vy_rad
        self._cmd = (vx, vy, vz, self._yaw_cmd)
        if self._range is not None and self._range <= self._final_dist:
            self._st0 = t
            self._transition_state('FINAL')
            return
        self._cpa_check(t)

    def _endgame_forward_speed(self, vc: float | None) -> float:
        """Ход на терминальном участке: сближение ~final_close_speed.

        На 18 м/с от 10 м до цели остаётся 0.6 с — меньше, чем лаг контура
        скорости PX4 (τ≈0.4 с), поэтому промах 2-4 м. Оценка продольной
        скорости цели: v_ц ≈ base_speed - vc (vc — скорость сближения из
        радара); ход = v_ц + final_close_speed, в пределах [0, base_speed].
        """
        if vc is None or math.isnan(vc):
            return self._base_speed
        v_fwd = self._base_speed - max(0.0, vc) + self._final_close
        return max(0.0, min(self._base_speed, v_fwd))

    def _st_final(self, t: float) -> None:
        """Финальный рывок: таран по «истинному курсу» (collision course).

        Закон: v = v_ц + final_close_speed * u_ЛВ, где скорость цели
        оценивается как v_ц = v_self + v_rel, а v_rel берётся из радара:
        продольная = -Vc, поперечная (гориз.) = r*cos(elev)*bearing_rate.
        Тогда скорость вращения ЛВ гасится — перехватчик идёт истинным курсом
        на таран. (Прежний закон «доворот на текущее положение цели»:
        v_lat = N*Vc*λ̇/k_v — при λ̇→0 сам стремится к нулю, а цель летит
        вбок 8 м/с; на 4-6 м ЛВ крутится ~2 рад/с и доворот не успевает →
        промах 2.9 м, см. results/run-2026-12-23/seek_run18.csv 75.2-76.5 с.)
        Модуль команды ограничен final_speed_max (бюджет скорости борта).

        Камера (los_yaw, τ=0.5 с) — только резерв, когда радарных углов нет.
        Вертикаль — elev*r с упреждением elev*Vc (как было).
        """
        if self._angles_fresh() and self._bearing is not None:
            self._yaw_cmd = self._bearing
            vc = 0.0 if math.isnan(self._vc) else max(0.0, self._vc)
            if self._range is not None and self._elev is not None:
                vx, vy = collision_course_velocity(
                    self._vx, self._vy, self._bearing, self._elev,
                    self._range, vc, self._bearing_rate,
                    self._final_close, self._final_speed_max)
            else:
                vx, vy = ned_from_forward_right(
                    self._yaw_cmd, self._endgame_forward_speed(self._vc), 0.0)
            if self._elev is not None and self._range is not None:
                err_z = self._elev * self._range
                vz_ff = self._elev * vc
            else:
                err_z = self._takeoff_alt - self._gt_z
                vz_ff = 0.0
            vz = -saturate(1.2 * err_z + vz_ff, self._vz_max)
            self._cmd = (vx, vy, vz, self._yaw_cmd)
        elif self._cam_lost or math.isnan(self._vc):
            if not self._radar_chase(self._base_speed):
                self._hold()
        else:
            # Радарных углов нет — резерв по камере: медленное сближение плюс
            # поперечная по ЛВ кадра, модуль ограничен бюджетом скорости.
            r_est = max(1.0, self._range) if self._range is not None else 5.0
            v_lat = saturate(self._los_yaw * r_est, self._final_speed_max)
            vx, vy = ned_from_forward_right(self._yaw_cmd, self._final_close,
                                            v_lat)
            vx, vy = clamp_norm(vx, vy, self._final_speed_max)
            self._cmd = (vx, vy, self._vz_to_target(), self._yaw_cmd)
        self._cpa_check(t)

    def _st_reattack(self, t: float) -> None:
        """Повторная атака: отход (break), затем снова радар-подход.

        Отход нужен после проскока/промаха: набираем 25-35 м дистанции,
        разворачиваемся на цель (камера смотрит вперёд по курсу) и снова
        заходим — уже с шансом на захват камерой.
        """
        el = t - self._st0
        if el < self._break_s:
            # Разрыв дистанции: летим от цели (обратный азимут).
            if self._bearing is not None and self._angles_fresh():
                away = wrap_pi(self._bearing + math.pi)
                self._yaw_cmd = away
                vx, vy = ned_from_forward_right(away, self._v_approach, 0.0)
            else:
                vx, vy = ned_from_forward_right(self._yaw_cmd, 0.0, 0.0)
            self._cmd = (vx, vy, self._vz_to_target(), self._yaw_cmd)
            return
        # Заход: радарный подход (как LOCK); без свежих углов — широкий
        # доворот в сторону ЛВ, ожидание захвата.
        if not self._radar_chase(self._v_approach):
            turn_rate = 0.5 if self._los_yaw >= 0.0 else -0.5
            self._yaw_cmd += turn_rate * self._loop_dt
            vx, vy = ned_from_forward_right(self._yaw_cmd, 3.0, 0.0)
            vz = -saturate(0.8 * (self._takeoff_alt - self._gt_z),
                           self._vz_max)
            self._cmd = (vx, vy, vz, self._yaw_cmd)
        # Повторный захват -> снова STRIKE.
        if self._lock_streak >= self._lock_need and not self._cam_lost:
            self._alpha = 1.0
            self._st0 = t
            self._log_event('RE-ATTACK: цель захвачена вновь')
            self._transition_state('STRIKE')
            return
        # Дошли до дистанции тарана — FINAL (по ЛВ либо по радару).
        if self._range is not None and self._range <= self._final_dist:
            self._st0 = t
            self._transition_state('FINAL')
            return
        if el >= 8.0:
            self._alpha = 1.0
            self._st0 = t
            self._transition_state('STRIKE')

    def _st_hover(self, t: float) -> None:
        """HIT (ТЗ): короткое подтверждение, DISARM — оба борта падают."""
        # HIT: ~1 с подтверждения, затем DISARM -> двигатели заглушены.
        if self._down_t is None:
            self._down_t = t
            self._down = True             # блокирует повторный ARM в _tick
            el_mis = (t - self._t_offboard) if self._t_offboard is not None \
                else 0.0
            self.get_logger().info(
                f'[HIT] ЦЕЛЬ СБИТА за {el_mis:.1f} с — глушу двигатели, '
                'оба борта падают')
        if self._is_armed and t - self._down_t >= 0.5:
            # param2=21196 — принудительный DISARM в воздухе (MAVLink spec):
            # без него PX4 commander отклоняет disarm не на земле.
            self._send_command(VEHICLE_CMD_COMPONENT_ARM_DISARM,
                               [float(ARMING_ACTION_DISARM), 21196.0])
            self._down_t = t
            return
        if not self._is_armed:
            self._log_event('DOWN: двигатели отключены — падение')
            self._transition_state('DOWN')

    def _st_down(self) -> None:
        """Падение: двигатели заглушены, команд не выдаём."""
        pass

    def _hold(self) -> None:
        """Баллистическое продолжение: команда не меняется до решения CPA."""
        pass

    def _cpa_check(self, t: float) -> None:
        """Рост дальности >= cpa_confirm_time -> RE-ATTACK (отход и заход).

        Только на малой дальности (<= cpa_max_range): рост дальности на
        50-100 м — это не CPA, а отход после разворота; без этого условия
        автомат уходил в бесконечный цикл REATTACK и улетал от цели.
        """
        if self._range is None or self._range > self._cpa_max_range:
            self._cpa_accum = 0.0
            return
        if self._range_rate is None or math.isnan(self._range_rate):
            return
        growing = self._range_rate > 0.5          # м/с, гистерезис шума
        self._cpa_accum = self._cpa_accum + self._loop_dt if growing else 0.0
        if self._cpa_accum < self._cpa_time:
            return
        self._cpa_accum = 0.0
        self._alpha = 1.0
        self._attempts += 1
        # ТЗ: промах -> разворачивается и снова догоняет/атакует (без лимита).
        self._log_event(f'RE-ATTACK #{self._attempts}: CPA, доворот')
        self._st0 = t
        self._transition_state('REATTACK')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SeekNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()

