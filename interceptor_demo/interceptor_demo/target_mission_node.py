"""Борт-цель (px4_1): взлёт + прямой маршрут + S-манёвры (offboard velocity).

Манёвр: ЛАТЕРАЛЬНАЯ скорость — треугольная волна с периодом s_period
(разворот каждые T/2) и амплитудой lat_v_amp. Это выполняет оба требования
ТЗ (скорость 8–10 м/с, смещение от линии 30–50 м): смещение = lat_v_amp*T/2
(8 м/с * 6 с = 48 м), при этом скорость физически достижима для x500.
Синус с амплитудой 40 м и периодом 12 с потребовал бы 21 м/с латеральной
скорости — недостижимо для мультикоптера.

Управление: velocity setpoints на /px4_1/fmu/in/trajectory_setpoint
(авто-неймспейс инстанса 1) + OffboardControlMode + VehicleCommand
(ARM 400 / DO_SET_MODE 176 — константы uORB VehicleCommand, как в uav_offboard).
"""
from __future__ import annotations

import math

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
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String

from interceptor_demo.pn_math import ned_from_forward_right, saturate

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


class TargetMissionNode(Node):
    """Маршрут борта-цели: взлёт, маршевая прямая, S-манёвры."""

    def __init__(self) -> None:
        super().__init__('interceptor_target_mission')
        self.declare_parameter('fmu_prefix', '/px4_1')
        self.declare_parameter('speed', 8.0)
        self.declare_parameter('lat_v_amp', 8.0)
        self.declare_parameter('s_period', 12.0)
        self.declare_parameter('s_start_delay', 5.0)
        self.declare_parameter('altitude', 25.0)
        self.declare_parameter('heading_deg', 90.0)
        self.declare_parameter('engage_delay', 1.0)
        self.declare_parameter('climb_speed', 2.0)
        self.declare_parameter('rate_hz', 30.0)
        # GT-высота цели (PosePublisher -> ros_gz_bridge). Вертикальный канал
        # vehicle_local_position в PX4 gz SITL невалиден (EKF-z дрейфует на
        # сотни метров, цель не «доходила» до 25 м по EKF и вечно лезла вверх
        # по физике) — поэтому vz-контур ведём по GT-позе модели.
        self.declare_parameter('target_gt_topic', '/model/x500_1/pose')
        self.declare_parameter('spawn_ground_z', 0.1)
        # ТЗ: при HIT (перехватчик сбил цель) шахед глушит двигатели, падает.
        self.declare_parameter('state_topic', '/interceptor/state')

        p = self.get_parameter
        self._prefix = str(p('fmu_prefix').value)
        self._speed = float(p('speed').value)
        self._lat_v_amp = float(p('lat_v_amp').value)
        self._period = float(p('s_period').value)
        self._delay = float(p('s_start_delay').value)
        self._alt = float(p('altitude').value)
        self._heading = math.radians(float(p('heading_deg').value))
        self._engage_delay = float(p('engage_delay').value)
        self._climb = float(p('climb_speed').value)
        self._rate = float(p('rate_hz').value)

        self._t0: float | None = None
        # Ретраи ввода в offboard: ARM и DO_SET_MODE повторяются каждую
        # секунду, пока /fmu/out/vehicle_status не подтвердит состояние
        # (EKF может сойтись позже старта ноды — однократная команда теряется).
        self._arm_cmd_t: float | None = None
        self._mode_cmd_t: float | None = None
        self._arm_logged = False
        self._mode_logged = False
        self._offboard_logged = False
        self._is_armed = False
        self._in_offboard = False
        self._z = float('nan')
        # GT-высота цели над землёй (из /model/x500_1/pose/info, м).
        self._z_gt = float('nan')
        self._alt_reached_t: float | None = None
        self._manoeuvre_on = False
        self._hit = False
        self._disarm_t: float | None = None
        self._down_logged = False

        qos = px4_qos()
        self._mode_pub = self.create_publisher(
            OffboardControlMode,
            f'{self._prefix}/fmu/in/offboard_control_mode', qos)
        self._sp_pub = self.create_publisher(
            TrajectorySetpoint,
            f'{self._prefix}/fmu/in/trajectory_setpoint', qos)
        self._cmd_pub = self.create_publisher(
            VehicleCommand, f'{self._prefix}/fmu/in/vehicle_command', qos)
        self.create_subscription(
            VehicleLocalPosition,
            f'{self._prefix}/fmu/out/vehicle_local_position',
            self._on_local_pos, qos)
        self.create_subscription(
            VehicleStatus,
            f'{self._prefix}/fmu/out/vehicle_status',
            self._on_status, qos)
        self.create_subscription(
            TFMessage,
            str(p('target_gt_topic').value),
            self._on_gt_pose, 10)
        self.create_subscription(
            String, str(p('state_topic').value), self._on_state, 10)
        self._ground_z = float(p('spawn_ground_z').value)
        self.create_timer(1.0 / self._rate, self._tick)
        self.get_logger().info(
            f'TargetMission: prefix={self._prefix or "(корень)"}, '
            f'v={self._speed} м/с, lat_amp={self._lat_v_amp} м/с, '
            f'period={self._period} с, alt={self._alt} м, '
            f'heading={math.degrees(self._heading):.0f}°')

    def _ts(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _on_local_pos(self, msg: VehicleLocalPosition) -> None:
        self._z = float(msg.z)

    def _on_gt_pose(self, msg: TFMessage) -> None:
        """GT-поза модели цели (PosePublisher -> TFMessage, ENU z = up)."""
        if msg.transforms:
            self._z_gt = float(
                msg.transforms[0].transform.translation.z) - self._ground_z

    def _on_status(self, msg: VehicleStatus) -> None:
        self._is_armed = int(msg.arming_state) == \
            int(VehicleStatus.ARMING_STATE_ARMED)
        self._in_offboard = int(msg.nav_state) == NAV_STATE_OFFBOARD

    def _on_state(self, msg: String) -> None:
        """Перехватчик сбил цель (HIT) — шахед падает (ТЗ: оба падают)."""
        if msg.data == 'HIT' and not self._hit:
            self._hit = True
            self.get_logger().info(
                'ЦЕЛЬ: HIT — сбита перехватчиком, глушу двигатели (падение)')

    def _send_command(self, cmd: int, params: list[float]) -> None:
        m = VehicleCommand()
        m.timestamp = self._ts()
        m.command = cmd
        for i, val in enumerate(params[:7]):
            setattr(m, f'param{i + 1}', float(val))
        # target_system=0: команда адресуется любой системе — у цели в
        # SITL MAV_SYS_ID=2, адресация только на system_id=1 молча
        # игнорировалась её commander'ом (см. PX4 commander.cpp).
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



    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t0 is None:
            self._t0 = now
        t = now - self._t0

        if self._hit:
            # Сбит: ретраим DISARM до подтверждения, затем падение.
            if self._is_armed:
                if self._disarm_t is None or t - self._disarm_t >= 0.5:
                    # param2=21196 — принудительный disarm в воздухе (MAVLink).
                    self._send_command(VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                       [float(ARMING_ACTION_DISARM), 21196.0])
                    self._disarm_t = t
            elif not self._down_logged:
                self._down_logged = True
                self.get_logger().info(
                    'ЦЕЛЬ: двигатели отключены — падение')
            return

        self._publish_mode()

        # Ввод в offboard: стрим setpoints -> ARM -> DO_SET_MODE(OFFBOARD),
        # обе команды ретраятся до подтверждения по vehicle_status.
        if t >= self._engage_delay and not self._is_armed:
            if self._arm_cmd_t is None or t - self._arm_cmd_t >= 1.0:
                self._send_command(VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                   [float(ARMING_ACTION_ARM)])
                self._arm_cmd_t = t
                if not self._arm_logged:
                    self._arm_logged = True
                    self.get_logger().info('Цель: команда ARM отправлена')
        elif not self._in_offboard:
            if self._mode_cmd_t is None or t - self._mode_cmd_t >= 1.0:
                self._send_command(VEHICLE_CMD_DO_SET_MODE, [1.0, 6.0])
                self._mode_cmd_t = t
                if not self._mode_logged:
                    self._mode_logged = True
                    self.get_logger().info('Цель: режим OFFBOARD запрошен')
        if self._in_offboard and not self._offboard_logged:
            self._offboard_logged = True
            self.get_logger().info('Цель: OFFBOARD подтверждён — набор высоты')

        # Высота над землёй: GT-поза модели (основной канал — вертикальный
        # канал EKF в gz SITL дрейфует на сотни метров) или EKF-z (fallback).
        if math.isfinite(self._z_gt):
            hgt = self._z_gt
        else:
            hgt = -self._z
        if not self._in_offboard or math.isnan(hgt):
            self._publish_setpoint(0.0, 0.0, -self._climb, self._heading)
            return

        if hgt < self._alt - 0.5:
            self._publish_setpoint(0.0, 0.0, -self._climb, self._heading)
            return

        # Держатель высоты: NED vz, отрицательное значение = набор.
        vz = -saturate(0.8 * (self._alt - hgt), 1.5)

        # S-манёвр: задержка s_start_delay после набора высоты.
        if self._alt_reached_t is None:
            self._alt_reached_t = t
        if not self._manoeuvre_on and \
                t - self._alt_reached_t >= self._delay:
            self._manoeuvre_on = True
            self.get_logger().info(
                'Цель: S-манёвр включён (треугольная латеральная скорость)')

        vlat = 0.0
        if self._manoeuvre_on:
            half = max(1.0, self._period / 2.0)
            sign = 1.0 if math.floor(t / half) % 2 == 0 else -1.0
            vlat = sign * self._lat_v_amp
        vx, vy = ned_from_forward_right(self._heading, self._speed, vlat)
        self._publish_setpoint(vx, vy, vz, self._heading)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TargetMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
