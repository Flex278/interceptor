"""Бэкенды автопилота для guidance_node: MAVROS (default) и px4_dds.

Единый интерфейс (всё в NED, как ядро):
    own_state() -> (p_ned, v_ned) | None
    publish_setpoint(v_ned, yaw_ned) -> None
    ensure_offboard(t) -> None   # стрим setpoint -> ARM -> OFFBOARD (ретраи)
    armed, in_offboard -> bool

mavros:  /mavros/state, /mavros/local_position/{pose,velocity_local} (ENU),
         /mavros/setpoint_raw/local (PositionTarget: VELOCITY+YAW, ENU),
         /mavros/cmd/arming, /mavros/set_mode.
px4_dds: px4_msgs VehicleLocalPosition/VehicleStatus +
         OffboardControlMode/TrajectorySetpoint/VehicleCommand (NED, как в
         interceptor_demo/seek_node.py, но без пересчёта кадров).
"""
from __future__ import annotations

import numpy as np

from .frames import enu_to_ned, ned_to_enu, yaw_ned_to_enu

__all__ = ['MavrosBackend', 'Px4DdsBackend', 'make_backend']

# PositionTarget.type_mask: игнор позиции (1|2|4), ускорения (64|128|256),
# yaw_rate (2048) -> используем скорость + yaw
MAVROS_MASK_VEL_YAW = 1 | 2 | 4 | 64 | 128 | 256 | 2048


class MavrosBackend:
    """MAVROS: ENU на входе/выходе, ядро работает в NED."""

    def __init__(self, node, ns: str = '/mavros',
                 rearm_period: float = 1.0) -> None:
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from mavros_msgs.msg import PositionTarget, State
        from mavros_msgs.srv import CommandBool, SetMode
        self.node = node
        self.ns = ns.rstrip('/')
        self.rearm_period = float(rearm_period)
        self.p = None
        self.v = (0.0, 0.0, 0.0)
        self.armed = False
        self.in_offboard = False
        self._arm_t = None
        self._mode_t = None
        self._arm_srv = CommandBool
        self._mode_srv = SetMode
        node.create_subscription(PoseStamped, f'{self.ns}/local_position/pose',
                                 self._on_pose, 10)
        node.create_subscription(TwistStamped,
                                 f'{self.ns}/local_position/velocity_local',
                                 self._on_vel, 10)
        node.create_subscription(State, f'{self.ns}/state', self._on_state, 10)
        self._sp_pub = node.create_publisher(
            PositionTarget, f'{self.ns}/setpoint_raw/local', 10)
        self._arm_cli = node.create_client(CommandBool,
                                           f'{self.ns}/cmd/arming')
        self._mode_cli = node.create_client(SetMode, f'{self.ns}/set_mode')

    def _on_pose(self, msg) -> None:
        t = msg.pose.position
        self.p = enu_to_ned((t.x, t.y, t.z))

    def _on_vel(self, msg) -> None:
        t = msg.twist.linear
        self.v = enu_to_ned((t.x, t.y, t.z))

    def _on_state(self, msg) -> None:
        self.armed = bool(msg.armed)
        self.in_offboard = (str(msg.mode).upper() == 'OFFBOARD')

    def own_state(self):
        if self.p is None:
            return None
        return np.array(self.p, float), np.array(self.v, float)

    def publish_setpoint(self, v_ned, yaw_ned: float) -> None:
        """Скоростной setpoint в MAVROS (кадр локальной СК MAVROS = ENU)."""
        from mavros_msgs.msg import PositionTarget
        sp = PositionTarget()
        sp.header.stamp = self.node.get_clock().now().to_msg()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        v = ned_to_enu(v_ned)
        sp.velocity.x, sp.velocity.y, sp.velocity.z = v
        sp.type_mask = MAVROS_MASK_VEL_YAW
        sp.yaw = float(yaw_ned_to_enu(yaw_ned))
        self._sp_pub.publish(sp)

    def ensure_offboard(self, t: float) -> None:
        """Стрим setpoint (уже идёт) -> ARM -> OFFBOARD с ретраями 1 Гц."""
        if not self.armed:
            if self._arm_t is None or t - self._arm_t >= self.rearm_period:
                self._arm_t = t
                self._call_arm(True)
        elif not self.in_offboard:
            if self._mode_t is None or t - self._mode_t >= self.rearm_period:
                self._mode_t = t
                self._call_mode('OFFBOARD')

    def _call_arm(self, arm: bool) -> None:
        if not self._arm_cli.service_is_ready():
            return
        req = self._arm_srv.Request()
        req.value = bool(arm)
        fut = self._arm_cli.call_async(req)
        fut.add_done_callback(lambda f: self._log_res('ARM', f))

    def _call_mode(self, mode: str) -> None:
        if not self._mode_cli.service_is_ready():
            return
        req = self._mode_srv.Request()
        req.custom_mode = mode
        fut = self._mode_cli.call_async(req)
        fut.add_done_callback(lambda f: self._log_res('SET_MODE', f))

    def _log_res(self, what: str, fut) -> None:
        try:
            res = fut.result()
            ok = bool(getattr(res, 'success', getattr(res, 'mode_sent', False)))
            if not ok:
                self.node.get_logger().warning(f'{what}: отклонено FCU')
        except Exception as exc:          # pragma: no cover
            self.node.get_logger().warning(f'{what} ошибка: {exc}')


class Px4DdsBackend:
    """PX4 uORB через MicroXRCE-DDS (px4_msgs), кадры — родные NED."""

    NAV_STATE_OFFBOARD = 14
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    VEHICLE_CMD_DO_SET_MODE = 176
    PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
    NAN = float('nan')

    def __init__(self, node, fmu_prefix: str = '',
                 rearm_period: float = 1.0) -> None:
        from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                                 VehicleCommand, VehicleLocalPosition,
                                 VehicleStatus)
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        self.node = node
        self.pre = fmu_prefix
        self.rearm_period = float(rearm_period)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        self._TrajectorySetpoint = TrajectorySetpoint
        self._OffboardControlMode = OffboardControlMode
        self._VehicleCommand = VehicleCommand
        self._VehicleStatus = VehicleStatus
        self.p = None
        self.v = (0.0, 0.0, 0.0)
        self.armed = False
        self.in_offboard = False
        self._arm_t = None
        self._mode_t = None
        self._mode_pub = node.create_publisher(
            OffboardControlMode,
            f'{self.pre}/fmu/in/offboard_control_mode', qos)
        self._sp_pub = node.create_publisher(
            TrajectorySetpoint, f'{self.pre}/fmu/in/trajectory_setpoint', qos)
        self._cmd_pub = node.create_publisher(
            VehicleCommand, f'{self.pre}/fmu/in/vehicle_command', qos)
        node.create_subscription(
            VehicleLocalPosition,
            f'{self.pre}/fmu/out/vehicle_local_position',
            self._on_pos, qos)
        node.create_subscription(VehicleStatus,
                                 f'{self.pre}/fmu/out/vehicle_status',
                                 self._on_status, qos)

    def _on_pos(self, msg) -> None:
        self.p = (float(msg.x), float(msg.y), float(msg.z))
        self.v = (float(msg.vx), float(msg.vy), float(msg.vz))

    def _on_status(self, msg) -> None:
        self.armed = int(msg.arming_state) == 2      # ARMING_STATE_ARMED
        self.in_offboard = int(msg.nav_state) == self.NAV_STATE_OFFBOARD

    def own_state(self):
        if self.p is None:
            return None
        return np.array(self.p, float), np.array(self.v, float)

    def _ts(self) -> int:
        return int(self.node.get_clock().now().nanoseconds / 1000)

    def publish_setpoint(self, v_ned, yaw_ned: float) -> None:
        v = np.asarray(v_ned, float)
        m = self._OffboardControlMode()
        m.timestamp = self._ts()
        m.position = False
        m.velocity = True
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        self._mode_pub.publish(m)
        sp = self._TrajectorySetpoint()
        sp.timestamp = self._ts()
        sp.position = [self.NAN, self.NAN, self.NAN]
        sp.velocity = [float(v[0]), float(v[1]), float(v[2])]
        sp.acceleration = [self.NAN, self.NAN, self.NAN]
        sp.jerk = [self.NAN, self.NAN, self.NAN]
        sp.yaw = float(yaw_ned)
        sp.yawspeed = self.NAN
        self._sp_pub.publish(sp)

    def _send_cmd(self, cmd: int, params: list[float]) -> None:
        m = self._VehicleCommand()
        m.timestamp = self._ts()
        m.command = int(cmd)
        for i, val in enumerate(params[:7]):
            setattr(m, f'param{i + 1}', float(val))
        m.target_system = 0
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        self._cmd_pub.publish(m)

    def ensure_offboard(self, t: float) -> None:
        if not self.armed:
            if self._arm_t is None or t - self._arm_t >= self.rearm_period:
                self._arm_t = t
                self._send_cmd(self.VEHICLE_CMD_COMPONENT_ARM_DISARM, [1.0])
        elif not self.in_offboard:
            if self._mode_t is None or t - self._mode_t >= self.rearm_period:
                self._mode_t = t
                self._send_cmd(self.VEHICLE_CMD_DO_SET_MODE,
                               [1.0, float(self.PX4_CUSTOM_MAIN_MODE_OFFBOARD)])


def make_backend(node, backend: str, fmu_prefix: str, mavros_ns: str):
    if str(backend).lower() == 'px4_dds':
        return Px4DdsBackend(node, fmu_prefix=fmu_prefix)
    return MavrosBackend(node, ns=mavros_ns)

