"""Радар-заглушка: GT-дистанция перехватчик-цель + шум N(0, σ=0.5 м).

GT-источник (основной): позы моделей из Gazebo через ros_gz_bridge
(плагин PosePublisher, встроенный в SDF моделей — scripts/patch_px4_models.sh;
в gz-sim 8.11 тема /model/<name>/pose, use_pose_vector_msg=true -> Pose_V):
  /model/x500_depth_0/pose  — перехватчик (борт 0), ENU, child_frame_id=name
  /model/x500_1/pose        — цель (борт 1), ENU, child_frame_id=name
Приходят как tf2_msgs/TFMessage; translation = (east, north, up).

FALLBACK (если GT-мост не поднялся): локальные NED инстансов PX4 + ФИКСИРОВАННЫЙ
спавн-офсет (цель спавнится на N=+60, E=+40 в СК перехватчика, см. launch).
Локальные NED-СК инстансов PX4 НЕ СОВПАДАЮТ (origin каждого — своя точка
старта), а vehicle_global_position в PX4 gz SITL выдаёт координаты
ОТНОСИТЕЛЬНО спавна своего борта, поэтому раньше использовался офсет.

ВНИМАНИЕ (lessons learned): вертикальный канал vehicle_local_position в
PX4 gz SITL невалиден для межбортовой геометрии (EKF-z дрейфует на сотни
метров относительно GT, см. /world/*/pose/info) — радар обязан опираться
на GT-позы.

Публикации:
  /interceptor/radar_range  (Float32, м — GT + шум, «радар» для петли и триггеров)
  /interceptor/min_dist     (Float32, м — минимум за эпизод, метрика HIT/MISS)
  /interceptor/radar_bearing (Float32, рад — азимут на цель, NED-компас: 0=север)
  /interceptor/radar_elev    (Float32, рад — угол места цели, >0 = цель выше)
  /interceptor/gt_dist       (Float32, м — GT-дистанция БЕЗ шума: только
                              метрика попадания HIT (и логи); в контур
                              наведения не входит)

Углы нужны фазе LOCK перехватчика (radar-approach): подойти к цели до
дистанции уверенной работы камеры (~25 м), не тратя окно подлёта цели.
TODO-HW: замена на mmWave 60/77 ГГц с тем же интерфейсом (range/bearing/elev).
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Float32
from tf2_msgs.msg import TFMessage


def px4_qos() -> QoSProfile:
    """QoS-профиль топиков px4_msgs (Best Effort + VOLATILE)."""
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )



class RadarStubNode(Node):
    """Дальность до цели из GT-позиций обоих бортов + аддитивный шум."""

    def __init__(self) -> None:
        super().__init__('interceptor_radar_stub')
        self.declare_parameter('self_pos_topic',
                               '/px4_0/fmu/out/vehicle_local_position')
        self.declare_parameter('target_pos_topic',
                               '/px4_1/fmu/out/vehicle_local_position')
        self.declare_parameter('spawn_offset_n', 60.0)
        self.declare_parameter('spawn_offset_e', 40.0)
        self.declare_parameter('range_topic', '/interceptor/radar_range')
        self.declare_parameter('min_dist_topic', '/interceptor/min_dist')
        self.declare_parameter('bearing_topic', '/interceptor/radar_bearing')
        self.declare_parameter('elev_topic', '/interceptor/radar_elev')
        self.declare_parameter('gt_dist_topic', '/interceptor/gt_dist')
        self.declare_parameter('range_sigma', 0.5)
        self.declare_parameter('rate_hz', 30.0)
        self.declare_parameter('seed', 12345)

        p = self.get_parameter
        self.declare_parameter('self_gt_topic',
                               '/model/x500_depth_0/pose')
        self.declare_parameter('target_gt_topic', '/model/x500_1/pose')
        self._sigma = float(p('range_sigma').value)
        self._off_n = float(p('spawn_offset_n').value)
        self._off_e = float(p('spawn_offset_e').value)
        self._rng = np.random.default_rng(int(p('seed').value))
        # GT-позы (ENU, м): (east, north, up)
        self._self_gt: tuple[float, float, float] | None = None
        self._tgt_gt: tuple[float, float, float] | None = None
        # Fallback: локальные NED PX4 + spawn-офсет
        self._self_pos: tuple[float, float, float] | None = None
        self._tgt_pos: tuple[float, float, float] | None = None
        self._min_dist = float('inf')

        qos = px4_qos()
        self.create_subscription(TFMessage, p('self_gt_topic').value,
                                 self._on_self_gt, 10)
        self.create_subscription(TFMessage, p('target_gt_topic').value,
                                 self._on_target_gt, 10)
        self.create_subscription(VehicleLocalPosition,
                                 p('self_pos_topic').value,
                                 self._on_self, qos)
        self.create_subscription(VehicleLocalPosition,
                                 p('target_pos_topic').value,
                                 self._on_target, qos)
        self._pub_range = self.create_publisher(
            Float32, p('range_topic').value, 10)
        self._pub_min = self.create_publisher(
            Float32, p('min_dist_topic').value, 10)
        self._pub_bearing = self.create_publisher(
            Float32, p('bearing_topic').value, 10)
        self._pub_elev = self.create_publisher(
            Float32, p('elev_topic').value, 10)
        self._pub_gt_dist = self.create_publisher(
            Float32, p('gt_dist_topic').value, 10)
        self.create_timer(1.0 / float(p('rate_hz').value), self._tick)
        self.get_logger().info(
            f'RadarStub: GT self={p("self_gt_topic").value}, '
            f'target={p("target_gt_topic").value}, '
            f'fallback spawn_offset=({self._off_n:.0f}, {self._off_e:.0f}) м, '
            f'sigma={self._sigma}')

    @staticmethod
    def _first_translation(msg: TFMessage) -> tuple[float, float, float]:
        """Первый transform сообщения (PosePublisher шлёт ровно одну позу)."""
        tr = msg.transforms[0].transform.translation
        return (float(tr.x), float(tr.y), float(tr.z))

    def _on_self_gt(self, msg: TFMessage) -> None:
        if msg.transforms:
            self._self_gt = self._first_translation(msg)

    def _on_target_gt(self, msg: TFMessage) -> None:
        if msg.transforms:
            self._tgt_gt = self._first_translation(msg)

    def _on_self(self, msg: VehicleLocalPosition) -> None:
        if bool(msg.xy_valid) and bool(msg.z_valid):
            self._self_pos = (float(msg.x), float(msg.y), float(msg.z))

    def _on_target(self, msg: VehicleLocalPosition) -> None:
        if bool(msg.xy_valid) and bool(msg.z_valid):
            self._tgt_pos = (float(msg.x), float(msg.y), float(msg.z))

    def _tick(self) -> None:
        dn = de = dz = None
        # Основной путь: GT-позы (ENU) -> дельта -> NED-эквивалент.
        if self._self_gt is not None and self._tgt_gt is not None:
            de = self._tgt_gt[0] - self._self_gt[0]
            dn = self._tgt_gt[1] - self._self_gt[1]
            dz = -(self._tgt_gt[2] - self._self_gt[2])   # up -> down
        # Fallback: локальные NED + spawn-офсет цели.
        elif self._self_pos is not None and self._tgt_pos is not None:
            dn = self._tgt_pos[0] + self._off_n - self._self_pos[0]
            de = self._tgt_pos[1] + self._off_e - self._self_pos[1]
            dz = self._tgt_pos[2] - self._self_pos[2]
        if dn is None or de is None or dz is None:
            return
        if not (math.isfinite(dn) and math.isfinite(de) and
                math.isfinite(dz)):
            return
        r_gt = math.sqrt(dn * dn + de * de + dz * dz)
        r = r_gt + float(self._rng.normal(0.0, self._sigma))
        self._min_dist = min(self._min_dist, r)
        # Радар с углами (как у mmWave): азимут (NED-компас) и угол места.
        bearing = math.atan2(de, dn)
        elev = math.atan2(-dz, math.sqrt(dn * dn + de * de))
        self._pub_range.publish(Float32(data=r))
        self._pub_min.publish(Float32(data=float(self._min_dist)))
        self._pub_bearing.publish(Float32(data=float(bearing)))
        self._pub_elev.publish(Float32(data=float(elev)))
        # Метрика HIT: истинная дистанция без шума (в контур не входит).
        self._pub_gt_dist.publish(Float32(data=float(r_gt)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RadarStubNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
