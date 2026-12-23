"""Рамка захвата в Gazebo: 4 планки вокруг цели, билборд к камере.

Визуализация «рамки захвата» (ТЗ) не только в /interceptor/annotated_image,
но и в самом мире Gazebo: голубая (не красная — чтобы не путать с целью)
рамка ~3 м создаётся ОДИН раз сервисом /world/<мир>/create (4 box-visual,
без коллизий, static) и далее двигается сервисом /world/<мир>/set_pose
(5 Гц, в отдельном потоке — каждый вызов `gz service` это процесс).

Геометрия: позиция — GT-поза цели (/model/x500_1/pose), плоскость рамки
перпендикулярна ЛВ: +X модели направлен на перехватчик
(/model/x500_depth_0/pose) — рамка «смотрит» в камеру.

Активность: есть свежие детекции (<det_stale_s, камера видит цель) ИЛИ
свежие радарные углы (<angles_stale_s, цель в поле зрения по радару);
иначе рамка паркуется под землю (z=park_z) — в кадре не мешает.

Сервисы/топики — как в trail_node.py (gz service CLI, GT-позы PosePublisher).
"""
from __future__ import annotations

import queue
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from tf2_msgs.msg import TFMessage
from uav_msgs.msg import TargetDetection

from interceptor_demo.intercept_utils import quat_from_dir


class LockFrameNode(Node):
    """Голубая рамка захвата вокруг цели в Gazebo (билборд к перехватчику)."""

    def __init__(self) -> None:
        super().__init__('interceptor_lock_frame')
        gp = self.declare_parameter
        self._enable = bool(gp('enable', True).value)
        self._world = str(gp('world', 'interceptor').value)
        self._name = str(gp('frame_name', 'lock_frame').value)
        self._size = float(gp('size', 3.0).value)
        self._bar = float(gp('bar', 0.10).value)
        self._depth = float(gp('depth', 0.05).value)
        self._park_z = float(gp('park_z', -100.0).value)
        self._det_stale = float(gp('det_stale_s', 1.0).value)
        self._ang_stale = float(gp('angles_stale_s', 1.5).value)
        self._rate = float(gp('rate_hz', 5.0).value)
        self._color = tuple(float(v) for v in
                            gp('color', [0.05, 0.85, 1.0]).value)

        self._self_gt: tuple[float, float, float] | None = None
        self._tgt_gt: tuple[float, float, float] | None = None
        self._det_t: float | None = None
        self._ang_t: float | None = None
        self._active = False
        self._parked = True            # изначально рамки в мире ещё нет
        self._created = False
        self._fails = 0

        self.create_subscription(
            TFMessage, str(gp('self_gt_topic',
                              '/model/x500_depth_0/pose').value),
            self._make_gt_cb('self'), 10)
        self.create_subscription(
            TFMessage, str(gp('target_gt_topic', '/model/x500_1/pose').value),
            self._make_gt_cb('target'), 10)
        self.create_subscription(
            TargetDetection, str(gp('detections_topic',
                                    '/interceptor/detections').value),
            self._on_detection, 10)
        for pname, default in (('radar_bearing_topic',
                                '/interceptor/radar_bearing'),
                               ('radar_elev_topic', '/interceptor/radar_elev')):
            self.create_subscription(Float32, str(gp(pname, default).value),
                                     self._on_angle, 10)

        self._q: queue.Queue = queue.Queue(maxsize=4)
        threading.Thread(target=self._worker, daemon=True).start()
        self.create_timer(1.0 / self._rate, self._tick)
        self.get_logger().info(
            f'LockFrame: world={self._world} size={self._size} м '
            f'rate={self._rate} Гц color={self._color}')

    # ==== подписки ====

    def _make_gt_cb(self, which: str):
        def cb(msg: TFMessage) -> None:
            for tr in msg.transforms:
                t = tr.transform.translation
                pos = (float(t.x), float(t.y), float(t.z))
                if which == 'self':
                    self._self_gt = pos
                else:
                    self._tgt_gt = pos
        return cb

    def _on_detection(self, msg: TargetDetection) -> None:
        self._det_t = self._now()

    def _on_angle(self, msg: Float32) -> None:
        self._ang_t = self._now()

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


    # ==== главный цикл ====

    def _tick(self) -> None:
        if not self._enable:
            return
        now = self._now()
        det_fresh = (self._det_t is not None
                     and now - self._det_t < self._det_stale)
        ang_fresh = (self._ang_t is not None
                     and now - self._ang_t < self._ang_stale)
        if not (det_fresh or ang_fresh):
            if self._active:
                self._active = False
            if not self._parked:
                self._parked = True
                self._enqueue(('park',))
            return
        if self._self_gt is None or self._tgt_gt is None:
            return
        self._active = True
        self._parked = False
        # +X рамки — от цели на перехватчик (билборд к камере).
        dx = self._self_gt[0] - self._tgt_gt[0]
        dy = self._self_gt[1] - self._tgt_gt[1]
        dz = self._self_gt[2] - self._tgt_gt[2]
        self._enqueue(('pose', self._tgt_gt, quat_from_dir(dx, dy, dz)))

    def _enqueue(self, task) -> None:
        """В очередь — только свежее задание (старое вытесняется)."""
        try:
            while True:
                self._q.get_nowait()
        except queue.Empty:
            pass
        try:
            self._q.put_nowait(task)
        except queue.Full:
            pass

    # ==== gz service (в отдельном потоке) ====

    def _worker(self) -> None:
        while True:
            task = self._q.get()
            if not self._created:
                if not self._create():
                    continue
            if task[0] == 'park':
                self._set_pose((0.0, 0.0, self._park_z),
                               (0.0, 0.0, 0.0, 1.0))
            elif task[0] == 'pose':
                self._set_pose(task[1], task[2])

    def _sdf(self) -> str:
        """SDF рамки: 4 планки в плоскости Y-Z (нормаль — +X), static."""
        r, g, b = self._color
        s, t, d = self._size, self._bar, self._depth
        half = 0.5 * s
        bars = (
            ('top', (0.0, 0.0, half), (d, s, t)),
            ('bottom', (0.0, 0.0, -half), (d, s, t)),
            ('left', (0.0, half, 0.0), (d, t, s)),
            ('right', (0.0, -half, 0.0), (d, t, s)),
        )
        vis = ''
        for nm, (x, y, z), (sx, sy, sz) in bars:
            vis += (f"<visual name='{nm}'><pose>{x} {y} {z} 0 0 0</pose>"
                    f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size>'
                    '</box></geometry><material>'
                    f'<ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>'
                    f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
                    f'<emissive>{0.3 * r:.3f} {0.3 * g:.3f} {0.3 * b:.3f} 1'
                    '</emissive></material></visual>')
        return (f"<sdf version='1.11'><model name='{self._name}'>"
                f'<static>true</static><link name="l">{vis}</link>'
                '</model></sdf>')


    def _create(self) -> bool:
        """Одноразовое создание модели рамки в мире."""
        sdf = self._sdf()
        req = (f'name: "{self._name}" allow_renaming: false '
               f'sdf: "{sdf}"')
        ok = self._gz(f'/world/{self._world}/create',
                      'gz.msgs.EntityFactory', req)
        if ok:
            self._created = True
            self.get_logger().info('LockFrame: модель рамки создана в Gazebo')
        return ok

    def _set_pose(self, pos: tuple[float, float, float],
                  quat: tuple[float, float, float, float]) -> None:
        x, y, z = pos
        qx, qy, qz, qw = quat
        req = (f'name: "{self._name}" '
               f'position {{ x: {x:.3f} y: {y:.3f} z: {z:.3f} }} '
               f'orientation {{ x: {qx:.6f} y: {qy:.6f} z: {qz:.6f} '
               f'w: {qw:.6f} }}')
        self._gz(f'/world/{self._world}/set_pose', 'gz.msgs.Pose', req)

    def _gz(self, service: str, reqtype: str, req: str) -> bool:
        if self._fails > 20:
            return False
        try:
            r = subprocess.run(
                ['gz', 'service', '-s', service, '--reqtype', reqtype,
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '1500',
                 '--req', req],
                capture_output=True, text=True, timeout=8)
            # Успех = процесс вернул 0 (как в trail_node); содержимое ответа
            # у разных версий gz различается, на него не опираемся.
            if r.returncode != 0:
                self._fails += 1
                if self._fails <= 3:
                    self.get_logger().warning(
                        f'gz service {service}: rc={r.returncode} '
                        f'{r.stderr.strip()[:200]}')
                return False
            return True
        except (subprocess.TimeoutExpired, OSError) as exc:
            self._fails += 1
            if self._fails <= 3:
                self.get_logger().warning(f'gz service: {exc}')
            return False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LockFrameNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
