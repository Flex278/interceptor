"""Хвосты траекторий бортов (визуализация в Gazebo GUI).

Подписывается на GT-позы бортов (pose_bridge: /model/<имя>/pose ->
tf2_msgs/TFMessage, координаты мира Gazebo, ENU) и через CLI
``gz service`` ставит статические боксы-сегменты цвета борта:
перехватчик — оранжевый, цель — красный. Хвост ограничен max_len:
старые сегменты удаляются сервисом /world/<мир>/remove. Все сегменты —
runtime-сущности мира, при перезапуске launch исчезают сами.

Скорости перехвата 18-22 м/с: при gap 2 м сегменты идут пачками, поэтому
спавн/удаление выполняет пул потоков (workers) — каждый вызов `gz service`
это отдельный процесс (~0.1-0.3 с).
"""
from __future__ import annotations

import math
import queue
import subprocess
import threading
from collections import deque

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from interceptor_demo.intercept_utils import quat_from_dir


class TrailNode(Node):
    """Ставит цветные сегменты-боксы вдоль траектории каждого борта."""

    def __init__(self) -> None:
        super().__init__('interceptor_trail')
        gp = self.declare_parameter
        self._enable = bool(gp('enable', True).value)
        self._dt = float(gp('dt', 0.5).value)
        self._gap = float(gp('gap', 1.5).value)
        self._max_len = int(gp('max_len', 60).value)
        self._width = float(gp('width', 0.10).value)
        self._world = str(gp('world', 'interceptor').value)
        self._color_i = tuple(float(v) for v in
                              gp('color_i', [1.0, 0.45, 0.05]).value)
        self._color_t = tuple(float(v) for v in
                              gp('color_t', [0.85, 0.10, 0.10]).value)
        self._drones = {
            'i': {'topic': str(gp('topic_i', '/model/x500_depth_0/pose').value),
                  'color': self._color_i, 'cur': None, 'anchor': None,
                  'cnt': 0, 'names': deque()},
            't': {'topic': str(gp('topic_t', '/model/x500_1/pose').value),
                  'color': self._color_t, 'cur': None, 'anchor': None,
                  'cnt': 0, 'names': deque()},
        }
        for key, d in self._drones.items():
            self.create_subscription(TFMessage, d['topic'],
                                     self._make_cb(key), 10)
        self._fails = 0
        self._lock = threading.Lock()       # имена/счётчики сегментов
        self._q: queue.Queue = queue.Queue(maxsize=256)
        # Пул воркеров: каждый сегмент = отдельный процесс `gz service`
        # (~0.1-0.3 с), при 18-22 м/с и gap 2 м сегменты идут пачками —
        # 3 потока успевают рисовать хвост без отставания.
        self._n_workers = int(gp('workers', 3).value)
        for i in range(max(1, self._n_workers)):
            threading.Thread(target=self._worker, name=f'trail_w{i}',
                             daemon=True).start()
        self.create_timer(self._dt, self._tick)
        self.get_logger().info(
            'Trail: '
            f'i={self._drones["i"]["topic"]} t={self._drones["t"]["topic"]} '
            f'dt={self._dt} gap={self._gap} м max={self._max_len} '
            f'workers={self._n_workers}')

    # ==== подписки / главный цикл ====

    def _make_cb(self, key: str):
        def cb(msg: TFMessage) -> None:
            for tr in msg.transforms:
                t = tr.transform.translation
                self._drones[key]['cur'] = (float(t.x), float(t.y),
                                            float(t.z))
        return cb

    def _tick(self) -> None:
        if not self._enable:
            return
        for key, d in self._drones.items():
            cur = d['cur']
            if cur is None:
                continue
            if d['anchor'] is None:
                d['anchor'] = cur
                continue
            ax, ay, az = d['anchor']
            dx, dy, dz = cur[0] - ax, cur[1] - ay, cur[2] - az
            if math.sqrt(dx * dx + dy * dy + dz * dz) >= self._gap:
                self._put(('spawn', key, d['anchor'], cur))
                d['anchor'] = cur

    # ==== spawn / remove через gz service ====

    def _put(self, task) -> None:
        try:
            self._q.put_nowait(task)
        except queue.Full:
            pass


    def _worker(self) -> None:
        while True:
            task = self._q.get()
            if task[0] == 'spawn':
                self._spawn(task[1], task[2], task[3])
            elif task[0] == 'remove':
                self._gz('/world/%s/remove' % self._world,
                         'gz.msgs.Entity', f'name: "{task[1]}" type: MODEL')

    def _spawn(self, key: str, p1: tuple, p2: tuple) -> None:
        d = self._drones[key]
        with self._lock:
            name = f'trail_{key}_{d["cnt"]:05d}'
            d['cnt'] += 1
            d['names'].append(name)
            if len(d['names']) > self._max_len:
                self._put(('remove', d['names'].popleft()))
        ax, ay, az = p1
        bx, by, bz = p2
        length = math.sqrt((bx - ax) ** 2 + (by - ay) ** 2
                           + (bz - az) ** 2) + self._width
        mx, my, mz = (ax + bx) / 2, (ay + by) / 2, (az + bz) / 2
        qx, qy, qz, qw = quat_from_dir(bx - ax, by - ay, bz - az)
        r, g, b = d['color']
        w = self._width
        sdf = (f"<sdf version='1.11'><model name='{name}'>"
               f"<static>true</static><link name='l'><visual name='v'>"
               f"<geometry><box><size>{length:.3f} {w:.3f} {w:.3f}</size>"
               f'</box></geometry><material>'
               f'<ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>'
               f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
               f'<emissive>{0.3 * r:.3f} {0.3 * g:.3f} {0.3 * b:.3f} 1'
               f'</emissive></material></visual></link></model></sdf>')
        req = (f'name: "{name}" allow_renaming: false '
               f'pose {{ position {{ x: {mx:.3f} y: {my:.3f} z: {mz:.3f} }} '
               f'orientation {{ x: {qx:.6f} y: {qy:.6f} z: {qz:.6f} '
               f'w: {qw:.6f} }} }} sdf: "{sdf}"')
        self._gz('/world/%s/create' % self._world,
                 'gz.msgs.EntityFactory', req)

    def _gz(self, service: str, reqtype: str, req: str) -> None:
        if self._fails > 20:
            return
        try:
            r = subprocess.run(
                ['gz', 'service', '-s', service, '--reqtype', reqtype,
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '1500',
                 '--req', req],
                capture_output=True, text=True, timeout=8)
            if r.returncode != 0:
                self._fails += 1
                if self._fails <= 3:
                    self.get_logger().warning(
                        f'gz service {service}: rc={r.returncode} '
                        f'{r.stderr.strip()[:200]}')
        except (subprocess.TimeoutExpired, OSError) as exc:
            self._fails += 1
            if self._fails <= 3:
                self.get_logger().warning(f'gz service: {exc}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrailNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
