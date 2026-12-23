"""guidance_node — ROS-обёртка над interceptor_core.loop (50 Гц).

Входы (только измерения, без GT):
    /seeker/detections   Float32MultiArray [u, v, w, h, conf, t_frame]  (20 Гц)
    /seeker/boresight    Float32MultiArray [x, y, z] (NED, стабилизированный)
    /interceptor/radar_range        Float32 (м, σ=0.5)
    /interceptor/radar_range_rate   Float32 (м/с, >0 — дальность растёт)
    /ground/cue          Float32MultiArray [bearing, elev, valid]  (1 Гц)
    /interceptor/lock_confirm  Bool (подтверждение захвата оператором)

Выходы:
    скоростной setpoint в автопилот (бэкенд mavros | px4_dds),
    /interceptor/state   String (SEARCH/STRIKE/TERMINAL/FINAL/RE_ATTACK/LOST),
    CSV-лог: log_dir/guidance_YYYYmmdd_HHMMSS.csv (переходы + телеметрия).

Последовательность ввода в offboard: стрим setpoint -> ARM -> OFFBOARD
(ретраи 1 Гц до подтверждения по статусу), как в interceptor_demo.
"""
from __future__ import annotations

import csv
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from interceptor_core.loop import GuidanceLoop, LoopConfig, OwnState
from interceptor_core.pn import cam_basis
from interceptor_core.sensors import Detection, GroundCue, RadarSample

from .backends import make_backend

__all__ = ['GuidanceNode', 'main']


class GuidanceNode(Node):
    def __init__(self) -> None:
        super().__init__('guidance_node')
        d = self.declare_parameter
        d('backend', 'mavros')               # 'mavros' | 'px4_dds'
        d('mavros_ns', '/mavros')
        d('fmu_prefix', '/px4_0')
        d('loop_hz', 50.0)
        d('auto_lock', True)                 # заглушка оператора (sim)
        d('log_dir', '/tmp/interceptor_logs')
        d('fx', 1600.0)
        d('fy', 1600.0)
        d('img_w', 1280)
        d('img_h', 720)
        d('n_pn', 4.0)
        d('v_cruise', 70.0)
        d('v_max', 90.0)
        d('a_max', 30.0)
        d('k_v', 4.0)
        d('los_rate_tau', 0.15)
        d('crossfade_time', 0.5)
        d('max_dv_per_step', 1.0)
        d('bbox_terminal_frac', 0.35)
        d('final_dist', 15.0)
        d('hit_dist', 1.0)
        d('lost_frames', 5)
        d('cam_period', 0.05)
        d('cpa_confirm_time', 0.4)
        d('cpa_rate_eps', 1.0)
        d('reattack_timeout', 8.0)
        d('reattack_min_time', 0.5)
        d('lock_frames', 3)
        d('cue_timeout', 2.5)
        d('cruise_alt', 90.0)                # набор высоты в SEARCH (SITL)
        d('climb_speed', 8.0)
        p = self.get_parameter
        self.cfg = LoopConfig(
            N=float(p('n_pn').value), v_cruise=float(p('v_cruise').value),
            v_max=float(p('v_max').value), a_max=float(p('a_max').value),
            k_v=float(p('k_v').value),
            los_rate_tau=float(p('los_rate_tau').value),
            crossfade_time=float(p('crossfade_time').value),
            max_dv_per_step=float(p('max_dv_per_step').value),
            bbox_terminal_frac=float(p('bbox_terminal_frac').value),
            final_dist=float(p('final_dist').value),
            hit_dist=float(p('hit_dist').value),
            lost_frames=int(p('lost_frames').value),
            cam_period=float(p('cam_period').value),
            cpa_confirm_time=float(p('cpa_confirm_time').value),
            cpa_rate_eps=float(p('cpa_rate_eps').value),
            reattack_timeout=float(p('reattack_timeout').value),
            reattack_min_time=float(p('reattack_min_time').value),
            lock_frames=int(p('lock_frames').value),
            control_dt=1.0 / float(p('loop_hz').value),
            fx=float(p('fx').value), fy=float(p('fy').value),
            img_w=int(p('img_w').value), img_h=int(p('img_h').value),
            cue_timeout=float(p('cue_timeout').value),
            cruise_alt=float(p('cruise_alt').value),
            climb_speed=float(p('climb_speed').value))
        self.dt = self.cfg.control_dt
        self.auto_lock = bool(p('auto_lock').value)
        self.backend = make_backend(
            self, str(p('backend').value), str(p('fmu_prefix').value),
            str(p('mavros_ns').value))
        self.loop = GuidanceLoop(self.cfg)
        self._det = None
        self._bore = None
        self._r_cam_prev = None
        self._radar = None
        self._radar_new = False
        self._cue = None
        self._lock = False
        self._hit_logged = False

        # --- подписки на измерения ---
        self.create_subscription(Float32MultiArray, '/seeker/detections',
                                 self._on_det, 10)
        self.create_subscription(Float32MultiArray, '/seeker/boresight',
                                 self._on_bore, 10)
        self.create_subscription(Float32, '/interceptor/radar_range',
                                 self._on_range, 10)
        self.create_subscription(Float32, '/interceptor/radar_range_rate',
                                 self._on_range_rate, 10)
        self.create_subscription(Float32MultiArray, '/ground/cue',
                                 self._on_cue, 10)
        self.create_subscription(Bool, '/interceptor/lock_confirm',
                                 self._on_lock, 10)
        self.state_pub = self.create_publisher(String, '/interceptor/state', 10)

        # --- CSV-лог ---
        log_dir = str(p('log_dir').value)
        os.makedirs(log_dir, exist_ok=True)
        fname = os.path.join(
            log_dir, f'guidance_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        self._csv = open(fname, 'w', newline='')          # noqa: SIM115
        self._csv_wr = csv.writer(self._csv)
        self._csv_wr.writerow(['t', 'state', 'event', 'range', 'range_rate',
                               'vc', 'omega', 'a_cmd', 'vx', 'vy', 'vz',
                               'alpha', 'bbox_h_frac'])
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'guidance_node: backend={p("backend").value}, N={self.cfg.N}, '
            f'v_cruise={self.cfg.v_cruise}, a_max={self.cfg.a_max}, '
            f'лог {fname}')

    # ---- callbacks измерений ----
    def _on_det(self, msg: Float32MultiArray) -> None:
        d = list(msg.data)
        if len(d) < 5:
            return
        t_frame = float(d[5]) if len(d) > 5 and d[5] > 0.0 else \
            self.get_clock().now().nanoseconds * 1e-9
        self._det = Detection(t=t_frame, u=d[0], v=d[1], w=d[2], h=d[3],
                              conf=d[4])

    def _on_bore(self, msg: Float32MultiArray) -> None:
        d = list(msg.data)
        if len(d) >= 3:
            self._bore = np.array(d[:3], float)

    def _on_range(self, msg: Float32) -> None:
        r = float(msg.data)
        rr = self._radar.range_rate if self._radar is not None else 0.0
        self._radar = RadarSample(t=self._now(), range_m=r, range_rate=rr)
        self._radar_new = True

    def _on_range_rate(self, msg: Float32) -> None:
        rr = float(msg.data)
        r = self._radar.range_m if self._radar is not None else 0.0
        self._radar = RadarSample(t=self._now(), range_m=r, range_rate=rr)
        self._radar_new = True

    def _on_cue(self, msg: Float32MultiArray) -> None:
        d = list(msg.data)
        if len(d) >= 2:
            self._cue = GroundCue(t=self._now(), bearing=d[0], elev=d[1],
                                  valid=bool(d[2] > 0.5) if len(d) > 2 else True)

    def _on_lock(self, msg: Bool) -> None:
        self._lock = bool(msg.data)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


    # ---- такт 50 Гц ----
    def _tick(self) -> None:
        t = self._now()
        st = self.backend.own_state()
        if st is None:
            return
        p_ned, v_ned = st
        # кадр камеры: стабилизированный боресcайт сикера (fallback — по
        # направлению скорости); угловая скорость кадра — из двух матриц
        if self._bore is not None:
            r_cam = cam_basis(self._bore, 0.0)
        else:
            r_cam = cam_basis(v_ned, 0.0)
        if self._r_cam_prev is None:
            self._r_cam_prev = r_cam
        dR = r_cam @ self._r_cam_prev.T
        omega_cam = np.array([dR[2, 1] - dR[1, 2],
                              dR[0, 2] - dR[2, 0],
                              dR[1, 0] - dR[0, 1]]) / (2.0 * max(self.dt, 1e-6))
        self._r_cam_prev = r_cam
        own = OwnState(p=p_ned, v=v_ned, r_cam_to_ned=r_cam,
                       omega_cam_frame=omega_cam)
        det = self._det
        self._det = None
        radar = self._radar if self._radar_new else None
        self._radar_new = False
        out = self.loop.update(t, own, det=det, radar=radar,
                               lock_confirm=self._lock, cue=self._cue,
                               auto_lock=self.auto_lock)
        # offboard: стрим setpoint (идёт ниже) -> ARM -> OFFBOARD
        self.backend.ensure_offboard(t)
        sp = out.v_sp
        speed = float(np.linalg.norm(sp))
        yaw_ned = float(np.arctan2(sp[1], sp[0])) if speed > 0.5 else 0.0
        self.backend.publish_setpoint(sp, yaw_ned)
        self.state_pub.publish(String(data=out.state))
        self._log(t, out)
        if out.hit and not self._hit_logged:
            self._hit_logged = True
            self.get_logger().info(
                f'[{out.state}] ЦЕЛЬ ПОРАЖЕНА (range={out.range_m:.2f} м)')

    def _log(self, t: float, out) -> None:
        if not out.event and int(t / self.dt) % 10 != 0:
            return
        self._csv_wr.writerow([
            f'{t:.3f}', out.state, out.event, out.range_m,
            self._radar.range_rate if self._radar is not None else '',
            f'{out.vc:.2f}', f'{float(np.linalg.norm(out.omega_ned)):.4f}',
            f'{float(np.linalg.norm(out.a_cmd)):.2f}',
            f'{out.v_sp[0]:.2f}', f'{out.v_sp[1]:.2f}', f'{out.v_sp[2]:.2f}',
            f'{out.alpha:.2f}', f'{self.loop.bbox_h_frac:.2f}'])
        self._csv.flush()
        if out.event:
            r_s = (f'{out.range_m:.1f}' if out.range_m is not None
                   else 'n/a')
            self.get_logger().info(f'[{out.state}] {out.event} r={r_s}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GuidanceNode()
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

