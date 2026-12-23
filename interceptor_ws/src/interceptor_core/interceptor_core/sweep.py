"""Прогон сетки конфигураций Pk -> results/pk_sweep.csv (без ROS).

Сетка (по умолчанию): отключение камеры по дальности cam_off_range in
{None, 100, 50, 30, 15} × N in {3, 4, 5}, цель с S-манёврами (150 м / 20 с),
по 100 эпизодов на конфигурацию (разные seed).

Запуск:
    python3 -m interceptor_core.sweep                  # полная сетка
    python3 -m interceptor_core.sweep --episodes 10    # быстрый смоук
    python3 -m interceptor_core.sweep --quick          # 3 конфигурации

Метрики: hit_1m (попадание по ТЗ, мин. дистанция < 1 м), pk_5m (критерий
приёмки, < 5 м), средняя/медианная мин. дистанция, время, число атак,
доля времени в LOST, максимальный скачок setpoint за шаг (критерий < 2 м/с).
"""
from __future__ import annotations

import argparse
import csv
import os
import statistics
from concurrent.futures import ProcessPoolExecutor

from .episode import EpisodeConfig, run_episode

__all__ = ['sweep_configs', 'run_sweep', 'main']

CAM_OFF_GRID = [None, 100.0, 50.0, 30.0, 15.0]
N_GRID = [3.0, 4.0, 5.0]


def sweep_configs(quick: bool = False) -> list[dict]:
    """Список конфигураций сетки (dict -> EpisodeConfig)."""
    if quick:
        return [
            dict(cam_off_range=None, N=4.0),
            dict(cam_off_range=50.0, N=4.0),
            dict(cam_off_range=None, N=4.0, s_maneuver=False),
        ]
    cfgs = []
    for cam_off in CAM_OFF_GRID:
        for n_pn in N_GRID:
            cfgs.append(dict(cam_off_range=cam_off, N=n_pn))
    return cfgs


def _run_one(job: tuple) -> dict:
    cfg_dict, seed = job
    cfg = EpisodeConfig(seed=seed, **cfg_dict)
    r = run_episode(cfg)
    return dict(
        hit_1m=1 if r.hit_1m else 0,
        pk_5m=1 if r.pk_5m else 0,
        min_dist=r.min_dist,
        t_end=r.t_end,
        attempts=r.attempts,
        lost_frac=r.lost_frac,
        max_dv_step=r.max_dv_step,
        terminal_range=r.terminal_range,
        final_range=r.final_range,
    )


def _median(xs):
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else float('nan')


def run_sweep(cfgs: list[dict], episodes: int, workers: int | None = None,
              progress: bool = True) -> list[dict]:
    """Прогнать сетку; вернуть строки результата (по одной на конфигурацию)."""
    workers = workers or (os.cpu_count() or 1)
    results: dict[int, list[dict]] = {i: [] for i in range(len(cfgs))}
    if workers <= 1:
        for i, cfg in enumerate(cfgs):
            for s in range(episodes):
                results[i].append(_run_one((cfg, s)))
            if progress:
                print(f'  [{i + 1}/{len(cfgs)}] {cfg}', flush=True)
    else:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            idx = 0
            for cfg in cfgs:
                chunk = [(cfg, s) for s in range(episodes)]
                for res in ex.map(_run_one, chunk):
                    results[idx].append(res)
                if progress:
                    print(f'  [{idx + 1}/{len(cfgs)}] {cfg}', flush=True)
                idx += 1
    rows = []
    for i, cfg in enumerate(cfgs):
        rs = results[i]
        n = len(rs)
        rows.append(dict(
            cam_off_range=cfg.get('cam_off_range'),
            N=cfg.get('N', 4.0),
            s_maneuver=int(cfg.get('s_maneuver', True)),
            episodes=n,
            hit_1m_rate=sum(r['hit_1m'] for r in rs) / n,
            pk_5m_rate=sum(r['pk_5m'] for r in rs) / n,
            min_dist_mean=statistics.fmean(r['min_dist'] for r in rs),
            min_dist_median=statistics.median(r['min_dist'] for r in rs),
            t_end_mean=statistics.fmean(r['t_end'] for r in rs),
            attempts_mean=statistics.fmean(r['attempts'] for r in rs),
            lost_frac_mean=statistics.fmean(r['lost_frac'] for r in rs),
            max_dv_step_max=max(r['max_dv_step'] for r in rs),
            terminal_range_median=_median([r['terminal_range'] for r in rs]),
            final_range_median=_median([r['final_range'] for r in rs]),
        ))
    return rows


CSV_COLUMNS = [
    'cam_off_range', 'N', 's_maneuver', 'episodes', 'hit_1m_rate', 'pk_5m_rate',
    'min_dist_mean', 'min_dist_median', 't_end_mean', 'attempts_mean',
    'lost_frac_mean', 'max_dv_step_max', 'terminal_range_median',
    'final_range_median',
]


def write_csv(rows: list[dict], path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        w.writeheader()
        for r in rows:
            out = dict(r)
            if out['cam_off_range'] is None:
                out['cam_off_range'] = 'off'      # камера не отключается
            w.writerow(out)


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description='Pk sweep (interceptor_core)')
    ap.add_argument('--episodes', type=int, default=100)
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--workers', type=int, default=None)
    ap.add_argument('--out', default='results/pk_sweep.csv')
    args = ap.parse_args(argv)
    cfgs = sweep_configs(quick=args.quick)
    print(f'Сетка: {len(cfgs)} конфигураций × {args.episodes} эпизодов, '
          f'workers={args.workers or os.cpu_count()}')
    rows = run_sweep(cfgs, args.episodes, workers=args.workers)
    write_csv(rows, args.out)
    print(f'\n{"cam_off":>8} {"N":>3} {"S-man":>5} {"hit_1m":>7} '
          f'{"pk_5m":>7} {"min_med":>8} {"t_mean":>7} {"att":>5} '
          f'{"lost":>6} {"maxdv":>6} {"term":>6} {"fin":>6}')
    for r in rows:
        co = 'off' if r['cam_off_range'] is None else f'{r["cam_off_range"]:.0f}'
        print(f'{co:>8} {r["N"]:>3.0f} {r["s_maneuver"]:>5} '
              f'{r["hit_1m_rate"]:>7.2f} {r["pk_5m_rate"]:>7.2f} '
              f'{r["min_dist_median"]:>8.2f} {r["t_end_mean"]:>7.1f} '
              f'{r["attempts_mean"]:>5.1f} {r["lost_frac_mean"]:>6.3f} '
              f'{r["max_dv_step_max"]:>6.2f} {r["terminal_range_median"]:>6.1f} '
              f'{r["final_range_median"]:>6.1f}')
    print(f'\nCSV: {args.out}')


if __name__ == '__main__':
    main()
