"""interceptor_core — математика перехвата без ROS (numpy + stdlib).

Модули:
    pn.py            — 3D-PN (a = N·Vc·(omega×u)), пиксели -> omega ЛВ,
                       скоростной setpoint (a/k_v), slew-лимитер, кватернионы;
    tracker.py       — Калман (центр+размер bbox, пропуски до 5 кадров),
                       центроидный трекер TERMINAL, кроссфейд источников;
    state_machine.py — 6 состояний (SEARCH/STRIKE/TERMINAL/FINAL/RE_ATTACK/LOST);
    sensors.py       — радар (sigma=0.5 м + range-rate), синтетический сикер
                       (pinhole, шум, пропуски, латентность, cam_off_range),
                       наземное целеуказание;
    loop.py          — собранная петля 50 Гц (используется и симулятором,
                       и ROS-нодой guidance_node);
    episode.py       — точечный 3-DOF эпизод перехвата (цель 50 м/с, 60 м,
                       S-манёвры 150 м / 20 с на последних 2 км);
    sweep.py         — прогон сетки конфигураций -> results/pk_sweep.csv.
"""

__version__ = '1.0.0'
