# interceptor — перехват воздушной цели (перехватчик → дрон-цель)

Воркспейс `interceptor_ws/` по ТЗ: математика наведения отделена от ROS
(`interceptor_core`), симуляторный слой (`interceptor_sim`), нода наведения
(`interceptor_guidance`), запуск/конфиг (`interceptor_bringup`).
Плюс сохранённое рабочее демо `interceptor_demo/` (ROS 2 Jazzy, PX4 v1.15.4,
Gazebo Harmonic, HSV-детектор, 24 pytest) — из него перенесены проверенные
рецепты (знак PN, `a/k_v`, rate-limit, offboard-последовательность, gz-мосты).

## Демо в SITL — запуск и результаты (проверено вживую 23.12.2026)

`interceptor_demo/` — двухбортный прогон в PX4 SITL + Gazebo Harmonic:
перехватчик `x500_depth` (борт 0) и цель `x500` + крыло 4.2 м (борт 1, старт на
5 с позже). После перехода в TERMINAL/FINAL на **таран по истинному курсу**
(collision course: `v = v_ц + close_speed·u_ЛВ`, оценка `v_ц = v_self + v_rel`
по радару) — **HIT в 3 прогонах из 3**, min `gt_dist` 0.90–0.99 м; до этой
правки (PN на текущее положение цели) было 4/6 при промахах 1.6–2.9 м.
Время до HIT 22–45 с. Подробности, метрики, грабли и скриншоты — в
[`interceptor_demo/README.md`](interceptor_demo/README.md).

    cd interceptor_demo
    bash scripts/run_demo.sh              # Gazebo GUI + QGC + авто-стоп после HIT
    bash scripts/run_demo.sh gui:=false   # headless (RTF ~100 %, быстрее)
    # опции: qgc:=false (без QGroundControl), auto:=false (не гасить сим после
    #        HIT), copy:=false (не копировать .ulg/CSV), zoom:=19 (зум карты QGC),
    #        limit:=360 (стоп по wall-времени, с; 0 = без лимита)

Одной командой поднимаются оба окна: Gazebo (`gui:=true`) и QGroundControl на
хосте (`setsid`, отдельная сессия — Ctrl+C его не убьёт). Скрипт сам ловит
`[HIT]` в логе, ждёт 10 с (DOWN), гасит px4/gz/агент/мосты в контейнере и
копирует свежие логи: `.ulg` → `~/QGroundControl/Logs/{000_interceptor,001_target}.ulg`,
CSV → `results/run-<дата>/`. Ctrl+C тоже гасит контейнер (раньше `docker exec`
не пробрасывал SIGINT и симуляция продолжала лететь), артефакты при этом
копируются.

**Карта — центр Варшавы.** В `worlds/interceptor.world` задан
`<spherical_coordinates>` (52.2297 N, 21.0122 E, ENU), поэтому борта в `.ulg`
и на карте QGC — в Варшаве (раньше gz/PX4 отдавали 0°,0° и всё «висело» в
Гвинейском заливе). Перед стартом QGC скрипт правит `QGroundControl.ini`
(`[FlightMapPosition]`: зум 19, центр Варшавы) — иначе карта открывалась на
масштабе «весь мир» и трек 60–100 м был не виден. Трек по `.ulg` в QGC:
`Q → Analyze → Log Viewer → Open .ulg → Map`; Fly View с треком —
`results/run-2026-12-23/shots/qgc_fly_view_warsaw_replay.png`.

Скрипт запускается С ХОСТА и заходит в контейнер `uav_mission` (`docker exec`):
там уже собраны пакет и PX4 v1.15.4 в `/workspaces/ROS2_Nav2_PX4_Gazebo`.
Внешние зависимости (в этот репозиторий не входят): `px4_msgs`, `uav_msgs`
(`TargetDetection`), `uav_perception`, `uav_sensors` (bridge-конфиг),
`ros_gz_bridge` + `ros_gz_interfaces`, ROS 2 Jazzy, Gazebo Harmonic.

Артефакты прогонов: `results/run-2026-12-23/` — CSV (`seek_run*.csv`),
скриншоты (`shots/*.png`), `.ulg`-логи PX4. `.ulg` (6 файлов, ~52 МБ) в git не
коммитятся — они в ассетах GitHub Release `v0.1.0`; PX4 пишет их в
`rootfs/{0,1}/log/<дата>/<ЧЧ_ММ_СС>.ulg` (см. «как забрать» в README демо).


## Структура

    interceptor_ws/src/
      interceptor_core/          математика БЕЗ ROS (numpy + stdlib, unittest)
        interceptor_core/
          pn.py                  3D-PN a = N·Vc·(omega×u), omega=(u×v_rel)/r,
                                 пиксели+гироскопы -> omega ЛВ, v_sp = speed·d + a/k_v,
                                 slew-лимитер, кватернионы, cam_basis
          tracker.py             Калман (центр+размер bbox, пропуски до 5 кадров),
                                 центроидный трекер TERMINAL, кроссфейд 0.5 с
          state_machine.py       6 состояний: SEARCH/STRIKE/TERMINAL/FINAL/
                                 RE_ATTACK/LOST + журнал переходов
          sensors.py             радар (σ=0.5 м + range-rate), синтетический сикер
                                 (pinhole, шум, пропуски, латентность, cam_off_range),
                                 наземное целеуказание (1 Гц)
          loop.py                собранная петля 50 Гц (общая для эпизода и ROS-ноды)
          episode.py             точечный 3-DOF эпизод: цель 50 м/с, 60 м,
                                 S-манёвры 150 м / 20 с на последних 2 км
          sweep.py               сетка Pk -> results/pk_sweep.csv
        test/                    47 unittest (без ROS): PN, трекеры, автомат, сенсоры,
                                 петля, эпизод, критерий «камера выкл. на 50 м»
      interceptor_sim/           target_mover (SetEntityPose 20 Гц), radar_node,
                                 seeker_stub (synth|hsv), ground_cue_node, own_state
      interceptor_guidance/      guidance_node (50 Гц; бэкенды mavros | px4_dds)
      interceptor_bringup/       launch, config/interceptor.yaml, world, модель цели,
                                 Dockerfile (Jazzy+Harmonic+MAVROS), scripts/
    results/pk_sweep.csv         Pk-сетка (15 конфигураций × 100 эпизодов)
    results/run-2026-12-23/      CSV/PNG прогонов демо (.ulg — в Release v0.1.0)
    REPORT.md                    отчёт: архитектура, допущения, проблемы (≤ 2 стр.)
    interceptor_demo/            рабочее демо (не ломали), см. его README
    LICENSE                      MIT

## Поток данных

    цель (кинематика 50 м/с, 60 м, S-манёвры) ──SetEntityPose──> Gazebo
        │ /sim/target_state (NED)
        ├──> radar_node      ──> /interceptor/radar_range (σ=0.5), /radar_range_rate
        ├──> seeker_stub     ──> /seeker/detections (bbox, 20 Гц), /seeker/boresight
        └──> ground_cue_node ──> /ground/cue (азимут/угол места, 1 Гц)

    своя телеметрия (MAVROS или px4_msgs) ──> /sim/own_state (NED)

    guidance_node (50 Гц): Калман+центроид -> omega ЛВ (пиксели+гироскопы)
        -> 3D-PN a = N·Vc·(omega×u) -> v_sp (a/k_v, slew < 2 м/с за шаг)
        -> setpoint в автопилот (mavros | px4_dds), /interceptor/state, CSV-лог

Контур управления использует ТОЛЬКО измерения: bbox, дальность/range-rate,
боресcайт сикера, целеуказание и свою телеметрию. GT есть только внутри
сенсоров-заглушек и в метриках харнесса.

## Топики

| Топик | Тип | Где | Примечание |
|---|---|---|---|
| `/seeker/detections` | `Float32MultiArray` [u,v,w,h,conf,t] | sim → guidance | bbox, 20 Гц |
| `/seeker/boresight` | `Float32MultiArray` [x,y,z] NED | sim → guidance | стабилизированный боресcайт |
| `/interceptor/radar_range` | `Float32` | sim → guidance | σ=0.5 м (TODO-HW: mmWave 60 ГГц) |
| `/interceptor/radar_range_rate` | `Float32` | sim → guidance | м/с, >0 — дальность растёт |
| `/ground/cue` | `Float32MultiArray` [bearing,elev,valid] | sim → guidance | 1 Гц (TODO-HW) |
| `/interceptor/lock_confirm` | `Bool` | оператор → guidance | подтверждение захвата |
| `/interceptor/state` | `String` | guidance | SEARCH/STRIKE/TERMINAL/FINAL/RE_ATTACK/LOST |
| `/sim/own_state`, `/sim/target_state` | `Float32MultiArray` | sim | GT-геометрия симулятора (NED) |

## Машина состояний

| Состояние | Условие входа | Команда |
|---|---|---|
| SEARCH | старт; из RE_ATTACK без целеуказания | курс/скорость (ручной подлёт) |
| STRIKE | подтверждение захвата + детекция | 3D-PN по omega ЛВ, Vc из радара |
| TERMINAL | `bbox_h/H > 0.35` | PN с кроссфейдом источника omega (0.5 с) |
| FINAL | дальность радара < 15 м | удержание последней команды PN |
| LOST | нет детекций > 5 кадров | удержание PN; радар ведёт (CPA/HIT) |
| RE_ATTACK | CPA (дальность растёт 0.4 с) | разворот на целеуказание (a_max) |

HIT — событие (не состояние): `range <= 1.0 м` по радару. После HIT состояние
не меняется. Переходы пишутся в CSV (`t, из, в, причина`).

## Запуск

    # 1) Тесты ядра (только numpy, ROS не нужен)
    cd interceptor_ws/src/interceptor_core && python3 -m unittest discover -s test -t . -v

    # 2) Pk-сетка -> results/pk_sweep.csv
    python3 -m interceptor_core.sweep --episodes 100 --out ../../../results/pk_sweep.csv
    python3 -m interceptor_core.sweep --quick --episodes 10      # смоук

    # 3) SITL (в контейнере; образ — interceptor_bringup/Dockerfile)
    bash interceptor_ws/scripts/build.sh
    bash interceptor_ws/scripts/run_sitl.sh
    bash interceptor_ws/scripts/run_sitl.sh backend:=px4_dds
    bash interceptor_ws/scripts/run_sitl.sh cam_off_range:=50.0

Сценарий SITL: перехватчик `x500` (PX4 instance 0) стартует с земли, в SEARCH
набирает 90 м (`cruise_alt`, 8 м/с) и идёт 70 м/с на север; цель `target_glider`
стартует в 1500 м севернее на 60 м и летит на юг 50 м/с с S-манёврами (окно
последних 2 км = весь полёт до перехвата). `auto_lock:=true` — заглушка
оператора (захват подтверждается автоматически через `lock_frames` детекций).


## Результаты Pk (results/pk_sweep.csv, 100 эпизодов/конфигурацию)

Цель 50 м/с, 60 м, S-манёвры 150 м / 20 с; перехватчик 70 м/с, `a_max=30 м/с²`,
начальная дальность 1200 м, камера 20 Гц (σ=1 px, пропуски 15%, латентность 60 мс).

| камера выкл. | N=3 Pk(5 м) | N=4 Pk(5 м) | N=5 Pk(5 м) | N=4 hit(1 м) |
|---|---|---|---|---|
| не выкл. | 0.90 | **0.98** | 0.99 | 0.93 |
| 15 м | 0.89 | 0.99 | 0.99 | 0.92 |
| 30 м | 0.94 | 0.95 | 1.00 | 0.89 |
| 50 м | 0.98 | **1.00** | 1.00 | 0.88 |
| 100 м | 0.47 | 0.52 | 0.66 | 0.08 |

* Критерий приёмки «потеря камеры на 50 м не снижает Pk более чем на 10 п.п.»
  выполнен: Pk(5 м) 0.98 → 1.00 (N=4), hit(1 м) 0.93 → 0.88 (−5 п.п.).
* Отключение камеры на 100 м даёт −46 п.п.: 0.8 с баллистики при Vc≈120 м/с
  против манёвра 1.5 g — честная цена потери канала наведения.
* `max_dv_step = 1.0 м/с` (лимитер) < 2 м/с на всех переходах.
* TERMINAL наступает на медианной дальности ≈19 м (> FINAL 15 м), FINAL ≈13.7 м.

## Ограничения и TODO-HW

* SITL-сцена (Gazebo + PX4 + MAVROS) в этой среде не запускалась: на хосте нет
  gz/colcon, образ `interceptor_bringup/Dockerfile` не собирался. Проверены
  юнит-тестами ядро (47 тестов) и Pk-сетка; ROS-слой проверен компиляцией и
  сверкой с рабочими рецептами `interceptor_demo`.
* Сенсоры — заглушки: `seeker_stub` synth (pinhole) / hsv (кадры), радар —
  GT+шум, целеуказание — GT+шум. Замены: RKNN-детектор на RK3588, mmWave 60 ГГц,
  наземный радар (см. TODO-HW в коде).
* Сикер моделируется гиростабилизированной платформой (`TrackingGimbal`):
  ЛВ измеряется относительно инерциальной базы; крен борта на кадр не влияет
  (в демо это делал `roll_compensate_px`).
* Кинематическая цель в Gazebo (`models/target_glider`, `gravity=false`)
  требует проверки `SetEntityPose` на 20 Гц в Harmonic; fallback — `gz service`.
* Подробности, допущения и найденные противоречия ТЗ — в `REPORT.md`.

