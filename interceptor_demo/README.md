# interceptor_demo — камерный перехват воздушной цели (демо, симуляция)

Пакет демо по ТЗ-промту `../interceptor_solution/prompt_demo.md`.
Разрабатывается НА ХОСТЕ (эта папка — источник истины), синхронизируется
в контейнер `uav_mission` и собирается colcon'ом внутри
(`scripts/sync_and_build.sh` = docker cp + colcon build + pytest;
если папка в контейнере — bind-mount, копирование пропускается).

## Схема

    px4_1 «ЦЕЛЬ» (x500 + крыло 4.2 м, MAV_SYS_ID=2) — offboard: маршрут + S-манёвры
    px4_0 «ПЕРЕХВАТЧИК» (x500_depth, MAV_SYS_ID=1) — камера OakD-Lite 640x360 (fx≈465.7)

    /camera/image_raw ──> interceptor_detector ──> /interceptor/detections (bbox)
                                                  │      └─> /interceptor/annotated_image (рамка)
                      interceptor_seek: Калман -> LOS-rate (крен-компенсация)
                                        -> PN a = N·Vc·λ̇ -> v_lat = a/k_v
                                        -> /fmu/in/trajectory_setpoint
                                                  │
    /interceptor/radar_range (+bearing/elev) ─────┤  наведение и триггеры FINAL/CPA
    /interceptor/gt_dist + /world/interceptor/contact (Contacts) ─┘ ТОЛЬКО событие HIT

## Структура

    interceptor_demo/            ROS 2 пакет (ament_python)
      interceptor_demo/          код
        pn_math.py               чистая математика (Калман/LOS/PN) — pytest
        intercept_utils.py       чистые утилиты (quat_from_dir, lock_approach_speed,
                                 contact_between, distance3, wrap_pi) — pytest
        detector_node.py         HSV-детектор цели -> /interceptor/detections
        seek_node.py             машина состояний + PN-петля -> setpoints
        radar_stub_node.py       GT-дальность + шум σ=0.5 -> /interceptor/radar_range
        target_mission_node.py   цель px4_1: маршрут + S-манёвры
        trail_node.py            хвосты траекторий бортов в Gazebo (gz service)
        lock_frame_node.py       голубая рамка захвата вокруг цели в Gazebo
      config/interceptor.yaml    параметры всех узлов
      launch/                    interceptor.launch.py (2 борта + агент + мосты)
      worlds/interceptor.world   минимальный мир (+система Sensors для камеры)
      test/                      юнит-тесты чистой математики (pytest)
      scripts/sync_and_build.sh  синк с контейнером + сборка + pytest
      scripts/patch_px4_models.sh  PosePublisher + крыло цели 4.2 м (B3a)
      scripts/patch_px4_params.sh  скоростные параметры PX4 (MPC_XY_VEL_MAX 25 ...)

## Геометрия сцены и запуск

Мир стартует отдельно (`gz sim -r -s worlds/interceptor.world`), оба PX4 SITL
запускаются напрямую (bin/px4, PX4_GZ_STANDALONE=1) — как это делает make/gz
цель PX4 (simulation-gazebo). Позы спавна задаёт PX4_GZ_MODEL_POSE (ENU, gz yaw):

    перехватчик x500_depth_0:  gz (0,0)     gz yaw 90°  -> NED курс 0 (север)
    цель      x500_1:          gz (40,60)   gz yaw 90°  -> курс 270 (запад) задаёт нода

Цель — СТОКОВЫЙ x500 с КРАСНЫМ бортом (x500_base: diffuse 0.95 0.02 0.02) плюс
красный шелл «крылатой ракеты»: крыло 4.2 м, фюзеляж 1.5 м, стабилизатор 1.4 м,
киль 0.5 м (link `wing_shell` на fixed-joint к base_link, масса 0.05 кг —
динамика x500 не меняется; коллизии шелла дают физический контакт при таране).
Патч: `scripts/patch_px4_models.sh` (идемпотентно, `--revert` снимает крыло,
оригинал в `x500/model.sdf.orig`). HSV-детектор работает в красном диапазоне
с переходом через 1.0 (h_lo 0.96 > h_hi 0.06 — wrap-ветка в детекторе).

Борт 1 стартует на 5 с ПОЗЖЕ борта 0: логгер PX4 пишет `.ulg` с именем
`%H_%M_%S.ulg` в общий rootfs/log, поэтому при одновременном старте один лог
затирал бы другой. Разнесённый старт даёт ДВА `.ulg` за прогон.


## Запуск

Отдельных шагов «поднять мир / поднять PX4» нет — launch делает всё сам
(gz server -> PX4 #0 + MicroXRCEAgent + мосты -> 6 нод -> PX4 #1 «цель»).

    # (хост) контейнер уже поднят: docker ps --filter name=uav_mission
    docker exec -it uav_mission bash

    source /opt/ros/jazzy/setup.bash
    source /workspaces/ROS2_Nav2_PX4_Gazebo/install/setup.bash

    # 1) чистим остатки прошлых прогонов (PID namespace общий с хостом —
    #    pkill бьёт по нашим процессам, на хосте px4/gz не крутятся)
    pkill -f 'bin/px4'; pkill -f 'gz sim'; pkill -f MicroXRCEAgent
    pkill -f parameter_bridge; sleep 2

    # 2) прогон (~75 с, Ctrl-C для остановки)
    ros2 launch interceptor_demo interceptor.launch.py             # headless
    # ros2 launch interceptor_demo interceptor.launch.py gui:=true # окно Gazebo (:0, llvmpipe ~35 % RTF)

Таймлайн: gz server (t=0), PX4 #0 + агент + мосты (t=3), ноды (t=5), PX4 #1
«цель» (t=8); в логе `STATE -> LOCK/STRIKE/TERMINAL/FINAL/HIT/DOWN`, HIT
обычно 25-70 с, DOWN через ~0.5 с.

То же одной командой с хоста (из папки `interceptor_demo`) — **Gazebo и
QGroundControl открываются одновременно**:

    bash scripts/run_demo.sh                 # Gazebo GUI + QGC + авто-стоп после HIT
    bash scripts/run_demo.sh gui:=false      # headless (RTF ~100 %, быстрее)
    # опции: qgc:=false (без QGC), auto:=false (не гасить сим после HIT),
    #        copy:=false (не копировать .ulg/CSV)

Что делает скрипт: стартует QGC (`setsid`, своя сессия — Ctrl+C скрипта его не
тронет), чистит остатки, запускает `ros2 launch … gui:=true`, дублирует вывод в
`/tmp/interceptor_demo_run.log`, после `[HIT]` ждёт 10 с (DOWN), гасит
px4/gz/агент/мосты и копирует свежие `.ulg` в
`~/QGroundControl/Logs/{000_interceptor,001_target}.ulg`, CSV — в
`results/run-<дата>/`. Ctrl+C тоже гасит контейнер (`docker exec` не
пробрасывает SIGINT, поэтому `pkill` делает сам скрипт).

ВНИМАНИЕ: GUI Gazebo на llvmpipe даёт RTF ~35 %, т.е. симуляционные 80 с идут
~3.5 мин реального времени; `gui:=false` — вдвое-втрое быстрее.

Отладка во втором терминале контейнера (после тех же `source`):

    ros2 topic list | grep interceptor
    ros2 topic echo /interceptor/state
    ros2 topic hz /interceptor/radar_range

Результаты и как их забрать:

    ls -lt /tmp/interceptor_logs | head -3        # seek_YYYYMMDD_HHMMSS.csv
    cd /workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot/build/px4_sitl_default/rootfs
    ls -lt 0/log/$(date +%F)/ | head -3           # перехватчик (борт 0)
    ls -lt 1/log/$(date +%F)/ | head -3           # цель (борт 1), на 5 с позже

`<дата>` и `<ЧЧ_ММ_СС>` — это **шаблон** имени ([логгер PX4](https://github.com/PX4/PX4-Autopilot)
пишет `%F/%H_%M_%S.ulg`, реально: `0/log/2026-12-23/09_11_32.ulg`). В команду его
подставлять нельзя: `<` в bash — перенаправление stdin, отсюда
«Нет такого файла или каталога». На хосте забирать свежие логи так (пути
находятся сами, кладём туда, где QGC 5.1.4 открывает диалог — `Logs`):

    ROOTFS=/workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot/build/px4_sitl_default/rootfs
    for i in 0 1; do
        f=$(docker exec uav_mission bash -c "ls -t $ROOTFS/$i/log/*/*.ulg | head -1")
        n=$([ "$i" = 0 ] && echo 000_interceptor.ulg || echo 001_target.ulg)
        docker cp "uav_mission:$f" "$HOME/QGroundControl/Logs/$n"
    done

Либо конкретный файл (имя взять из `ls -lt` выше):

    docker cp uav_mission:/workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/2026-12-23/09_11_32.ulg \
              ~/QGroundControl/Logs/000_interceptor_run16_0.ulg

Патчи PX4 (`patch_px4_models.sh` — крыло 4.2 м, `patch_px4_params.sh` —
скоростные параметры) уже применены в слое контейнера/bind-mount `models/`;
повторно запускать не нужно (идемпотентны). Старый прототип
`interceptor_ws/scripts/run_sitl.sh` — другой контейнер/MAVROS, для этого демо
НЕ использовать.

Скорости перехвата (base_speed 18 м/с, v_max 22 м/с) требуют патча параметров
PX4: `MPC_XY_VEL_MAX 25`, `MPC_TILTMAX_AIR 60`, `MPC_XY_VEL_P_ACC 2.5`,
`MPC_ACC_HOR 10`, `MPC_Z_VEL_MAX_UP 5`, `MPC_Z_VEL_MAX_DN 4` (штатные 12 м/с и
45° не дают догнать цель 8 м/с + S-манёвр ±8 м/с).

## Машина состояний

    TAKEOFF -> LOCK (непрерывный радар-подход по bearing/elev: скорость
            min(дальность, 18) — быстро на подлёте, у цели медленнее, чтобы
            камера успела взять цель; захват = ≥3 кадров HSV; проскок
            r<=6 м без захвата -> REATTACK)
            -> STRIKE (PN по камере, base_speed=18, v_max=22, a_max=18;
               CAMERA_LOST — не замирание, а погоня по радарным bearing/elev)
            -> TERMINAL (bbox>0.45H ИЛИ r<=25 м: кроссфейд PN камеры -> PN
               радара, сближение ~final_close_speed=5 м/с — на 18 м/с до цели
               остаётся 0.6 с при лаге контура скорости PX4 τ≈0.4 с)
            -> FINAL (r<=10 м: активный таран, PN по радарным углам 30 Гц
               (a = N·Vc·bearing_rate), ход = v_ц + final_close_speed)
            -> HIT (событие: контакт Gazebo «x500_depth_0 — x500_1» ИЛИ
               gt_dist <= 1.0 м) -> DISARM -> DOWN (оба борта падают)
    промах (CPA: range_rate>0.5 м/с дольше 1 с, только ближе cpa_max_range=40 м)
    -> REATTACK: отход 2 с от цели (обратный азимут), затем снова радар-подход
    -> STRIKE.

## Визуализация траекторий

* **Gazebo GUI (онлайн):** `trail_node` ставит боксы-сегменты по GT-позам
  бортов (оранжевый — перехватчик, красный — цель; `dt 0.4`, `gap 2 м`,
  хвост 60 сегментов, 3 потока на `gz service`).
* **Рамка захвата:** `lock_frame_node` — голубая рамка 3 м вокруг цели
  (билборд к камере, 5 Гц через `/world/interceptor/set_pose`), видна при
  свежих детекциях/радарных углах, иначе паркуется под землю (z=-100).
  Плюс рамка на кадре `/interceptor/annotated_image` (зелёная — поиск,
  жёлтая — захват).
* **После полёта (QGroundControl 5.1.4, `~/QGroundControl/v5.1.4/`):**
  PX4 v1.15.4 пишет `.ulg` на борт:
  `PX4-Autopilot/build/px4_sitl_default/rootfs/<инстанс>/log/<дата>/*.ulg`
  (шаблон: `rootfs/0/log/2026-12-23/09_11_32.ulg`;
  (`rootfs/0/log/...` — перехватчик, `rootfs/1/log/...` — цель; старт цели на
  5 с позже даёт разные имена и в общем логе).
  **Трек по `.ulg` (проверено 23.12 в 5.1.4):** меню `Q` (логотип слева
  вверху) -> `Analyze` -> `Log Viewer` -> `Open .ulg` -> диалог «Select log
  file» (открывается в `~/QGroundControl/Logs`, фильтр «PX4 ULog Files»; туда
  скопированы `000_interceptor_run16_0.ulg` и `001_target_run16_1.ulg`) ->
  вкладка **Map**: красная траектория + жёлтая точка, линейка масштаба, ниже
  график `vehicle_global_position.alt`. `Charting` — таймлайн режимов
  (35.4 с, Offboard; `Fields: 1017, Parameters: 982, Events: 3`),
  `Parameters`, `Messages` — там же. Оговорки: план плоский (по `lat/lon`, без
  подложки карты — тайлы не грузятся), оба борта одним цветом, лог грузится
  один за раз (`Clear` -> `Open .ulg`). Скриншоты:
  `results/run-2026-12-23/shots/qgc_logviewer_map_interceptor.png` и
  `qgc_logviewer_map_target.png`.
  **`Fly View -> Log Replay` (панель внизу) работает ТОЛЬКО с `.tlog`**:
  `LogReplayWorker::_readNextMavlinkMessage` читает MAVLink-поток, а диалог
  «Select Telemetery Log» фильтрует по `telemetryFileExtension` (`*.tlog`,
  есть пункт «All Files (*)`, но `.ulg` в реплее всё равно ничего не даст).
  `.tlog` пишется QGC только при живом MAVLink-соединении: у PX4 SITL GCS-линк
  на `18570+instance` (`px4-rc.mavlink`), а Link0 в QGC смотрит на 14550 —
  поэтому в прогонах 23.12 `.tlog` нет. Чтобы получить `.tlog`: добавить в QGC
  UDP-линк `127.0.0.1:18570` (борт 0) / `18571` (борт 1) и прогнать демо при
  открытом QGC.
  **ADSB-диалог при старте** («ADSB Server Error: Отказано в соединении»):
  в `QGroundControl.ini` было `[ADSBVehicleManager] adsbServerConnectEnabled=true`
  (дефолт 5.1.4 — `false`; значение с портом 5760 унаследовано от старого
  профиля 5.0.8) — выставлено `false`, диалог больше не появляется.
  Старый 5.0.8 сохранён как `QGroundControl-5.0.8-x86_64.AppImage`, настройки
  связи (`~/.config/QGroundControl/QGroundControl.ini`: autoConnectUDP, Link0
  UDP 14550) переносятся между версиями как есть.

## Жёсткое правило честности

GT-позиция цели НЕ входит в контур управления перехватчиком: только радарные
range/bearing/elev с шумом (radar_stub — как у реального mmWave-радара) и
метрика min_dist. GT-каналы `/interceptor/gt_dist` (без шума) и контакты
Gazebo используются ТОЛЬКО как событие/метрика HIT и в логах. Нарушение делает
демо недействительным.

## Осознанное отступление от ТЗ

Связь с PX4 — px4_msgs через MicroXRCE-DDS, БЕЗ MAVROS (стек контейнера).
Решение о MAVROS для полной версии ТЗ принимается отдельно.

## Результаты прогонов (2026-12-23, headless)

    ros2 launch interceptor_demo interceptor.launch.py   # один прогон ~75 с

| прогон | заходов (RE-ATTACK) | HIT | min `gt_dist` | t(HIT) от старта ноды | примечание |
|---|---|---|---|---|---|
| 10 | 0 | да | 0.74 м | 26.27 с | `min_dist` 0.1 м |
| 11 | 0 | да | 0.85 м | 25.50 с | `min_dist` 0.3 м |
| 12 | 1 | да | **0.61 м** | 58.17 с | после перезагрузки машины; второй заход |
| 14 | 7 | нет | 1.98 м | — | промах ~2 м на каждом заходе, снят вручную |
| 16 | 4 | да | 0.97 м | 69.26 с | 5-й заход, `min_dist` 0.85 м |

Итого по 23.12: **HIT в 4 прогонах из 5**.

* Автомат: TAKEOFF -> LOCK (радар-подход, захват камерой) -> STRIKE ->
  TERMINAL (r≈25 м) -> FINAL (r≈10 м) -> **HIT** -> DISARM -> **DOWN**;
  цель по `/interceptor/state=HIT` тоже глушит двигатели — оба борта падают
  (по GT-позам: через ~3 с z≈0.45 м у обоих). При CPA (рост дальности ≥ 1 с
  при `range ≤ 40 м`) — REATTACK: доворот, отход 2 с, повторный заход.
* **Честно про разброс.** В прогонах 14 и 16 (до HIT — все заходы) промах на
  выходе FINAL был **1.6-2.4 м**: последние 0.3-0.5 с (2-4 м до цели) радарные
  углы не обновляются, ЛВ «замерзает» (в CSV `los_yaw/los_pitch` держатся 4-5
  строк), а сближение 7-8 м/с не даёт успеть довернуть. HIT по
  `gt_dist ≤ 1.0 м` получается либо при удачной геометрии (0.61-0.97 м), либо
  после нескольких заходов. Что делать: на последних 2 м держать ЛВ по
  экстраполяции угловой скорости с последнего свежего замера (или поднять
  `hit_gt_dist` до 1.5 м — крыло 4.2 м, т.е. 1.5 м это уже контакт с крылом).
* **HIT — событие-метрика, а не зафиксированный контакт**: HIT = контакт
  Gazebo (`/world/interceptor/contact` -> `ros_gz_interfaces/Contacts`, фильтр
  по именам моделей) **или** `/interceptor/gt_dist ≤ 1.0 м`. В прогонах 23.12
  HIT сработал по метрике; физический контакт (мост + фильтр покрыты pytest)
  в логе не зафиксирован.
* Скорость перехватчика по GT: до **17.0 м/с** (параметры PX4 позволяют 25).
* Два `.ulg` за прогон: `rootfs/0/log/2026-12-23/09_11_32.ulg` (перехватчик)
  и `rootfs/1/log/...` (цель) — с разницей 5 с (`<ЧЧ_ММ_СС>.ulg` — шаблон имени,
  реальное имя берётся из `ls -lt`; см. блок копирования выше).
* CSV: `/tmp/interceptor_logs/seek_20261223_091128.csv` (шаблон
  `seek_<YYYYMMDD>_<HHMMSS>.csv`; события + телеметрия
  4 Гц, колонка `gt_dist`).

### Скриншоты (23.12, прогон 16)

Сняты из GUI Gazebo (`gui:=true`). На llvmpipe GUI даёт RTF ~35 %, поэтому мир
ставился на паузу в нужной фазе (`gz service -s /world/interceptor/control
--req 'pause: true'`), а камера наводилась на перехватчик
(`/gui/follow` + `/gui/follow/offset`):

* `results/run-2026-12-23/shots/gz_3_final_pair.png` — FINAL, r≈10 м: жёлтый
  перехватчик и красная крылатая цель в одном кадре;
* `gz_4_final_approach.png` — тот же участок, другой ракурс (оранжевый и
  красный треки сходятся);
* `gz_5_hit.png` — **момент HIT**: перехватчик вплотную к цели, треки сходятся;
* `gz_1_terminal_far.png` — обзор сцены с треками обоих бортов (прогон 14,
  тот же мир и расстановка).

### Архив прогонов на хосте

`results/run-2026-12-23/` = `seek_run1{0,1,2,6}.csv`, `seek_run14_miss.csv`,
`px4_{0,1}_run1{0,1,6}.ulg`, `shots/*.png`; бэкап пакета —
`results/interceptor_demo_backup.tgz`. Контейнер `uav_mission` переведён на
`--restart unless-stopped` (`/tmp` хоста и контейнера хранилищем не считать).

## Статус

- [x] структура пакета, чистая математика pn_math + intercept_utils + pytest (19)
- [x] двухбортный запуск (px4_0/px4_1, `-i 0` / `-i 1`, PX4_GZ_STANDALONE=1)
- [x] S-манёвры цели (target_mission_node, lateral S по heading 270)
- [x] HSV-детектор (красный борт x500 + крыло, wrap-диапазон)
- [x] seek-петля в связке, PN sign test (pytest)
- [x] цель «крылатая ракета» 4.2 м (patch_px4_models.sh, B3a)
- [x] скоростной контур PX4 (patch_px4_params.sh)
- [x] активный таран в TERMINAL/FINAL, HIT по контакту/gt_dist, отход в REATTACK
- [x] хвосты траекторий в Gazebo + рамка захвата (lock_frame_node)
- [x] два `.ulg` за прогон (борт 1 стартует на 5 с позже)
- [x] полный прогон демо в симуляции + CSV-логи, метрики (HIT 4/5 за 23.12;
      min `gt_dist` 0.61-0.97 м, промахи ~2 м при неудачной геометрии FINAL)
- [x] скриншоты Gazebo: FINAL/HIT с треками (`results/run-2026-12-23/shots/`)
- [ ] визуальная проверка QGC Log Replay на `.ulg` (панель и диалог работают,
      скриншот карты не снят — см. раздел выше)
- [ ] доводка последних 2 м в FINAL (экстраполяция ЛВ при «замёрзших» радарных
      углах либо `hit_gt_dist 1.5 м`) — уберёт разброс 1.6-2.4 м
