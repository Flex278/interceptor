#!/usr/bin/env bash
# ============================================================
# Один прогон демо interceptor_demo (запускается С ХОСТА):
#   QGroundControl + Gazebo GUI + ros2 launch -> ждём HIT ->
#   авто-стоп симуляции -> .ulg/CSV сами копируются на хост.
#
#   bash scripts/run_demo.sh                  # Gazebo GUI + QGC + авто-стоп
#   bash scripts/run_demo.sh qgc:=false       # без QGroundControl
#   bash scripts/run_demo.sh gui:=false       # headless (RTF ~100%, быстрее)
#   bash scripts/run_demo.sh auto:=false      # без авто-стопа (ждать Ctrl+C)
#   bash scripts/run_demo.sh limit:=360       # лимит wall-времени, с (0 = без лимита)
#   bash scripts/run_demo.sh copy:=false      # не копировать артефакты
#   bash scripts/run_demo.sh zoom:=18         # зум карты QGC (по умолч. 19)
#
# Начало мира (.world) — центр Варшавы, поэтому QGC-карта показывает Польшу,
# а не Гвинейский залив (раньше мир был без <spherical_coordinates> -> 0,0).
# Перед стартом QGC скрипт выставляет в QGroundControl.ini зум карты 19
# (~0.2 м/пиксель: трек 100 м = ~500 px), иначе там 2 (весь мир) и трек не видно.
#
# Контейнер: uav_mission (docker exec), пакет уже собран (sync_and_build.sh).
# ВАЖНО: PID namespace контейнера общий с хостом — pkill бьёт по нашим
# процессам (px4/gz/MicroXRCEAgent/parameter_bridge); на хосте их быть не должно.
# ВАЖНО-2: docker exec НЕ пробрасывает SIGINT: Ctrl+C убивает этот скрипт, а
# ros2 launch в контейнере остаётся жить (сим продолжает лететь, .ulg не
# закрываются). Поэтому скрипт сам ловит INT/TERM и гасит контейнер (pkill),
# а при auto:=true делает это сразу после HIT (+ пауза на DOWN).
# ============================================================
set -uo pipefail

CONTAINER="${CONTAINER:-uav_mission}"
WS="${WS:-/workspaces/ROS2_Nav2_PX4_Gazebo}"
ROOTFS="${WS}/PX4-Autopilot/build/px4_sitl_default/rootfs"
QGC_APPRUN="${QGC_APPRUN:-$HOME/QGroundControl/v5.1.4/squashfs-root/AppRun}"
QGC_LOGS="${QGC_LOGS:-$HOME/QGroundControl/Logs}"
QGC_INI="${QGC_INI:-$HOME/.config/QGroundControl/QGroundControl.ini}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUN_LOG="${RUN_LOG:-/tmp/interceptor_demo_run.log}"

# Точка привязки мира (должна совпадать с <spherical_coordinates> в
# worlds/interceptor.world) и зум карты QGC (уровень тайлов OSM/Google).
MAP_LAT=52.2297
MAP_LON=21.0122
MAP_ZOOM=19

GUI=true      # окно Gazebo (gz sim -g)
QGC=true      # QGroundControl на хосте
AUTO=true     # авто-стоп после HIT
COPY=true     # копировать .ulg/CSV на хост
LIMIT=360     # wall-лимит, с (0 = без лимита); на промахе HIT не будет
for a in "$@"; do
    case "$a" in
        gui:=*)   GUI="${a#gui:=}" ;;
        qgc:=*)   QGC="${a#qgc:=}" ;;
        auto:=*)  AUTO="${a#auto:=}" ;;
        copy:=*)  COPY="${a#copy:=}" ;;
        limit:=*) LIMIT="${a#limit:=}" ;;
        zoom:=*)  MAP_ZOOM="${a#zoom:=}" ;;
        *) echo "[run] неизвестный аргумент: $a (ожидается gui|qgc|auto|copy|zoom|limit:=...)"; exit 2 ;;
    esac
done

patch_qgc_map() {
    # QGC хранит зум/центр карты в [FlightMapPosition] QGroundControl.ini
    # (по умолчанию там зум 2 = весь мир). Патчим ТОЛЬКО при закрытом QGC:
    # при выходе он перезаписывает ini. Вызывать до старта QGC.
    [ -f "$QGC_INI" ] || return 0
    python3 - "$QGC_INI" "$MAP_LAT" "$MAP_LON" "$MAP_ZOOM" <<'PY'
import re, sys
path, lat, lon, zoom = sys.argv[1:5]
txt = open(path, encoding='utf-8').read()
sec = '[FlightMapPosition]'
keys = [('FlightMapZoom', zoom), ('Latitude', lat), ('Longitude', lon)]
pos = txt.find(sec)
if pos < 0:
    txt = txt.rstrip('\n') + f'\n\n{sec}\n' + ''.join(f'{k}={v}\n' for k, v in keys)
else:
    end = txt.find('\n[', pos + len(sec))
    end = len(txt) if end < 0 else end
    body = txt[pos:end]
    for k, v in keys:
        if re.search(rf'^{k}=', body, flags=re.M):
            body = re.sub(rf'^{k}=.*$', f'{k}={v}', body, count=1, flags=re.M)
        else:
            body = body.rstrip('\n') + f'\n{k}={v}\n'
    if not body.endswith('\n'):
        body += '\n'
    txt = txt[:pos] + body + txt[end:]
open(path, 'w', encoding='utf-8').write(txt)
PY
}

container_cleanup() {
    docker exec "$CONTAINER" bash -c \
        "pkill -INT -f 'ros2 launch'; sleep 1; pkill -f 'bin/px4'; pkill -f 'gz sim'; \
         pkill -f MicroXRCEAgent; pkill -f parameter_bridge; true" >/dev/null 2>&1
}

if ! docker ps --filter "name=^${CONTAINER}$" --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "[run] контейнер ${CONTAINER} не запущен: docker start ${CONTAINER}"
    exit 1
fi

# --- 1. QGroundControl (своя сессия: setsid, Ctrl+C скрипта его не тронет) ---
if [ "$QGC" = true ]; then
    if pgrep -f 'squashfs-root' >/dev/null; then
        echo "[run] QGroundControl уже запущен (зум карты ${MAP_ZOOM} применится"
        echo "      после его перезапуска; карту можно приблизить колесом мыши)"
    elif [ -x "$QGC_APPRUN" ]; then
        patch_qgc_map
        echo "[run] стартую QGroundControl: $QGC_APPRUN (карта: Варшава, зум ${MAP_ZOOM})"
        setsid env DISPLAY="${DISPLAY:-:0}" "$QGC_APPRUN" >/tmp/qgc_run.log 2>&1 &
        sleep 2
    else
        echo "[run] QGC не найден: $QGC_APPRUN — пропускаю (qgc:=false)"
    fi
fi

# --- 2. чистка остатков прошлых прогонов ---
echo "[run] чистка остатков прошлых прогонов (${CONTAINER})"
container_cleanup
: > "$RUN_LOG"

# --- 3. ros2 launch (вывод дублируется в $RUN_LOG, чтобы ловить HIT) ---
# Ctrl+C: НЕ выходим сразу — гасим контейнер, а после цикла всё равно заберём
# артефакты (копирование ниже). Если launch уже умер, cleanup идемпотентен.
trap 'echo; echo "[run] прерывание — гашу контейнер, артефакты заберу ниже"; container_cleanup' INT TERM
echo "[run] ros2 launch interceptor_demo interceptor.launch.py gui:=$GUI"
docker exec "$CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash && source ${WS}/install/setup.bash && \
     ros2 launch interceptor_demo interceptor.launch.py gui:=$GUI" \
    > >(tee "$RUN_LOG") 2>&1 &
LAUNCH_PID=$!

if [ "$AUTO" = true ]; then
    hit=0
    t0=$(date +%s)
    while kill -0 "$LAUNCH_PID" 2>/dev/null; do
        sleep 3
        if [ "$hit" = 0 ] && grep -aq '\[HIT\] -> HIT' "$RUN_LOG"; then
            hit=1
            echo
            echo "[run] HIT! жду 10 с (DOWN), затем останавливаю симуляцию"
            sleep 10
            container_cleanup
        fi
        # Промах: HIT не будет, борт уходит в REATTACK по кругу — не ждём вечно.
        if [ "$LIMIT" != 0 ] && [ $(( $(date +%s) - t0 )) -ge "$LIMIT" ]; then
            echo
            echo "[run] лимит ${LIMIT} с истёк без HIT (промах?) — останавливаю"
            container_cleanup
            break
        fi
    done
fi
wait "$LAUNCH_PID" 2>/dev/null
sleep 1
trap - INT TERM
container_cleanup   # идемпотентно: если launch вышел сам — добить хвосты

# --- 4. что получилось ---
echo
echo "[run] свежие артефакты (в контейнере):"
docker exec -e ROOTFS="$ROOTFS" "$CONTAINER" bash -c '
    ls -lt /tmp/interceptor_logs 2>/dev/null | head -3
    for i in 0 1; do
        d="$ROOTFS/$i/log/$(date +%F)"
        [ -d "$d" ] && { echo "-- rootfs/$i: $d"; ls -lt "$d" | head -3; }
    done
    true'

# --- 5. копирование на хост ---
if [ "$COPY" = true ]; then
    echo
    echo "[run] копирую артефакты на хост:"
    mkdir -p "$QGC_LOGS"
    for i in 0 1; do
        f=$(docker exec "$CONTAINER" bash -c "ls -t $ROOTFS/$i/log/*/*.ulg | head -1")
        if [ -n "$f" ]; then
            n=$([ "$i" = 0 ] && echo 000_interceptor.ulg || echo 001_target.ulg)
            docker cp "$CONTAINER:$f" "$QGC_LOGS/$n" >/dev/null \
                && echo "  борт $i: $f -> $QGC_LOGS/$n"
        else
            echo "  борт $i: .ulg не найден (PX4 не успел закрыть лог?)"
        fi
    done
    csv=$(docker exec "$CONTAINER" bash -c 'ls -t /tmp/interceptor_logs/*.csv | head -1')
    if [ -n "$csv" ]; then
        dest_dir="$REPO_DIR/results/run-$(date +%F)"
        mkdir -p "$dest_dir"
        docker cp "$CONTAINER:$csv" "$dest_dir/" >/dev/null \
            && echo "  CSV: $csv -> $dest_dir/"
    fi
fi

echo
echo "[run] QGC 5.1.4: меню Q -> Analyze -> Log Viewer -> Open .ulg -> Map"
echo "    (диалог откроется в $QGC_LOGS; файлы 000_interceptor.ulg / 001_target.ulg)"
exit 0