#!/usr/bin/env bash
# ============================================================
# Один прогон демо interceptor_demo (запускается С ХОСТА):
#   чистка остатков прошлых запусков -> ros2 launch -> печать путей
#   к свежим CSV/.ulg.
#
#   bash scripts/run_demo.sh              # headless
#   bash scripts/run_demo.sh gui:=true    # с окном Gazebo (нужен DISPLAY)
#
# Контейнер: uav_mission (docker exec), пакет уже собран (sync_and_build.sh).
# ВАЖНО: PID namespace контейнера общий с хостом — pkill бьёт по нашим
# процессам (px4/gz/MicroXRCEAgent/parameter_bridge); на хосте их быть не должно.
# ============================================================
set -uo pipefail

CONTAINER="${CONTAINER:-uav_mission}"
WS="${WS:-/workspaces/ROS2_Nav2_PX4_Gazebo}"
ROOTFS="${WS}/PX4-Autopilot/build/px4_sitl_default/rootfs"

GUI_ARG="gui:=false"
for a in "$@"; do
    case "$a" in gui:=*) GUI_ARG="$a" ;; esac
done

echo "[run] чистка остатков прошлых прогонов (${CONTAINER})"
docker exec "$CONTAINER" bash -c \
    "pkill -f 'bin/px4'; pkill -f 'gz sim'; pkill -f MicroXRCEAgent; pkill -f parameter_bridge; sleep 2; true"

echo "[run] ros2 launch interceptor_demo interceptor.launch.py ${GUI_ARG}"
docker exec "$CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash && source ${WS}/install/setup.bash && \
     ros2 launch interceptor_demo interceptor.launch.py ${GUI_ARG}"
rc=$?

echo
echo "[run] свежие артефакты (в контейнере):"
docker exec -e ROOTFS="$ROOTFS" "$CONTAINER" bash -c '
    ls -lt /tmp/interceptor_logs 2>/dev/null | head -3
    for i in 0 1; do
        d="$ROOTFS/$i/log/$(date +%F)"
        [ -d "$d" ] && { echo "-- rootfs/$i: $d"; ls -lt "$d" | head -3; }
    done
    true
'
echo
echo "[run] забрать .ulg в QGC (вставить в ХОСТОВЫЙ терминал; свежий лог борта ищется сам):"
printf '%s\n' \
    "  ROOTFS=$ROOTFS" \
    '  for i in 0 1; do' \
    "      f=\$(docker exec $CONTAINER bash -c \"ls -t \$ROOTFS/\$i/log/*/*.ulg | head -1\")" \
    '      n=$([ "$i" = 0 ] && echo 000_interceptor.ulg || echo 001_target.ulg)' \
    "      docker cp \"$CONTAINER:\$f\" \"\$HOME/QGroundControl/Logs/\$n\"" \
    '  done'
echo "  (если \$f пуст — PX4 ещё не закрыл лог: Ctrl+C в launch, затем повторить;"
echo "   имя файла = <дата>/<ЧЧ_ММ_СС>.ulg — шаблон, а НЕ literal: '<' это редирект)"
echo "  QGC 5.1.4: Analyze -> Log Viewer -> Open .ulg -> Map (диалог открыт в ~/QGroundControl/Logs)"
exit "$rc"