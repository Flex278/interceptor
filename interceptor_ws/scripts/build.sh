#!/usr/bin/env bash
# ============================================================
# Сборка interceptor_ws в контейнере и тесты ядра (unittest, без ROS).
#
#   bash scripts/build.sh [CONTAINER]
#
# CONTAINER по умолчанию interceptor_ws (docker run --network host -it ...).
# Если контейнера нет — собирает локально (если есть colcon/ROS).
# ============================================================
set -euo pipefail

CONTAINER="${1:-${CONTAINER:-interceptor_ws}}"
WS_IN_CONTAINER="${WS:-/ws}"
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"   # .../interceptor_ws

run() {
    if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        docker exec "$CONTAINER" bash -lc "$1"
    else
        bash -lc "$1"
    fi
}

echo "[1/3] Тесты ядра (interceptor_core, unittest)"
run "cd ${SRC_DIR}/src/interceptor_core && python3 -m unittest discover -s test -t . -q"

echo "[2/3] Синхронизация interceptor_ws в контейнер ${CONTAINER}"
if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    docker exec "$CONTAINER" rm -rf "${WS_IN_CONTAINER}/src/interceptor_core" \
        "${WS_IN_CONTAINER}/src/interceptor_sim" \
        "${WS_IN_CONTAINER}/src/interceptor_guidance" \
        "${WS_IN_CONTAINER}/src/interceptor_bringup"
    for p in interceptor_core interceptor_sim interceptor_guidance interceptor_bringup; do
        docker cp "${SRC_DIR}/src/${p}" "${CONTAINER}:${WS_IN_CONTAINER}/src/${p}"
    done
fi

echo "[3/3] colcon build"
run "source /opt/ros/jazzy/setup.bash && cd ${WS_IN_CONTAINER} && colcon build --symlink-install --packages-select interceptor_core interceptor_sim interceptor_guidance interceptor_bringup"

echo "[ok] Готово. Запуск: ros2 launch interceptor_bringup interceptor.launch.py"
