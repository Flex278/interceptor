#!/usr/bin/env bash
# ============================================================
# Синхронизация пакета interceptor_demo (эта папка на хосте)
# в контейнер uav_mission, сборка colcon и юнит-тесты pytest.
#
#   bash scripts/sync_and_build.sh
#
# Пакет появляется в /workspaces/ROS2_Nav2_PX4_Gazebo/src/interceptor_demo.
# Эта папка на хосте — источник истины; правки делаем здесь.
# Если в контейнере src/interceptor_demo — bind-mount с этой папки,
# копирование пропускается (правки видны сразу, rm дал бы "busy").
# ============================================================
set -euo pipefail

CONTAINER="${CONTAINER:-uav_mission}"
WS="${WS:-/workspaces/ROS2_Nav2_PX4_Gazebo}"
PKG_NAME="interceptor_demo"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "[sync] ${PKG_DIR} -> ${CONTAINER}:${WS}/src/${PKG_NAME}"
if docker exec "$CONTAINER" mountpoint -q "$WS/src/$PKG_NAME" 2>/dev/null; then
    echo "[sync] bind-mount: правки на хосте видны в контейнере сразу"
else
    # ВАЖНО: без rm -rf! Если путь окажется точкой монтирования (bind-mount),
    # rm -rf удалит СОДЕРЖИМОЕ хостовой папки и упадёт на rmdir ("busy").
    # Копируем поверх: docker cp "$PKG_DIR/." -> слияние, ничего не удаляет.
    docker exec "$CONTAINER" mkdir -p "$WS/src/$PKG_NAME"
    docker cp "$PKG_DIR/." "$CONTAINER:$WS/src/$PKG_NAME/"
fi

echo "[build] colcon build --packages-select ${PKG_NAME}"
docker exec "$CONTAINER" bash -lc \
    "source /opt/ros/jazzy/setup.bash && cd ${WS} && colcon build --packages-select ${PKG_NAME} --symlink-install"

echo "[test] pytest (чистая математика)"
docker exec "$CONTAINER" bash -lc \
    "cd ${WS} && PYTHONPATH=${WS}/src/${PKG_NAME} python3 -m pytest src/${PKG_NAME}/test -q"

echo "[ok] ${PKG_NAME} собран и протестирован"
