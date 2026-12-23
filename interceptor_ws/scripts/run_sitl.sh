#!/usr/bin/env bash
# Запуск SITL-сценария interceptor_ws (в контейнере).
#
#   bash scripts/run_sitl.sh                       # MAVROS + synth-сикер
#   bash scripts/run_sitl.sh backend:=px4_dds      # бэкенд PX4 DDS
#   bash scripts/run_sitl.sh cam_off_range:=50.0   # камера выкл. на 50 м
#   bash scripts/run_sitl.sh seeker_mode:=hsv      # реальные кадры (нужна камера)
set -euo pipefail

CONTAINER="${CONTAINER:-interceptor_ws}"
EXTRA="$*"

docker exec -it "$CONTAINER" bash -lc "
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 launch interceptor_bringup interceptor.launch.py ${EXTRA}
"
