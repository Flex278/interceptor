# interceptor_ws — образ для SITL (ROS 2 Jazzy + Gazebo Harmonic + MAVROS).
#
# ВАЖНО (честно): в этой среде образ НЕ собирался и SITL НЕ запускался
# (нет gz/colcon на хосте, PX4 SITL ~9 ГБ). Сборка/запуск — на машине с
# Docker и интернетом:
#     docker build -t interceptor_ws:jazzy -f Dockerfile .
#     docker run -it --rm --network host interceptor_ws:jazzy
# Рецепты (gz sim -r -s, PX4_GZ_STANDALONE, MicroXRCEAgent, ros_gz_bridge)
# перенесены из рабочего interceptor_demo (ROS 2 Jazzy, PX4 v1.15.4).
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# --- ROS 2 пакеты: Gazebo Harmonic, мост, MAVROS, сборка ---
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-ros-gz-sim \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-mavros \
        ros-jazzy-mavros-extras \
        ros-jazzy-geographic-msgs \
        ros-jazzy-cv-bridge \
        python3-numpy python3-opencv python3-pip \
        python3-colcon-common-extensions \
        build-essential cmake git curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Датасеты GeographicLib нужны MAVROS для глобальной СК
RUN /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh || true

# --- px4_msgs (ветка под PX4 v1.15.x) ---
RUN mkdir -p /ws/src && cd /ws/src \
    && git clone --depth 1 -b release/1.15 https://github.com/PX4/px4_msgs.git

# --- Micro XRCE-DDS Agent (для бэкенда px4_dds) ---
RUN pip3 install --no-cache-dir --break-system-packages \
        empy==3.3.4 numpy \
    && git clone --depth 1 -b v2.4.2 \
        https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent \
    && cmake -S /tmp/agent -B /tmp/agent/build -DUAGENT_USE_SYSTEM_FASTDDS=ON \
    && cmake --build /tmp/agent/build -j"$(nproc)" \
    && cmake --install /tmp/agent/build \
    && rm -rf /tmp/agent

# --- PX4-Autopilot v1.15.4 (SITL, сборка под gz Harmonic) ---
RUN git clone --depth 1 -b v1.15.4 --recursive \
        https://github.com/PX4/PX4-Autopilot.git /workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot \
    && cd /workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot \
    && bash Tools/setup/ubuntu.sh --no-nuttx || true \
    && make px4_sitl_default

ENV PX4_ROOT=/workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot
ENV WS=/workspaces/ROS2_Nav2_PX4_Gazebo

# --- пакеты воркспейса interceptor_ws (монтируется/копируется) ---
COPY . /ws/src/
WORKDIR /ws
RUN bash -lc "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install"

CMD ["bash"]
