"""Симуляторный слой: цель, радар, сикер-заглушка, наземное целеуказание.

Модули:
    own_state.py        — своя телеметрия в NED (MAVROS или px4_msgs) -> /sim/own_state
    target_mover.py     — кинематическая цель 50 м/с, 60 м, S-манёвры (20 Гц,
                          ros_gz_interfaces/SetEntityPose) -> /sim/target_state
    radar_node.py       — дальность + range-rate (σ=0.5 м) -> /interceptor/radar_range,
                          /interceptor/radar_range_rate
    seeker_stub.py      — синтетические bbox (pinhole) или HSV-детектор ->
                          /seeker/detections, /seeker/boresight
    ground_cue_node.py  — наземное целеуказание 1 Гц -> /ground/cue
"""
