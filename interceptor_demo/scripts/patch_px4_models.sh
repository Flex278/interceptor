#!/usr/bin/env bash
# ============================================================
# Патч PX4 gz-моделей (x500, x500_depth):
#   1) встраивает PosePublisher в model.sdf обоих бортов ->
#      GT-позы /model/<name>/pose (перехватчик x500_depth_0, цель x500_1);
#   2) B3a «крылатая цель»: в x500/model.sdf добавляет красный шелл крыла
#      4.2 м (крыло + фюзеляж + хвост) — link wing_shell на fixed-joint'е к
#      base_link. Цель выглядит как крылатая ракета и даёт физический
#      контакт при таране (collision шелла).
#
# Мостит GT-позы interceptor.launch.py (pose_bridge). Плагин PosePublisher
# в Harmonic поддерживает только model-level, поэтому в мировом SDF он не
# работает (Err [PosePublisher.cc] "should be attached to a model entity").
#
# Правится SOURCE-модель PX4 (Tools/simulation/gz/models) — при обновлении
# PX4-репо или git checkout потеряется: просто перезапустить этот скрипт.
# Идемпотентно: повторный запуск ничего не портит. Оригинал x500/model.sdf
# сохраняется в x500/model.sdf.orig (один раз). Откат крыла:
#
#   bash scripts/patch_px4_models.sh            # применить (оба патча)
#   bash scripts/patch_px4_models.sh --revert   # снять крыло цели
# ============================================================
set -euo pipefail

CONTAINER="${CONTAINER:-uav_mission}"
WS="${WS:-/workspaces/ROS2_Nav2_PX4_Gazebo}"
MODELS_DIR="${MODELS_DIR:-${WS}/PX4-Autopilot/Tools/simulation/gz/models}"

MODE="apply"
case "${1:-}" in
    --revert|revert) MODE="revert" ;;
    --apply|apply|"") MODE="apply" ;;
    *) echo "[err] неизвестный аргумент: $1 (есть: --apply, --revert)"; exit 1 ;;
esac

read -r -d '' PATCH_PY <<'EOF' || true
import os
import sys

MODE = sys.argv[1]                 # 'apply' | 'revert'
WING = sys.argv[2] == '1'          # добавлять ли крыло цели (только x500)
paths = sys.argv[3:]

MARK_POSE = 'gz-sim-pose-publisher-system'
MARK_WING = 'interceptor_demo: target wing shell'

BLOCK = """
  <!-- GT-позы борта: /model/<name>/pose (Pose_V, имя модели в поле name)
       — встроено interceptor_demo/scripts/patch_px4_models.sh -->
  <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
    <publish_model_pose>true</publish_model_pose>
    <use_pose_vector_msg>true</use_pose_vector_msg>
    <publish_link_pose>false</publish_link_pose>
    <publish_nested_model_pose>true</publish_nested_model_pose>
    <publish_collision_pose>false</publish_collision_pose>
    <publish_visual_pose>false</publish_visual_pose>
    <update_frequency>20</update_frequency>
  </plugin>
"""


WING_MATERIAL = ('<material><ambient>0.85 0.02 0.02 1</ambient>'
                 '<diffuse>0.95 0.02 0.02 1</diffuse>'
                 '<specular>0.3 0.3 0.3 1</specular>'
                 '<emissive>0.15 0 0 1</emissive></material>')
# Шелл «крылатой цели» в координатах base_link x500_base (x вперёд, y влево,
# z вверх; роторы на (±0.348, ±0.348, 0.12)): крыло 4.2 м, фюзеляж, хвост.
# Масса 0.05 кг: масса модели 2.06 -> 2.11 кг, hover-тяга 0.60 -> 0.614 —
# динамика x500 практически не меняется.
WING_PARTS = [
    ('wing',     '0 0 0.10',     '0.55 4.20 0.06'),
    ('fuselage', '-0.15 0 0.00', '1.50 0.22 0.20'),
    ('stab',     '-0.80 0 0.10', '0.28 1.40 0.05'),
    ('fin',      '-0.80 0 0.28', '0.28 0.05 0.50'),
]


def _build_wing_block() -> str:
    """SDF-блок крыла: link wing_shell (visual+collision) + fixed joint."""
    lines = [
        '  <!-- ' + MARK_WING + ' (4.2 m) — B3a: красный шелл крылатой ракеты',
        '       (крыло + фюзеляж + хвост) на fixed-joint к base_link; коллизии',
        '       шелла дают физический контакт при таране.',
        '       Встроено interceptor_demo/scripts/patch_px4_models.sh;',
        '       откат: patch_px4_models.sh --revert -->',
        '  <link name="wing_shell">',
        '    <pose relative_to="base_link">0 0 0 0 0 0</pose>',
        '    <inertial><mass>0.05</mass><inertia>',
        '      <ixx>0.0750</ixx><ixy>0</ixy><ixz>0</ixz>',
        '      <iyy>0.0109</iyy><iyz>0</iyz><izz>0.0829</izz>',
        '    </inertia></inertial>',
    ]
    for name, pose, size in WING_PARTS:
        lines.append(f'    <visual name="target_{name}_visual">'
                     f'<pose>{pose} 0 0 0</pose>'
                     f'<geometry><box><size>{size}</size></box></geometry>'
                     + WING_MATERIAL + '</visual>')
        lines.append(f'    <collision name="target_{name}_collision">'
                     f'<pose>{pose} 0 0 0</pose>'
                     f'<geometry><box><size>{size}</size></box></geometry>'
                     '<surface><friction><ode/></friction></surface>'
                     '</collision>')
    lines += [
        '  </link>',
        '  <joint name="wing_shell_joint" type="fixed">',
        '    <parent>base_link</parent>',
        '    <child>wing_shell</child>',
        '  </joint>',
    ]
    return '\n'.join(lines) + '\n'


WING_BLOCK = _build_wing_block()


def _insert_tag(s: str, tag: str, value: str = 'true') -> str:
    """Вставляет <tag>value</tag> сразу после открывающего тега плагина."""
    i = s.find('gz-sim-pose-publisher-system')
    j = s.find('>', i)
    return s[:j + 1] + f'\n      <{tag}>{value}</{tag}>' + s[j + 1:]



def _strip_wing(s: str) -> str:
    """Удаляет вставленный блок крыла (по маркеру комментария)."""
    i = s.find('  <!-- ' + MARK_WING)
    if i < 0:
        return s
    end_mark = '</joint>'
    j = s.find(end_mark, i)
    if j < 0:
        raise SystemExit('[err] блок крыла без закрывающего </joint>')
    j += len(end_mark)
    while j < len(s) and s[j] in '\r\n':
        j += 1
    return s[:i] + s[j:]


def _insert_wing(s: str) -> str:
    """Вставляет блок крыла перед первым плагином motor-model."""
    anchor = '<plugin filename="gz-sim-multicopter-motor-model-system"'
    i = s.find(anchor)
    if i < 0:
        i = s.rfind('</model>')
        if i < 0:
            raise SystemExit('[err] нет ни motor-model плагина, ни </model>')
    return s[:i] + WING_BLOCK.lstrip('\n') + '\n' + s[i:]


for path in paths:
    is_x500 = os.path.basename(os.path.dirname(path)) == 'x500'
    with open(path, encoding='utf-8') as f:
        s = f.read()
    orig = s
    if MODE == 'revert':
        if is_x500 and MARK_WING in s:
            s = _strip_wing(s)
    else:
        # 1) PosePublisher (GT-позы /model/<name>/pose)
        if MARK_POSE not in s:
            i = s.rfind('</model>')
            if i < 0:
                raise SystemExit(f'[err] {path}: нет </model>')
            s = s[:i] + BLOCK + '\n' + s[i:]
        elif '<use_pose_vector_msg>' not in s:
            # Плагин уже есть (например, вшит в PX4-модель x500_depth).
            # В gz-sim 8.11 PosePublisher публикует /model/<name>/pose
            # (pose/info в этой версии не выдаёт имён) — нужны:
            #   use_pose_vector_msg=true  -> тема pose в формате Pose_V,
            #   чтобы ros_gz_bridge мапил её в TFMessage с child_frame_id=name.
            s = _insert_tag(s, 'use_pose_vector_msg')
        # 2) Крыло цели (только x500) — B3a.
        if WING and is_x500 and MARK_WING not in s:
            backup = path + '.orig'
            if not os.path.exists(backup):
                with open(backup, 'w', encoding='utf-8') as f:
                    f.write(orig)
            s = _insert_wing(s)
    if s != orig:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(s)
        print(f'[ok] {path}: изменён ({MODE})')
    else:
        print(f'[skip] {path}: уже в нужном состоянии')
EOF

for model in x500 x500_depth; do
    sdf="${MODELS_DIR}/${model}/model.sdf"
    docker exec "$CONTAINER" test -f "$sdf" || {
        echo "[err] не найден $sdf в $CONTAINER"; exit 1; }
    wing_flag=0
    if [ "$model" = "x500" ] && [ "$MODE" = "apply" ]; then
        wing_flag=1
    fi
    docker exec "$CONTAINER" python3 -c "$PATCH_PY" "$MODE" "$wing_flag" "$sdf"
done

if [ "$MODE" = "revert" ]; then
    echo "[ok] крыло цели снято с x500/model.sdf (PosePublisher оставлен)"
else
    echo "[ok] PX4-модели патчены: GT-позы /model/<name>/pose + крыло цели 4.2 м"
fi
