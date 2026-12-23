#!/usr/bin/env bash
# ============================================================
# Патч параметров PX4 SITL для демо перехвата (идемпотентно).
#
# Пишет блок `param set-default ...` в px4-rc.params (исполняется rcS
# при каждом старте инстанса, строка `. px4-rc.params` в rcS):
#   SOURCE  ROMFS/px4fmu_common/init.d-posix/px4-rc.params (исходник PX4)
#   RUNTIME build/px4_sitl_default/etc/init.d-posix/px4-rc.params (rootfs)
#
# Зачем: штатный лимит MPC_XY_VEL_MAX=12 м/с и MPC_TILTMAX_AIR=45° не дают
# перехватчику догнать цель (8 м/с + S-манёвр ±8 м/с) и отработать
# PN-доворот на последних метрах. Значения:
#   MPC_XY_VEL_MAX   25   — горизонтальный лимит скорости, м/с
#   MPC_TILTMAX_AIR  60   — наклон в воздухе, ° (~17 м/с² горизонтально)
#   MPC_XY_VEL_P_ACC 2.5  — усиление контура скорости (было 1.8). 4.0 пробовали:
#                           промах в FINAL вырос 3.2 -> 6.5 м (перерегулирование)
#   MPC_ACC_HOR      10   — лимит горизонтального ускорения, м/с² (было 3)
#   MPC_Z_VEL_MAX_UP 5    — набор высоты, м/с (было 3) — быстрый взлёт
#   MPC_Z_VEL_MAX_DN 4    — снижение, м/с (было 1.5)
#
# `param set-default`: не перетирает значение, если оно уже сохранено в
# parameters.bson (там только калибровки и SYS_AUTOSTART).
#
#   bash scripts/patch_px4_params.sh            # применить
#   bash scripts/patch_px4_params.sh --revert   # снять блок
# ============================================================
set -euo pipefail

CONTAINER="${CONTAINER:-uav_mission}"
WS="${WS:-/workspaces/ROS2_Nav2_PX4_Gazebo}"
PX4_ROOT="${PX4_ROOT:-${WS}/PX4-Autopilot}"

MODE="apply"
case "${1:-}" in
    --revert|revert) MODE="revert" ;;
    --apply|apply|"") MODE="apply" ;;
    *) echo "[err] неизвестный аргумент: $1 (есть: --apply, --revert)"; exit 1 ;;
esac

FILES=(
    "${PX4_ROOT}/ROMFS/px4fmu_common/init.d-posix/px4-rc.params"
    "${PX4_ROOT}/build/px4_sitl_default/etc/init.d-posix/px4-rc.params"
)

read -r -d '' PATCH_PY <<'EOF' || true
import sys

MODE = sys.argv[1]
paths = sys.argv[2:]

BEGIN = '# >>> interceptor_demo: скоростной контур (patch_px4_params.sh) >>>'
END = '# <<< interceptor_demo: скоростной контур <<<'

BLOCK = '\n'.join([
    BEGIN,
    '# Перехватчик должен догонять цель (8 м/с + S-манёвр ±8 м/с) и иметь',
    '# запас на PN-доворот: лимит 25 м/с (штатно 12), наклон 60° (~17 м/с²),',
    '# вертикаль до 5 м/с (быстрый взлёт), контур скорости быстрее штатного.',
    'param set-default MPC_XY_VEL_MAX 25',
    'param set-default MPC_TILTMAX_AIR 60',
    'param set-default MPC_XY_VEL_P_ACC 2.5',
    'param set-default MPC_ACC_HOR 10',
    'param set-default MPC_Z_VEL_MAX_UP 5',
    'param set-default MPC_Z_VEL_MAX_DN 4',
    END,
]) + '\n'


def strip_block(s: str) -> str:
    """Удаляет блок между маркерами BEGIN/END (вместе с пустыми строками)."""
    i = s.find(BEGIN)
    if i < 0:
        return s
    j = s.find(END, i)
    if j < 0:
        raise SystemExit('[err] маркер END без BEGIN в px4-rc.params')
    j = s.find('\n', j)
    j = len(s) if j < 0 else j + 1
    while i > 0 and s[i - 1] == '\n' and s[i - 2:i] == '\n\n':
        i -= 1
    return s[:i] + s[j:]


for path in paths:
    with open(path, encoding='utf-8') as f:
        s = f.read()
    orig = s
    s = strip_block(s)
    if MODE == 'apply':
        if s and not s.endswith('\n'):
            s += '\n'
        s += '\n' + BLOCK if s else BLOCK
    if s != orig:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(s)
        print(f'[ok] {path}: {"применён" if MODE == "apply" else "снят"}')
    else:
        print(f'[skip] {path}: уже в нужном состоянии')
EOF

for f in "${FILES[@]}"; do
    docker exec "$CONTAINER" test -f "$f" || {
        echo "[err] не найден $f в $CONTAINER"; exit 1; }
    docker exec "$CONTAINER" python3 -c "$PATCH_PY" "$MODE" "$f"
done

if [ "$MODE" = "apply" ]; then
    docker exec "$CONTAINER" grep -n 'param set-default MPC_' \
        "${FILES[1]}" || true
    echo "[ok] параметры PX4: MPC_XY_VEL_MAX=25, MPC_TILTMAX_AIR=60, ..."
else
    echo "[ok] блок параметров interceptor_demo снят из px4-rc.params"
fi
