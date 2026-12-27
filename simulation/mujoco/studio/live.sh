#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/../../.."
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export LD_LIBRARY_PATH="${ACADOS_SOURCE_DIR:-$HOME/myk/deps/acados-v0.6.0}/lib:$LD_LIBRARY_PATH"
for arg in "$@"; do
    if [[ "$arg" == ridge:=true ]]; then
        exec ros2 launch "$PWD/simulation/mujoco/studio/live.launch.py" "$@"
    fi
done
if ! command -v python.exe >/dev/null || [[ ! -d build/studio/win-packages/mujoco/studio ]]; then
    echo "需要 Windows Python 和 MuJoCo Studio 4.1.0，见 simulation/mujoco/studio/README.md" >&2
    exit 1
fi
python3 -B simulation/mujoco/studio/export_preview.py --live
exec ros2 launch "$PWD/simulation/mujoco/studio/live.launch.py" "$@"
