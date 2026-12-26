#!/usr/bin/env bash
# Run from a checkout with the ROS packages already installed by colcon.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/../../.."
sdk="${ENGIBOT_MUJOCO_ROOT:-$HOME/myk/mujoco/mujoco-4.1.0}"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
python3 -B simulation/mujoco/studio/export_preview.py
cd build/studio

# WSLg's D3D12 path fails when Filament requests a GLX context on this laptop.
# Keep the software workaround local to this script. Never override GPU features.
export LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=4.6
case "${1:-studio}" in
    studio)
        exec "$sdk/bin/mujoco_studio" --model_file=rmuc_2027.xml \
            --window_width=960 --window_height=600
        ;;
    render)
        # Load only one copy of the field at a time on the 8 GiB WSL instance.
        for camera in k2 front arena; do
            "$sdk/bin/render" rmuc_2027.xml "$camera.png" --backend=filament --camera="$camera" \
                --width=1440 --height=810
        done
        ;;
    *)
        echo "用法：bash simulation/mujoco/studio/preview.sh [studio|render]" >&2
        exit 2
        ;;
esac
