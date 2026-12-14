#!/usr/bin/env bash
# Build the workspace, start the Gazebo simulation, and run the block sorter.
#
# Usage: ./setup.sh [--color COLOR] [--sim-only] [launch args, e.g. gui:=false]
#
# Installs nothing system-wide (no apt, sudo or rosdep): the only things it
# installs go into the project's .venv.
set -e

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

color=""
run_sorter=1
launch_args=()
while (($#)); do
    case "$1" in
        --color) color="$2"; shift 2 ;;
        --color=*) color="${1#*=}"; shift ;;
        --sim-only) run_sorter=0; shift ;;
        *) launch_args+=("$1"); shift ;;
    esac
done

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is required at /opt/ros/jazzy." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash

if ! command -v colcon >/dev/null; then
    echo "colcon is required but was not found." >&2
    exit 1
fi

# Check that the ROS and Ubuntu packages the project needs are already there.
# This reads the ament index directly; `ros2 pkg prefix` is slow to start.
has_ros_package() {
    local prefix
    local -a prefixes
    IFS=: read -ra prefixes <<< "$AMENT_PREFIX_PATH"
    for prefix in "${prefixes[@]}"; do
        [[ -e "$prefix/share/ament_index/resource_index/packages/$1" ]] && return 0
    done
    return 1
}
missing=()
for pkg in ros_gz_sim ros_gz_bridge gz_ros2_control controller_manager \
        joint_state_broadcaster joint_trajectory_controller ros2controlcli \
        robot_state_publisher cv_bridge; do
    has_ros_package "$pkg" || missing+=("ros-jazzy-${pkg//_/-}")
done
/usr/bin/python3 -c 'import cv2' >/dev/null 2>&1 || missing+=(python3-opencv)
if ((${#missing[@]})); then
    echo "These packages are missing; ask the lab administrator to install them:" >&2
    echo "  ${missing[*]}" >&2
    exit 1
fi

# placo needs NumPy 2, while ROS 2 Jazzy's Python bindings and Ubuntu's OpenCV
# need NumPy 1. So the sorter runs on the system Python, and placo lives in an
# isolated .venv that the sorter starts as a helper process (placo_ik.py).
# Recreate a .venv that an older setup made with --system-site-packages.
if [[ -f .venv/pyvenv.cfg ]] && grep -qiE '^include-system-site-packages *= *true' .venv/pyvenv.cfg; then
    echo "Recreating .venv without system site packages..."
    rm -rf .venv
fi
if [[ ! -x .venv/bin/python ]]; then
    if ! /usr/bin/python3 -m venv .venv; then
        rm -rf .venv
        echo "Could not create .venv: Python's venv module (python3-venv) is missing." >&2
        exit 1
    fi
fi
# Install only when the requirements changed since the last successful install,
# which is recorded in .venv/so101-requirements.txt.
ik_requirements=(
    'placo==0.12.0'
    'robokin[placo] @ https://github.com/legalaspro/robokin/archive/8ae1ee6eb40095027c373b27e60f1d22f9667a99.tar.gz'
)
stamp=.venv/so101-requirements.txt
if [[ "$(cat "$stamp" 2>/dev/null)" != "$(printf '%s\n' "${ik_requirements[@]}")" ]]; then
    echo "Installing placo and robokin into .venv (first run only)..."
    env -u PYTHONPATH .venv/bin/python -m pip install --disable-pip-version-check \
        "${ik_requirements[@]}"
    if ! env -u PYTHONPATH .venv/bin/python -c 'import placo, robokin.placo' >/dev/null; then
        echo "The .venv cannot import placo/robokin (see the error above)." >&2
        exit 1
    fi
    printf '%s\n' "${ik_requirements[@]}" > "$stamp"
fi
export SO101_IK_PYTHON="$PWD/.venv/bin/python"

colcon build --symlink-install
source install/setup.bash

if ((!run_sorter)); then
    exec ros2 launch so101_description sim.launch.py "${launch_args[@]}"
fi

# Start the simulation in the background, and stop it when this script exits.
ros2 launch so101_description sim.launch.py "${launch_args[@]}" &
sim_pid=$!
stop_sim() {
    trap - EXIT INT TERM
    if kill -0 "$sim_pid" 2>/dev/null; then
        echo "Stopping the simulation..."
        kill -INT "$sim_pid" 2>/dev/null || true
        for _ in {1..30}; do
            kill -0 "$sim_pid" 2>/dev/null || break
            sleep 0.5
        done
        kill -TERM "$sim_pid" 2>/dev/null || true
        wait "$sim_pid" 2>/dev/null || true
    fi
}
trap stop_sim EXIT
trap 'exit 130' INT TERM

sim_alive() {
    if ! kill -0 "$sim_pid" 2>/dev/null; then
        echo "The simulation exited before the sorter could start." >&2
        exit 1
    fi
}

echo "Waiting for the arm and gripper controllers..."
for ((i = 0; ; i++)); do
    sim_alive
    active=$(ros2 control list_controllers 2>/dev/null \
        | sed 's/\x1b\[[0-9;]*m//g' \
        | grep -cE '^(arm|gripper)_controller[[:space:]].*[[:space:]]active([[:space:]]|$)' || true)
    ((active == 2)) && break
    if ((i >= 90)); then
        echo "Controllers did not become active within the time limit." >&2
        exit 1
    fi
    sleep 2
done

echo "Waiting for the first overhead detections..."
until timeout 10 ros2 topic echo --once /vision_node/overhead_objects std_msgs/msg/String >/dev/null 2>&1; do
    sim_alive
done

sorter_args=()
[[ -n "$color" ]] && sorter_args=(--ros-args -p "color:=$color")

# pick_block.py runs on the system Python and starts placo from .venv itself.
echo "Starting the block sorter."
status=0
ros2 run so101_description pick_block.py "${sorter_args[@]}" || status=$?
if ((status != 0)); then
    echo "The block sorter exited with status $status." >&2
    exit "$status"
fi

echo "Sorting finished. Gazebo is still running; press Ctrl+C to stop it."
wait "$sim_pid" || true
