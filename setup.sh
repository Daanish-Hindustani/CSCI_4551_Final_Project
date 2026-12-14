#!/usr/bin/env bash
# Build the workspace, start the Gazebo simulation, and run the block sorter.
#
# Usage: ./setup.sh [--color COLOR] [--sim-only] [launch args, e.g. gui:=false]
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
    echo "Install colcon (python3-colcon-common-extensions) before running setup." >&2
    exit 1
fi

# Install the ROS packages listed in src/*/package.xml. rosdep is optional:
# without it, the check below names any package that is still missing.
if command -v rosdep >/dev/null; then
    rosdep install --from-paths src --ignore-src -y
else
    echo "rosdep not found; skipping automatic ROS dependency install." >&2
fi

missing=()
for pkg in ros_gz_sim ros_gz_bridge gz_ros2_control controller_manager \
        joint_state_broadcaster joint_trajectory_controller ros2controlcli \
        robot_state_publisher cv_bridge; do
    ros2 pkg prefix "$pkg" >/dev/null 2>&1 || missing+=("ros-jazzy-${pkg//_/-}")
done
if ((${#missing[@]})); then
    echo "Missing ROS packages. Install them with:" >&2
    echo "  sudo apt install ${missing[*]}" >&2
    exit 1
fi

if [[ ! -x .venv/bin/python ]]; then
    if ! /usr/bin/python3 -m ensurepip --version >/dev/null 2>&1; then
        sudo apt-get install -y python3-venv
    fi
    /usr/bin/python3 -m venv --system-site-packages .venv
fi
.venv/bin/python -m pip install 'placo==0.12.0' \
    'robokin[placo] @ https://github.com/legalaspro/robokin/archive/8ae1ee6eb40095027c373b27e60f1d22f9667a99.tar.gz'
if ! .venv/bin/python -c 'import cv2, placo, robokin.placo' >/dev/null; then
    echo "The sorter's Python environment cannot import cv2/placo (see the error above)." >&2
    exit 1
fi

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

echo "Starting the block sorter."
status=0
.venv/bin/python install/so101_description/lib/so101_description/pick_block.py \
    "${sorter_args[@]}" || status=$?
if ((status != 0)); then
    echo "The block sorter exited with status $status." >&2
    exit "$status"
fi

echo "Sorting finished. Gazebo is still running; press Ctrl+C to stop it."
wait "$sim_pid" || true
