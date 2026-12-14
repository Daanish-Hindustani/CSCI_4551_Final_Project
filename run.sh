#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

ros_setup=/opt/ros/jazzy/setup.bash
if [[ ! -r "$ros_setup" ]]; then
    printf 'ROS 2 Jazzy setup file is missing at %s.\n' "$ros_setup" >&2
    exit 1
fi

source "$ros_setup"
if ! rosdep check --from-paths src --ignore-src >/dev/null 2>&1; then
    if ! rosdep update; then
        printf 'Warning: rosdep update failed. Trying installation with the existing cache.\n' >&2
    fi
    if ! rosdep install --from-paths src --ignore-src -y; then
        printf 'Warning: rosdep install failed. Continuing with installed dependencies.\n' >&2
    fi
fi

colcon build --symlink-install
source install/setup.bash

if [[ ! -x .venv/bin/python ]]; then
    /usr/bin/python3 -m venv --system-site-packages .venv
fi
if ! .venv/bin/python -c 'import cv2; from robokin.placo import PlacoConfig, PlacoKinematics' >/dev/null 2>&1; then
    .venv/bin/python -m pip install --only-binary=numpy,scipy,placo,opencv-python-headless \
        'numpy>=2' opencv-python-headless 'placo==0.12.0' \
        'robokin[placo] @ https://github.com/legalaspro/robokin/archive/8ae1ee6eb40095027c373b27e60f1d22f9667a99.tar.gz'
    .venv/bin/python -c 'import cv2; from robokin.placo import PlacoConfig, PlacoKinematics'
fi

# Give Gazebo and the sorter separate job groups so cleanup can signal both.
set -m
simulation_pid=
sorter_pid=
cleanup() {
    if [[ -n "$sorter_pid" ]]; then
        kill -INT -- "-$sorter_pid" 2>/dev/null || true
    fi
    if [[ -n "$simulation_pid" ]]; then
        kill -INT -- "-$simulation_pid" 2>/dev/null || true
    fi
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

ros2 launch so101_description sim.launch.py &
simulation_pid=$!

# The sorter waits for the trajectory controllers and measured joint states.
ros2 run --prefix .venv/bin/python so101_description pick_block.py "$@" &
sorter_pid=$!

if ! wait -n -p completed_pid "$simulation_pid" "$sorter_pid"; then
    printf 'Gazebo or block sorting failed. See the ROS output above.\n' >&2
    exit 1
fi

if [[ "$completed_pid" == "$simulation_pid" ]]; then
    simulation_pid=
    exit 0
fi

sorter_pid=
wait "$simulation_pid"
