#!/usr/bin/env bash
set -e

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is required at /opt/ros/jazzy." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash

for command in rosdep colcon; do
    if ! command -v "$command" >/dev/null; then
        echo "Install $command on the lab computer before running setup." >&2
        exit 1
    fi
done

rosdep install --from-paths src --ignore-src -y

if [[ ! -x .venv/bin/python ]]; then
    if ! /usr/bin/python3 -m ensurepip --version >/dev/null 2>&1; then
        sudo apt-get install -y python3-venv
    fi
    /usr/bin/python3 -m venv --system-site-packages .venv
fi
.venv/bin/python -m pip install 'placo==0.12.0' \
    'robokin[placo] @ https://github.com/legalaspro/robokin/archive/8ae1ee6eb40095027c373b27e60f1d22f9667a99.tar.gz'

colcon build --symlink-install
source install/setup.bash
exec ros2 launch so101_description sim.launch.py "$@"
