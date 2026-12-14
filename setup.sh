#!/usr/bin/env bash
set -e

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is required at /opt/ros/jazzy." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash

for command in colcon gz; do
    if ! command -v "$command" >/dev/null; then
        echo "$command must already be available on the lab computer." >&2
        exit 1
    fi
done

if [[ ! -x .venv/bin/python ]] || ! .venv/bin/python -m pip --version >/dev/null 2>&1; then
    if ! /usr/bin/python3 -m venv --system-site-packages .venv; then
        echo "The lab's Python must support creating a virtual environment with pip." >&2
        exit 1
    fi
fi
# Install sorter dependencies locally so pip leaves Ubuntu's SciPy alone.
# The sorter imports Ubuntu's OpenCV, which uses the NumPy 1 ABI.
.venv/bin/python -m pip install --ignore-installed 'numpy<2' 'placo==0.12.0' \
    'robokin[placo] @ https://github.com/legalaspro/robokin/archive/8ae1ee6eb40095027c373b27e60f1d22f9667a99.tar.gz'

colcon build --symlink-install
source install/setup.bash
exec ros2 launch so101_description sim.launch.py "sorter_python:=$PWD/.venv/bin/python" "$@"
