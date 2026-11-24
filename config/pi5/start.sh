#!/bin/bash
# Start the LiDAR or application under the Pi's configured environment.
set -eo pipefail

component=${1:?Specify lidar, competition or robot}
shift
: "${CARLTRON_REPO:?Set CARLTRON_REPO to the repository checkout}"
cd "$CARLTRON_REPO"
source "${CARLTRON_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

case "$component" in
    lidar)
        : "${CARLTRON_LIDAR_WS:?Set CARLTRON_LIDAR_WS to the built LiDAR workspace}"
        source "$CARLTRON_LIDAR_WS/install/setup.bash"
        exec ros2 run rplidar_ros rplidar_node --ros-args \
            --params-file config/pi5/rplidar-s3-uart.yaml "$@"
        ;;
    robot|competition)
        : "${CARLTRON_VENV:?Set CARLTRON_VENV to the robot virtual environment}"
        export PYTHONPATH="/usr/local/lib/python3/dist-packages:/usr/local/lib/python3.12/dist-packages:/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
        export LD_LIBRARY_PATH="/usr/local/lib/aarch64-linux-gnu:/usr/local/lib:/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        source "$CARLTRON_VENV/bin/activate"
        if [[ $component == competition ]]; then
            exec python3 src/competition/commission.py "$@"
        fi
        exec python3 src/previous-version/src/tests/perception_web_test.py "$@"
        ;;
    *)
        printf 'Unknown Carltron component: %s\n' "$component" >&2
        exit 2
        ;;
esac
