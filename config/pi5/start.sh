#!/bin/bash
# Start the LiDAR or application under the Pi's configured environment.
set -eo pipefail

component=${1:?Specify lidar, combined, competition or robot}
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
    robot|competition|combined)
        : "${CARLTRON_VENV:?Set CARLTRON_VENV to the robot virtual environment}"
        export PYTHONPATH="/usr/local/lib/python3/dist-packages:/usr/local/lib/python3.12/dist-packages:/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
        export LD_LIBRARY_PATH="/usr/local/lib/aarch64-linux-gnu:/usr/local/lib:/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        source "$CARLTRON_VENV/bin/activate"
        if [[ $component == combined ]]; then
            : "${CARLTRON_SECONDARY_OTOS_BUS:?Set the secondary OTOS Linux bus number}"
            : "${CARLTRON_RUNS:?Set a writable recording directory}"
            args=(--secondary-otos-bus "$CARLTRON_SECONDARY_OTOS_BUS" --recordings "$CARLTRON_RUNS" --require-fresh-start
                --obstacle-fast-straights --obstacle-volume-clearance --obstacle-rolling-preview)
            if [[ -n ${CARLTRON_SECONDARY_OTOS_PROFILE:-} ]]; then
                args+=(--secondary-otos-profile "$CARLTRON_SECONDARY_OTOS_PROFILE")
            fi
            if [[ -n ${CARLTRON_DEPTH_LEFT:-} || -n ${CARLTRON_DEPTH_RIGHT:-} ]]; then
                args+=(--depth-left "${CARLTRON_DEPTH_LEFT:?Set the left depth path}"
                       --depth-right "${CARLTRON_DEPTH_RIGHT:?Set the right depth path}")
            fi
            if [[ -n ${CARLTRON_OBSTACLE_CALIBRATION:-} ]]; then
                args+=(--obstacle-calibration "$CARLTRON_OBSTACLE_CALIBRATION")
            fi
            cd src/competition/current
            exec "$CARLTRON_VENV/bin/python" -B tools/measurement/run_combined_competition.py "${args[@]}" "$@"
        fi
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
