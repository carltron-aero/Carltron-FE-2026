#!/bin/bash
set -e
cd -- "$(dirname -- "$0")"
source /opt/ros/jazzy/setup.bash
exec /home/carl/venvs/robot/bin/python -B run_clean_pair.py "$@"
