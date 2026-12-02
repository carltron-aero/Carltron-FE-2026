#!/usr/bin/env bash
set -e

runtime=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$runtime"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="/usr/local/lib/python3/dist-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="/usr/local/lib/aarch64-linux-gnu:/usr/local/lib:${LD_LIBRARY_PATH:-}"
exec /home/carl/venvs/robot/bin/python -B tools/measurement/run_combined_competition.py "$@"
