#!/bin/bash
set -eu
source "$(dirname "$(realpath "$0")")/pythonenv.sh"
exec "$T1_PYTHON" -B -u gear_sonic/scripts/pico_manager_thread_server.py --manager --port "${T1_POSE_PORT:-15566}" --zmq_feedback_port "${T1_FEEDBACK_PORT:-15567}"
