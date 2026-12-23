#!/bin/bash
set -eu
base="$(dirname "$(realpath "$0")")"
source "$base/pythonenv.sh"
exec "$T1_PYTHON" -Bu "$base/t1_scene.py" --interface lo
