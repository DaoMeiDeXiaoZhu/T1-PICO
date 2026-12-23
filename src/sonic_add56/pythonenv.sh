base="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export RUNTIME="$(cd "$base/../../runtime" && pwd)"
export SONIC_ROOT="$RUNTIME/official"
export T1_PYTHON="$(readlink "$RUNTIME/python")"
export PYTHONPATH="$SONIC_ROOT:$SONIC_ROOT/external_dependencies/unitree_sdk2_python"
export LD_LIBRARY_PATH="/opt/apps/roboticsservice/SDK/x64:/opt/apps/roboticsservice/lib"
if [[ -d "$RUNTIME/deps" ]]; then
  export PYTHONPATH="$PYTHONPATH:$RUNTIME/deps:$RUNTIME/deps/cmeel.prefix/lib/python3.10/site-packages"
  export LD_LIBRARY_PATH="$RUNTIME/deps/cmeel.prefix/lib:$LD_LIBRARY_PATH"
else
  export LD_LIBRARY_PATH="$SONIC_ROOT/.venv_teleop/cyclonedds/lib:$LD_LIBRARY_PATH"
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CUDA_VISIBLE_DEVICES='' PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
cd "$SONIC_ROOT"
