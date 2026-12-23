export RUNTIME="$(cd "$(dirname "${BASH_SOURCE[0]}")"/../../runtime && pwd)"
export SONIC_ROOT="$RUNTIME/official"
export TensorRT_ROOT=$HOME/TensorRT onnxruntime_ROOT=$HOME/.local/onnxruntime CUDAToolkit_ROOT=$HOME/.local/cuda-toolkit-active CUDA_HOME=$HOME/.local/cuda-toolkit-active
export CMAKE_PREFIX_PATH=$HOME/.local/zmq:$HOME/.local/msgpack:$TensorRT_ROOT:$onnxruntime_ROOT:$CUDA_HOME
export CPATH=$HOME/.local/msgpack/include:$HOME/.local/zmq/include:$CUDA_HOME/include:$TensorRT_ROOT/include
export LIBRARY_PATH=$HOME/.local/zmq/lib:$CUDA_HOME/lib64:$TensorRT_ROOT/lib:$onnxruntime_ROOT/lib
export LD_LIBRARY_PATH=$LIBRARY_PATH:$SONIC_ROOT/gear_sonic_deploy/thirdparty/unitree_sdk2/thirdparty/lib/x86_64:${LD_LIBRARY_PATH:-}
export PKG_CONFIG_PATH=$HOME/.local/zmq/lib/pkgconfig
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
