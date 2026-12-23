#!/bin/bash
set -eu
base="$(dirname "$(realpath "$0")")"
version=add56
policy="$(realpath "$base/../../checkpoints/T1_l3/add56")"
decoder="$policy/model_decoder.onnx"
source "$base/env.sh"
cd "$RUNTIME"
export HAS_ROS2=0
echo "T1_l3  |  $version  |  NVIDIA SONIC Release  |  MuJoCo loopback" | tee -a "$base/logs/policy.log"
echo 'Wait for Init Done, then ABXY. Stand still, then A+X. No hoist or keyboard release required.'
exec stdbuf -oL -eL "$SONIC_ROOT/gear_sonic_deploy/target/release/g1_deploy_onnx_ref" lo "$decoder" "$RUNTIME/reference/" \
 --obs-config "$base/observation_config.yaml" --encoder-file "$policy/model_encoder.onnx" \
 --planner-file planner/target_vel/V2/planner_sonic.onnx --input-type zmq_manager --output-type all \
 --zmq-host 127.0.0.1 --zmq-port "${T1_POSE_PORT:-15566}" --zmq-out-port "${T1_FEEDBACK_PORT:-15567}" --disable-crc-check > >(tee -a "$base/logs/policy.log") 2>&1
