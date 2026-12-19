#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
SIM="${ISAAC_SIM_DIR_62:-$HOME/Downloads/isaac-sim-standalone-6.2.0-linux-x86_64}"
# USD caches applied schema definitions on first stage access, ahead of the rig.
schema_dirs=("$SIM"/extscache/omni.usd.schema.omni_sensors-*/usd_plugins
             "$SIM"/exts/isaacsim.robot.schema/pip_prebundle/usd/schema/isaac/sensor_schema)
for schema in "${schema_dirs[@]}"; do
    [[ -f "$schema/plugInfo.json" ]] || { echo "Missing sensor schema: $schema" >&2; exit 1; }
    export PXR_PLUGINPATH_NAME="$schema${PXR_PLUGINPATH_NAME:+:$PXR_PLUGINPATH_NAME}"
done
export G1_PHASE1_SENSORS=1 ROS_DISTRO=jazzy ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-75}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="$SIM/exts/isaacsim.ros2.core/jazzy/lib:${LD_LIBRARY_PATH:-}"
kit_args="--enable isaacsim.sensors.physics.nodes --enable isaacsim.sensors.experimental.physics --enable isaacsim.core.nodes"
kit_args+=" --/rtx/hydra/supportMultiTickRate=true --/renderer/raytracingMotion/enabled=true"
kit_args+=" --/renderer/raytracingMotion/enableHydraEngineMasking=true --/renderer/raytracingMotion/enabledForHydraEngines=0,1,2,3,4"
exec "$HERE/launch.sh" --kit_args="$kit_args" --scenario walk --max-seconds 25 --viz kit --real-time "$@"
