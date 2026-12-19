#!/usr/bin/env bash
set -eo pipefail
D=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec ros2 bag record -s mcap --storage-preset-profile zstd_fast --use-sim-time -p 20 \
  --qos-profile-overrides-path "$D/qos.yaml" -o "${1:?expected a new bag directory}" --topics \
  /clock /tf /tf_static /imu/data /point_cloud /rgb /depth /camera_info /joint_states \
  /ground_truth/{imu_frame,g1_lidar,camera_frame}
