# Run KILVO with all sensors on the G1 50 m dataset

These steps run KILVO with LiDAR, IMU, RGB, and G1 leg kinematics on Ubuntu 24.04 with ROS 2 Jazzy. Point `G1_BAG` at the recorded bag directory that contains `metadata.yaml` and the MCAP file.

KILVO does not use the raw joint angles as foot measurements. The leg bridge converts `/joint_states` into `/kilvo/leg_kinematics`. This profile uses the bag's `/rgb` stream; it does not consume `/depth` or `/camera_info`.

## 1. Install dependencies

```bash
sudo apt update
sudo apt install ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-rviz2 \
  libpcl-dev libeigen3-dev libopencv-dev libboost-thread-dev
```

## 2. Build KILVO

The bundled `Sophus` source is at revision `a621ff2` with the Jazzy compatibility patch already applied. From `odometry/kilvo_sources`:

```bash
export KILVO_WS="$(pwd)"
export G1_BAG=/path/to/full_50m/bag
source /opt/ros/jazzy/setup.bash
colcon build --packages-select kilvo \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

If you replace the bundled Sophus source with a fresh checkout, use revision `a621ff` and apply `KILVO/patches/sophus-jazzy.patch` before building.

Run `source /opt/ros/jazzy/setup.bash` and `source "$KILVO_WS/install/setup.bash"` in each terminal below.

## 3. Start the leg-kinematics bridge

```bash
source /opt/ros/jazzy/setup.bash
source "$KILVO_WS/install/setup.bash"
python3 "$KILVO_WS/KILVO/scripts/stream_g1_leg_kinematics.py" \
  --config "$KILVO_WS/KILVO/config/jingshu_50m.yaml"
```

## 4. Start KILVO with all sensors enabled

```bash
source /opt/ros/jazzy/setup.bash
source "$KILVO_WS/install/setup.bash"
ros2 run kilvo kilvo --ros-args --params-file \
  "$KILVO_WS/KILVO/config/jingshu_50m_full.yaml"
```

Modality ablations:

- LiDAR + IMU: `jingshu_50m.yaml`
- LiDAR + IMU + RGB: `jingshu_50m_rgb_no_leg.yaml`
- LiDAR + IMU + legs: `jingshu_50m_leg_no_rgb.yaml`

## 5. Play the bag

Add `--playback-duration 15` before `--topics` for a short trial. For the timestamp-ordered 140-second experiments, use the players in `odometry/scripts/playback/` instead of `ros2 bag play`.

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag play "$G1_BAG" \
  --clock --rate 0.5 --read-ahead-queue-size 10000 \
  --topics /tf_static /imu/data /joint_states /point_cloud /rgb
```

## 6. View the output (optional)

KILVO publishes `/aft_mapped_to_init`, `/path`, and `/cloud_registered`.

```bash
source /opt/ros/jazzy/setup.bash
source "$KILVO_WS/install/setup.bash"
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix kilvo)/share/kilvo/rviz_cfg/kilvo.rviz"
```
