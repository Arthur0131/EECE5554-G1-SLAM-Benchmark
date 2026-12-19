# KILVO

This tree is the ROS 2 Jazzy port used for the EECE5554 G1 benchmark. Repository-relative build and run commands are in [`../../README.md`](../../README.md) and [`../HOW-TO-RUN.md`](../HOW-TO-RUN.md). Set `KILVO_WS` to this `kilvo_sources` directory and `G1_BAG` to the recorded bag before running the commands below.

**Kinematic-Inertial-LiDAR-Visual Odometry with Robust Multimodal Adaptation for Humanoid Robots**

<a href="https://ieeexplore.ieee.org/document/11663305"><img src="https://img.shields.io/badge/Paper-IEEE-brightgreen"></a>
<a href="https://arxiv.org/pdf/2608.05647v1"><img src="https://img.shields.io/badge/Paper-ArXiv-brightgreen"></a>
<a href="https://www.youtube.com/watch?v=rXk0EDo8RFU"><img src="https://img.shields.io/badge/Video-YouTube-orange"></a>
<a href="https://wiki.ros.org/noetic/"><img src="https://img.shields.io/badge/Build-ROS1-blue"></a>

## 1. Introduction
KILVO fully utilizes the sensors commonly equipped on humanoid robots, including joint encoders, IMU, LiDAR, and camera, within an asynchronous-sequential hybrid ESIKF. The inertial data are used for prediction, leg kinematics are processed asynchronously at a high rate, while exteroception is updated sequentially. The framework features multimodal adaptation to resist sensor failures and degradation. A compact contact estimation module is also integrated.

<div align=center>
<img src="pics/system_overview.jpg" width="100%">
</div>
<p align="center"> </p>

## 2. KILVO Dataset

### 2.1 Sensor Configuration

* **10 Hz LiDAR & 200 Hz IMU**: Livox Mid360, embedded in the G1 head.

  rostopic: `/livox/lidar`, `/livox/imu`

* **10 Hz Camera_1**: Realsense D455.

  rostopic: `/camera/color/image_raw`

* **10 Hz Camera_2**: Hikvision MV-CU013.

  rostopic: `/camera/image`

* **1 kHz Leg Kinematics**: The foot info in the LiDAR frame, calculated by leg kinematics based on the joint encoders.

  rostopic: `/g1/joint_state`

More details are provided in [dataset_info.md](./dataset_info.md).

### 2.2 Download

We have released a total of 15 sequences for humanoid robot SLAM in rosbag format. 

The sequences in the KILVO dataset can be downloaded from [OneDrive](https://1drv.ms/f/c/2E0069138F9E166E/IgCSBbkSo0qmQqyLiXgOYP_yAe_pTYyMJnpF1HG22t4NnVs?e=AAccdg).

## 3. Prerequisites

### 3.1 Ubuntu and ROS

Our code is tested on Ubuntu 20.04 with [ROS Noetic](https://wiki.ros.org/noetic).

### 3.2 PCL, Eigen and OpenCV

Eigen>=3.3.4, Follow [Eigen Installation](https://eigen.tuxfamily.org/index.php?title=Main_Page).

OpenCV>=4.2, Follow [OpenCV Installation](https://opencv.org/).

PCL>=1.8, Follow [PCL Installation](https://pointclouds.org/).

For Ubuntu 20.04, the default PCL and Eigen are enough to work normally.

### 3.3 Sophus and Vikit

[Sophus Installation](https://github.com/strasdat/Sophus) for the non-templated/double-only version.

```bash
git clone https://github.com/strasdat/Sophus.git
cd Sophus
git checkout a621ff
mkdir build && cd build && cmake ..
make
sudo make install
```

KILVO uses the [Vikit](https://github.com/xuankuzcr/rpg_vikit) from FAST-LIVO2 for camera models and mathematical utilities.

```bash
cd catkin_ws/src
git clone https://github.com/xuankuzcr/rpg_vikit.git
```

## 4. Build

Clone KILVO into the catkin workspace:

```bash
cd catkin_ws/src
git clone https://github.com/JixinGao/KILVO
cd ../
catkin_make
source devel/setup.bash
```

## 5. Run

### 5.1 Run on KILVO's Dataset

Download a sequence from [Section 2.2](#22-download) and select the launch file.
The launch files load the corresponding camera intrinsics and sensor configuration automatically.


**Realsense D455**

```bash
roslaunch kilvo mapping_mid360_d455i.launch
rosbag play YOUR_DOWNLOADED.bag
```

**Hikvision MVS**

```bash
roslaunch kilvo mapping_mid360_mvs.launch
rosbag play YOUR_DOWNLOADED.bag
```

- To disable contact visualization, comment out the line that launches `plot_rt.py` in the launch file. The script requires `python3-numpy` and `python3-matplotlib`.

### 5.2 Run on other Dataset

Configure the enabled sensors according to your setup and verify ROS topics. Set `en_auto_mode` to enable or disable adaptive modality switching during KILVO operation. Update the camera intrinsics and sensor extrinsics for your own setup.

An example for [LIKO dataset](https://github.com/Mr-Zqr/LIKO) is provided in [`liko_dataset.yaml`](config/liko_dataset.yaml) and [`mapping_liko.launch`](launch/mapping_liko.launch).

## ROS 2 Jazzy on Ubuntu 24.04

This checkout includes a ROS 2 port for Ubuntu 24.04 and Jazzy. The original
instructions above describe the ROS 1 Noetic build. The port builds the
ROS-independent part of the adjacent `rpg_vikit` checkout and does not build
its ROS 1 `vikit_ros` package.

Install the ROS and system dependencies if they are not already present:

```bash
sudo apt update
sudo apt install ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-rviz2 \
  libpcl-dev libeigen3-dev libopencv-dev libboost-thread-dev
```

KILVO uses the double-only Sophus API. Check out the revision specified by the
upstream project. This older Sophus revision also needs the compatibility
changes in [`patches/sophus-jazzy.patch`](patches/sophus-jazzy.patch); apply it
once after checking out or resetting Sophus. The check below makes this safe to
rerun when the patch is already present. Then build only the ROS 2 KILVO package:

```bash
cd $KILVO_WS
git -C Sophus switch --detach a621ff
if ! git -C Sophus apply --reverse --check ../KILVO/patches/sophus-jazzy.patch >/dev/null 2>&1; then
  git -C Sophus apply ../KILVO/patches/sophus-jazzy.patch
fi
source /opt/ros/jazzy/setup.bash
colcon build --packages-select kilvo \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

For this sequence, run LiDAR+IMU odometry. The recorded joint states contain
29 joint angles, while KILVO leg mode expects Cartesian foot positions and
velocities. The RGB mode also diverges on this recording, so the LIO profile
disables both vision and leg inputs. Its settings are in
[`config/course_run_01.yaml`](config/course_run_01.yaml).

Normalize the source bag timestamps before replay. Its MCAP storage timestamps
span about 396 seconds, while the sensor header timestamps use the 105.5-second
simulation clock. The helper writes a new bag beside the source and leaves the
original untouched. `--no-images` skips RGB sidecar conversion because the
LIO profile does not consume images. Keep several GB free for
the output bag and temporary sort index.

```bash
python3 $KILVO_WS/KILVO/scripts/make_sim_time_bag.py \
  $COURSE_RUN_01 \
  $COURSE_RUN_01_KILVO_LIO \
  --no-images --scratch-dir /tmp
```

Start KILVO in one terminal:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 run kilvo kilvo --ros-args --params-file \
  $KILVO_WS/KILVO/config/course_run_01.yaml
```

In a second terminal, play a short segment first:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 bag play \
  $COURSE_RUN_01_KILVO_LIO \
  --clock --rate 1.0 --playback-duration 12 \
  --topics /tf_static /imu/data /point_cloud /odom
```

Remove `--playback-duration 12` to process the full sequence:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 bag play \
  $COURSE_RUN_01_KILVO_LIO \
  --clock --rate 1.0 \
  --topics /tf_static /imu/data /point_cloud /odom
```

The node publishes `/aft_mapped_to_init`, `/path`, and `/cloud_registered`.
Start RViz separately with the installed `rviz_cfg/kilvo.rviz` to view the map:

```bash
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix kilvo)/share/kilvo/rviz_cfg/kilvo.rviz"
```

The course point clouds are XYZ-only and have no per-point acquisition times,
so KILVO treats each cloud as an instantaneous scan and cannot deskew it. A
full 1x replay on this machine published 901 odometry estimates and exited
cleanly. After a fixed 2D rotation and translation (without scaling), the
estimate has 3.85 m horizontal RMS error, 8.98 m 95th-percentile error, and
9.60 m maximum error against the bag's `/odom` reference. Its path length is
49.85 m versus 49.80 m for `/odom`, but it fails to close the loop: estimated
net displacement is 14.88 m versus 0.21 m. An earlier run had much lower error,
so the full course trajectory is not repeatable yet. `/odom` is the recording's
reference, not independent ground truth; compare trajectories after rigid
alignment because their raw frames have different yaw and translation.

To experiment with vision, set `common.img_en` to `1` and include the RGB
sidecar using the converter's default image sampling. That mode was not reliable
on this recording, so the shipped course configuration keeps it disabled.

### Course run with leg kinematics (KILO mode)

The course bag contains 29 raw G1 joint angles and velocities, but its `/tf`
topic only contains `odom -> pelvis`; it does not contain foot-link transforms.
`scripts/make_sim_time_bag.py --with-leg-kinematics` derives those observations
from G1 waist/leg forward kinematics and the fixed torso-to-IMU transform in
`/tf_static`. It adds a `/kilvo/leg_kinematics` `JointState` topic. Its first
six `position` and `velocity` values are left and
right foot XYZ in KILVO's pre-extrinsic LiDAR coordinates. Velocities use
centered differences over simulation timestamps. The foot reference point is
the center of the four ankle-roll collision spheres in the Unitree G1 29-DoF
description; the KILO profile keeps `kio.ankle2sole_model` at zero to avoid
applying that offset twice.

Create the converted bag (the converter refuses to overwrite an existing
output directory):

```bash
source /opt/ros/jazzy/setup.bash
python3 $KILVO_WS/KILVO/scripts/make_sim_time_bag.py \
  $COURSE_RUN_01 \
  $COURSE_RUN_01_KILVO_KILO \
  --no-images --with-leg-kinematics \
  --leg-kinematics-config $KILVO_WS/KILVO/config/course_run_01_kilo.yaml \
  --scratch-dir /tmp
```

Then start KILVO with [`config/course_run_01_kilo.yaml`](config/course_run_01_kilo.yaml)
and replay the converted inputs:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 run kilvo kilvo --ros-args --params-file \
  $KILVO_WS/KILVO/config/course_run_01_kilo.yaml
```

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 bag play \
  $COURSE_RUN_01_KILVO_KILO \
  --clock --rate 0.5 --read-ahead-queue-size 10000 \
  --topics /tf_static /imu/data /joint_states /kilvo/leg_kinematics /point_cloud /odom
```

The converted bag contains 21,040 foot-kinematics messages. The initial
full-run failure was KIO contact detection: both feet stayed marked as planted,
so KIO applied fixed-foot constraints during swing. With the default profile,
the foot score peaked near 0.22 while lift-off required 10. The contact code
also waits for 50 leg messages after contact before allowing another lift;
these 200 Hz messages make that a 0.25-second gate, and the IMU contact branch
kept resetting it on this simulated gait.

The course profile now uses a foot score threshold of 2, matching landing
threshold 2, a scale of 0.5, and `contact.d_conta_thres: 1000` to keep the
IMU-only contact branch from resetting the leg-kinematics gate. This leaves
foot velocity and the foot-height landing check to drive KIO contact state.
The full 0.5x replay completed over 105.23 seconds and published 21,835
odometry estimates. Against `/odom`, after 2D rigid alignment, horizontal RMS
error is 0.103 m (0.170 m at the 95th percentile, 0.456 m maximum). At 1 Hz,
the estimated path length is 49.99 m versus 49.42 m for `/odom`. The raw 200 Hz
path length is 80.03 m because high-rate estimate jitter accumulates when
distance is summed sample by sample; endpoint error after alignment is 0.335 m.
The left and right feet are marked in contact for 55% and 58% of the run, with
median stance and swing intervals of 0.25 s and 0.195 s. A few contact intervals
are longer, so the course-specific profile should be treated as calibrated for
this recording rather than a general robot setting.

The cloud messages still lack per-point timestamps, so LIO cannot deskew them.
The full tuned run's trajectory, trace, contact stream, and summary are in
`$G1_RESULTS_DIR/course_run_01_kilvo_kilo_validation/contact_tuned_full/`.
`trajectory.png` compares the estimated path with `/odom`, and
`contact_states.png` shows the original always-contact result beside the tuned
left/right stance and swing states.

### Jingshu 50 m simulation with a timestamped rotating LiDAR

[`config/jingshu_50m.yaml`](config/jingshu_50m.yaml) selects `/point_cloud` and
`/imu/data` in LiDAR+IMU mode and uses the transforms and camera intrinsics
recorded with the dataset. Set `preprocess.lidar_type: 8` for its
`PointCloud2` layout: float32 x/y/z/intensity and a little-endian `UINT32[2]`
`timestamp` field containing absolute nanoseconds. The preprocessor converts
those times to per-point scan offsets and aligns the scan start to the first
point, so IMU deskew follows the rotating scan instead of treating it as an
instantaneous cloud.

The supplied `bag/bag_0.mcap` is present beside `bag/metadata.yaml`; run KILVO
directly on it (no timestamp conversion is needed):

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 run kilvo kilvo --ros-args --params-file \
  $KILVO_WS/KILVO/config/jingshu_50m.yaml
```

In another terminal, play the LIO inputs and ground-truth LiDAR pose for
comparison:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 bag play \
  $G1_BAG \
  --clock --rate 0.5 --read-ahead-queue-size 10000 \
  --topics /tf_static /imu/data /point_cloud /ground_truth/g1_lidar
```

The full 216.44-second bag completed at 0.5x and produced 2,159 KILVO odometry
estimates. Against `/ground_truth/g1_lidar`, a fixed 2D rotation and translation
(without scaling) gives 0.253 m horizontal RMS error, 0.367 m 95th-percentile
error, and 0.427 m maximum error. The estimated path length is 52.54 m versus
53.27 m for ground truth. The per-point timestamp parser reports a 99.9 ms scan
span for each 10 Hz rotating-LiDAR scan, and the full replay recorder reported
no transport drops. Validation outputs are saved under
`$G1_RESULTS_DIR/kilvo_validation_full/`
(`trajectory.png`, `trajectory.csv`, and `summary.txt`).

### Full KILVO on Jingshu (RGB, legs, IMU, and LiDAR)

KILVO does not read raw joint angles as foot measurements. Run the bridge below
to convert `/joint_states` into `/kilvo/leg_kinematics` using the G1 forward
kinematics and the Jingshu sensor transforms. The bridge uses a centered
velocity difference, so its output trails the newest joint sample by one
sample. KILVO uses the RGB stream; it does not consume `/depth` or
`/camera_info`. [`config/jingshu_50m_full.yaml`](config/jingshu_50m_full.yaml)
enables vision and leg inputs in addition to LiDAR and IMU.

Start the bridge in one terminal:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
python3 $KILVO_WS/KILVO/scripts/stream_g1_leg_kinematics.py \
  --config $KILVO_WS/KILVO/config/jingshu_50m.yaml
```

Start KILVO in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 run kilvo kilvo --ros-args --params-file \
  $KILVO_WS/KILVO/config/jingshu_50m_full.yaml
```

Then play the sensor topics. Add `--playback-duration 15` to begin with a short
trial; remove it for the full sequence.

```bash
source /opt/ros/jazzy/setup.bash
source $KILVO_WS/install/setup.bash
ros2 bag play \
  $G1_BAG \
  --clock --rate 0.5 --read-ahead-queue-size 10000 \
  --topics /tf_static /imu/data /joint_states /point_cloud /rgb
```

The full 216.44-second replay completed with all four modalities enabled,
publishing 41,999 KILVO poses and 43,285 derived foot observations. Against
`/ground_truth/g1_lidar`, a fixed 2D rotation and translation (no scale) gives
0.112 m horizontal RMS error, 0.248 m 95th-percentile error, and 0.418 m
maximum error. At 10 Hz, the estimated path length is 59.05 m versus 53.26 m
for ground truth, so the pose track is close but has extra path variation. The
run also logged repeated `dt = 0` warnings; rosbag recording reported no
transport drops. Validation files are in
`$G1_RESULTS_DIR/kilvo_validation_full_sensors/`.

### Noise-augmented Jingshu bag

Create a deterministic noisy copy without changing the original 35 GB bag:

```bash
source /opt/ros/jazzy/setup.bash
python3 $KILVO_WS/KILVO/scripts/add_dataset_sensor_noise.py \
  $G1_BAG \
  $G1_BAG_NOISY \
  --seed 42 --imu-rate-hz 200 --rgb-sigma-dn 2
```

The script adds Mid-360 range noise after accounting for the existing RTX
range noise, ICM-40609 white IMU noise plus a documented fixed-bias proxy,
2-DN Gaussian RGB noise, 15-bit joint position quantization, and velocity
noise derived from quantization at the measured sample interval. It omits
`/depth` and preserves TF, clock, camera calibration, and all ground-truth
topics. The output contains `noise_manifest.json` with the seed, parameters,
and assumptions.
The ICM-40609 datasheet does not publish the Allan-deviation minimum values
required for the Gauss-Markov bias model in the evaluation note; the script
therefore records its fixed-offset approximation explicitly.

## Citation

Our paper is published by IEEE TMECH 2026.
If you find this work useful for your research, please consider citing:

```bibtex
@ARTICLE{gao2026kilvo,
  author={Gao, Jixin and Liu, Fucheng and Zhang, Teng and Zha, Fusheng},
  journal={IEEE/ASME Transactions on Mechatronics}, 
  title={KILVO: Kinematic–Inertial–LiDAR–Visual Odometry With Robust Multimodal Adaptation for Humanoid Robots}, 
  year={2026},
  volume={},
  number={},
  pages={1-12},
  doi={10.1109/TMECH.2026.3721778}}
```

## Acknowledgments

We thank the [HKU-Mars-Lab](https://github.com/hku-mars) for their contributions to the community. Their work has provided an important foundation and inspiration for our research.
