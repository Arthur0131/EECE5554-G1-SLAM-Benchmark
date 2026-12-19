# KILVO and ORB-SLAM3 odometry experiments

This folder adds the KILVO ROS 2 Jazzy implementation and the accompanying timestamp-synchronization, leg-kinematics, sensor-noise, modality-ablation, and evaluation scripts used for the EECE5554 G1 50 m benchmark. It also includes the ORB-SLAM3 RGB-D noise-injection, recording, and clean-versus-noisy evaluation scripts.

The simulation and recording pipeline remains in the repository root. This contribution does not change those files.

## Layout

```text
odometry/
├── README.md
├── AI_USAGE.md
├── KILVO_RESULTS_SUMMARY.md
├── kilvo_sources/          # ROS 2 KILVO package, Sophus, rpg_vikit
├── scripts/
│   ├── add_dataset_sensor_noise.py
│   ├── playback/           # ordered / noisy bag players
│   └── evaluation/         # ATE / RPE scripts
└── orbslam3/               # noisy RGB-D player, recorder, evaluator
```

MCAP recordings, trajectory CSVs, plots, ZIP archives, caches, and macOS metadata are omitted. Provide bags and result directories locally.

## Environment

Use Ubuntu 24.04 with ROS 2 Jazzy, plus:

```bash
sudo apt update
sudo apt install ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-rviz2 libpcl-dev libeigen3-dev libopencv-dev libboost-thread-dev \
  python3-numpy python3-scipy python3-yaml python3-pandas
```

Set local paths. Defaults are relative to the current working directory:

```bash
export G1_BAG=/path/to/full_50m/bag
export G1_GT_BAG=/path/to/full_50m/bag
export G1_RESULTS_DIR=/path/to/results
```

`G1_BAG` is the recorded G1 MCAP directory. Evaluation reads `/ground_truth/g1_lidar` from `G1_GT_BAG` and `/aft_mapped_to_init` from result bags under `G1_RESULTS_DIR`.

## Build KILVO

```bash
cd odometry/kilvo_sources
source /opt/ros/jazzy/setup.bash
colcon build --packages-select kilvo \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

The bundled Sophus tree already includes the Jazzy compatibility patch. Keep `KILVO/`, `Sophus/`, and `rpg_vikit/` as siblings.

## Reproduce the 140-second clean ablations

These runs used timestamp-ordered playback at 0.25x with added sensor noise disabled.

LiDAR + IMU:

```bash
source /opt/ros/jazzy/setup.bash
source odometry/kilvo_sources/install/setup.bash
ros2 run kilvo kilvo --ros-args --params-file \
  odometry/kilvo_sources/KILVO/config/jingshu_50m.yaml
# another terminal
python3 odometry/scripts/playback/ordered_g1_kilvo_lio_140s.py
```

LiDAR + IMU + RGB uses `jingshu_50m_rgb_no_leg.yaml`. LiDAR + IMU + legs uses `jingshu_50m_leg_no_rgb.yaml` and the leg bridge:

```bash
python3 odometry/kilvo_sources/KILVO/scripts/stream_g1_leg_kinematics.py \
  --config odometry/kilvo_sources/KILVO/config/jingshu_50m.yaml
```

Record `/aft_mapped_to_init` into `$G1_RESULTS_DIR/<run_name>`, then evaluate:

```bash
python3 odometry/scripts/evaluation/evaluate_kilvo_lio_140s.py
python3 odometry/scripts/evaluation/evaluate_kilvo_rgb_no_leg_140s.py
python3 odometry/scripts/evaluation/evaluate_kilvo_leg_no_rgb_140s.py
```

Preliminary clean 140-second 3D ATE RMSE after rigid SE(3) alignment:

| Configuration | 3D ATE RMSE |
|---|---:|
| LiDAR + IMU | 0.1698 m |
| LiDAR + IMU + RGB | 0.2319 m |
| LiDAR + IMU + legs | 0.5149 m |

Full KILVO with RGB and legs diverged on this recording. See `KILVO_RESULTS_SUMMARY.md`.

## Noise injection

Offline noisy bag copy:

```bash
python3 odometry/scripts/add_dataset_sensor_noise.py \
  "$G1_BAG" /path/to/bag_noisy_seed42 \
  --seed 42 --imu-rate-hz 200 --rgb-sigma-dn 2
```

Online playback with the same models is in `scripts/playback/`. Clean players leave sensor messages unchanged. White-noise players apply LiDAR, IMU, RGB, and joint noise. The bias player keeps a fixed IMU offset sampled from seed 42.

## ORB-SLAM3 noisy RGB-D run

Start ORB-SLAM3, then:

```bash
python3 odometry/orbslam3/record_orb_rgbd_noisy.py
python3 odometry/orbslam3/ordered_g1_orb_noisy_player.py
python3 odometry/orbslam3/evaluate_orb_clean_vs_noisy.py
```

The evaluator expects `$G1_RESULTS_DIR/groundtruth_full50m.csv`, `$G1_RESULTS_DIR/orbslam3_rgbd_full50m.csv`, and `$G1_RESULTS_DIR/noisy_orbslam3/orbslam3_rgbd_full50m.csv`.

## Licenses and attribution

- KILVO: `kilvo_sources/KILVO/LICENSE` (GPLv2) and the citation in `kilvo_sources/KILVO/README.md` (Gao, Liu, Zhang, Zha, IEEE/ASME TMECH 2026). Source headers retain the original KILVO / FAST-LIVO2 notices.
- Sophus: `kilvo_sources/Sophus/LICENSE` plus the MIT-style notices in each Sophus header; bundled non-templated revision used by KILVO.
- rpg_vikit: `kilvo_sources/rpg_vikit/LICENSE` (GPLv3). Camera/math sources compiled into the `kilvo` target keep their original copyright headers, including PTAM-GPL and dvo notices. See `kilvo_sources/rpg_vikit/README.md`.
- G1 leg kinematics follow Unitree's 29-DoF description, cited in `kilvo_g1_leg_kinematics.py`. The repository already includes Unitree's BSD notice in `third_party/unitree_ros_license.txt`.
- AI assistance is disclosed in `AI_USAGE.md`.

Further KILVO run notes are in `kilvo_sources/HOW-TO-RUN.md` and `kilvo_sources/KILVO/README.md`.
