# EECE5554 · Unitree G1 odometry simulation

This repository contains the simulation and recording component of the Northeastern EECE5554 final project. A pretrained G1 actor and foothold predictor drive a 29-DoF humanoid around a mixed indoor–outdoor 50 m CCW course. A lookahead path follower uses simulator pelvis feedback. ROS 2 records synchronized observations for offline odometry comparisons.

## Recorded configurations

The four Git tags select complete source configurations. Check out the desired tag in a fresh clone or worktree **before** preparing the runtime. Each source tree retains the corresponding controller, terrain, optics, recorder and stream checks.

| Tag | Environment | Target | Physics / encoder rate | Camera elevation, FoV (H × V), pixels | First goal entry |
|---|---|---:|---:|---|---:|
| R1 | Original | 0.3 m/s | 200 Hz | −47.6°, 69.41° × 42.57°, 1280 × 720 | 206.450 s |
| R2 | Samson revised | 0.3 m/s | 1000 Hz | −37.6°, 69.41° × 42.57°, 1280 × 720 | 231.082 s |
| R3 | Samson revised | 1.0 m/s | 1000 Hz | −37.6°, 69.41° × 42.57°, 1280 × 720 | 74.002 s |
| R4 | Samson revised | 1.0 m/s | 1000 Hz | Level, 90° × 65°, 1284 × 818 | 74.002 s |

The 50 Hz policy is shared across configurations. At the 1.0 m/s target, measured mean route progression during navigation was 0.725 m/s. Success uses a 0.15 m first-entry radius followed by 10 s of zero commands. The run identifier and MCAP SHA256 for the checked-out configuration are in `recording_reference.json`.

## Assets and environment

Use Linux, Python 3.12, standalone Isaac Sim `6.2.0-rc.14+release.52805.02189a84.gl`, Isaac Lab 3.0.0 at `e3f7d9ff1f5d7f8280de3ece9000b7117f66bcf4`, ROS 2 Jazzy, the MCAP storage plugin, Fast DDS, bubblewrap with bind-fd support, and system NumPy, SciPy and PyYAML. The recorded machine used Ubuntu 24.04 and an RTX 5090 Laptop GPU. Use a Linux filesystem for this checkout and local symlinks.

Obtain the upstream [Watch Your Step FPM repository](https://github.com/leggedrobotics/foothold-prediction-model) at `20009c33639a55c100c21e0c4747bec13b22f161`, including its G1 USD assets and two demo checkpoints. Obtain NVIDIA's Example_Rotary.usda from the matching sensor asset distribution or the team's licensed installation. For R2–R4, obtain the three original wall, floor and outdoor-soil textures from Samson's shared updated environment. The preparation script checks SHA256 before linking any asset. Keep these source files available for the lifetime of the checkout.

From the repository root, set the paths to your local copies:

```bash
export ISAAC_SIM_DIR_62=/path/to/isaac-sim-standalone-6.2.0-linux-x86_64
export ISAACLAB_DIR_30=/path/to/IsaacLab_3_0
python3.12 scripts/prepare_assets.py --fpm /path/to/foothold-prediction-model \
  --rotary /path/to/Example_Rotary.usda --textures /path/to/Samson/textures
bash simulation/fpm_navigation/sim62/setup_environment.sh
```

## Record and validate

Select a mounted, writable, dedicated exFAT volume and supply its actual filesystem UUID. Run one explicit test at a time. The recorder verifies the mount and available space, creates a unique directory, binds outputs to the open filesystem and starts recording before launching the headless simulation. A full capture requires at least 60 GiB free at startup.

```bash
export G1_RECORD_MOUNT=/absolute/mountpoint
export G1_RECORD_UUID=YOUR_VOLUME_UUID
python3 simulation/fpm_navigation/phase4/record_course_t9.py smoke
# Select this separately to record the whole route:
python3 simulation/fpm_navigation/phase4/record_course_t9.py full
```

Outputs are under `$G1_RECORD_MOUNT/EECE5554/rosbag2/`; use the run directory printed by the recorder. The built-in Phase 4 verifier checks counts, header cadence, image synchronization, transforms and joint telemetry. For offline reading and playback:

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag info /path/to/run/bag
ros2 bag play /path/to/run/bag
```

The bag contains LiDAR (10 Hz), the Mid-360 IMU (200 Hz), RGB, depth and CameraInfo (30 Hz each), joint states, dynamic and static TF, three world-frame sensor poses, and /clock. LiDAR is a periodic rotary approximation with native per-return timestamps. JointState contains solver positions and velocities. Revised runs can derive ankle kinematics in IMU axes offline. The reported results refer to the archived recordings; this source release received static checks only.

## Credits and distribution

Jingshu Yang integrated and validated the simulation and recording pipeline. Samson Wu supplied the revised terrain, materials and four additional corridor fill lights. The upstream ETH Zurich FPM project supplies the pretrained locomotion system. Its locally adapted Python overlay and applicable notices are included under `third_party/` (code under `simulation/fpm_navigation/sim62/overlay/`). Unitree assets and pretrained weights are obtained separately. The packaged sky derivative has its CC0 source notice in `simulation/textures/sky/LICENSE.txt`. Project-generated base materials are included. The release ships the team scene USDs; Samson's three additional image textures require the separately supplied files because individual redistribution terms were not established.

## Final Report description

The simulation release implements a reproducible 50 m closed-loop Unitree G1 odometry benchmark in Isaac Sim 6.2. It integrates pretrained locomotion, lookahead path following, calibrated RGB-D and simulated Mid-360 sensing, and a ROS 2 MCAP recording and validation pipeline. Four versioned configurations capture the progression from 200 Hz joint measurements to physics-step 1 kHz acquisition and a forward-facing camera for camera–LiDAR overlap experiments.

## Offline analysis on the final branch

Source ROS 2 Jazzy and select a completed run folder containing `bag/` and `sim62_runs/`. The overlap script samples one scan per integer navigation second and writes its CSV and JSON to a new output directory.

```bash
python3 scripts/course_overlap.py /path/to/run /path/to/new-analysis
```

For the native 1 kHz audit, run `python3 scripts/check_joint_clock.py /path/to/run` after Phase 4 stream verification. The audit expects a writable `postflight/` folder. Use a working copy when writing derived files. The foot-kinematics script accepts the same run directory. It derives bilateral ankle-roll origin positions and velocities in the moving IMU frame.

For citation, use the permanent GitHub commit link once the team selects its repository. The source tags identify the archived experimental configurations. The tip also contains this cross-configuration overlap analysis.
