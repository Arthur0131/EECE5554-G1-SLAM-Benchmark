# KILVO_ROS2_AUDIT

Read-only audit of the folder at:

`odometry/kilvo_sources` (local checkout used for the original audit)

Inspected on 2026-12-06. Nothing was modified, installed, built, executed, or deleted. This Mac checkout contains source, configs, scripts, and documentation. It does not contain a `build/` or `install/` tree, ROS bags, `noise_manifest.json`, trajectory CSVs, plots, or run logs.

Where the README describes completed runs, those statements are quoted as **README claims**. The result files they name are **not in this folder**, so those runs are **not verified** from artifacts here.

---

## Executive summary

This folder is a **ROS 2 Jazzy source port of KILVO**, plus three project-specific Python tools: a Unitree G1 leg-kinematics bridge, a simulation-time bag converter for an older course recording, and an offline sensor-noise bag copier. It is not a wrapper that launches the original ROS 1 node.

The ROS 2 node is `kilvo` (`src/main.cpp`). It is started with `ros2 run kilvo kilvo --ros-args --params-file <yaml>`. The three files in `KILVO/launch/` are still ROS 1 XML and are not the Jazzy launch path. **ROS 1 does not need to be installed** to build or run this port on a `sensor_msgs/PointCloud2` bag.

The port is aimed at Ubuntu 24.04 and ROS 2 Jazzy. That target is explicit in `HOW-TO-RUN.md` and `KILVO/README.md`. This folder has no compile log, so a successful build of **this** checkout is **not verified**.

Sensor-noise injection **is implemented**, in `KILVO/scripts/add_dataset_sensor_noise.py`. It writes a new MCAP bag and does not edit the input. The models are:

- LiDAR: extra radial Gaussian range noise, added in quadrature on top of an assumed existing RTX noise floor, to approach Livox Mid-360 range specs.
- IMU: ICM-40609-D white Gaussian noise plus **one fixed bias per bag**. The script states that an Allan-deviation Gauss–Markov bias is **not** applied.
- RGB: independent per-channel Gaussian noise, default sigma 2 digital numbers, clipped to 8-bit.
- Joints: 15-bit position quantization, plus Gaussian velocity noise. The velocity term is written onto `/joint_states`, but the G1 bridge **ignores `JointState.velocity`** and recomputes foot velocity from joint positions. Position quantization reaches KILVO. The explicit joint-velocity noise does not, if the intended bridge is used.
- Depth: not noised. The topic is **omitted** from the output bag.
- Ground truth, TF, clock, and other non-listed topics: copied unchanged.

No `bag_noisy_seed42` directory and no `noise_manifest.json` are in this folder. The README gives the command to create that bag. It does **not** report a KILVO run on noisy data. **Noisy execution is not verified.**

The README does claim clean-data runs (Jingshu LIO, Jingshu full KILVO, course LIO, course KILO) with horizontal RMS errors after a 2D rigid alignment. Those numbers are **not ATE and not RPE**. The CSVs, plots, and logs were stored on the original experiment machine. They are absent here.

The topic names in the Jingshu configs (`/point_cloud`, `/imu/data`, `/rgb`, `/joint_states`, plus ground truth left untouched) match the 34 GB dataset described in the request. Direct reuse still depends on point-cloud field layout, `/tf_static`, joint names, image encoding, and header timestamps. Those properties are **not verified**, because the 34 GB bag is not in this folder.

---

## 1. Folder structure and purpose

143 tracked-style files. No ROS bags, CSVs, MCAPs, or result logs. Grouped tree:

```text
kilvo_sources/
├── HOW-TO-RUN.md                  # short Jazzy run guide for Jingshu full KILVO
├── KILVO_ROS2_AUDIT.md  # this report (created by the audit)
├── KILVO/                         # the ROS 2 package "kilvo"
│   ├── package.xml                # ament_cmake, ROS 2 dependencies
│   ├── CMakeLists.txt             # colcon/ament build; vendors Sophus + vikit_common
│   ├── README.md                  # upstream ROS 1 docs + Jazzy port notes + claimed results
│   ├── dataset_info.md            # original G1 dataset calibration and end-to-end distances
│   ├── LICENSE
│   ├── src/
│   │   ├── main.cpp               # ROS 2 entry point
│   │   ├── LIVMapper.cpp          # ROS interface, sync, modes
│   │   ├── IMU_Processing.cpp
│   │   ├── preprocess.cpp         # LiDAR decoders, including sim PointCloud2 types 7 and 8
│   │   ├── voxel_map.cpp          # LIO map
│   │   ├── vio.cpp, frame.cpp, visual_point.cpp
│   │   └── kio.cpp                # leg-kinematic update and contact logic
│   ├── include/                   # matching headers, plus unused ROS 1 Livox headers
│   │   └── livox_ros_driver/CustomMsg.h, CustomPoint.h   # ROS 1 generated headers, not built
│   ├── config/
│   │   ├── jingshu_50m.yaml       # Jingshu LIO (LiDAR+IMU)
│   │   ├── jingshu_50m_livo.yaml  # Jingshu LIVO (LiDAR+IMU+RGB)
│   │   ├── jingshu_50m_kilo.yaml  # Jingshu KILO (LiDAR+IMU+legs)
│   │   ├── jingshu_50m_full.yaml  # Jingshu full KILVO
│   │   ├── course_run_01.yaml     # older course recording, LIO, lidar_type 7
│   │   ├── course_run_01_kilo.yaml
│   │   ├── mid360_d455.yaml       # original ROS 1-style config (not a Jazzy params file)
│   │   ├── mid360_mvs.yaml
│   │   ├── liko_dataset.yaml
│   │   ├── camera_d455_pinhole.yaml
│   │   └── camera_mvs_pinhole.yaml
│   ├── launch/                    # ROS 1 XML only
│   │   ├── mapping_mid360_d455i.launch
│   │   ├── mapping_mid360_mvs.launch
│   │   └── mapping_liko.launch
│   ├── scripts/
│   │   ├── add_dataset_sensor_noise.py
│   │   ├── stream_g1_leg_kinematics.py
│   │   ├── kilvo_g1_leg_kinematics.py
│   │   ├── make_sim_time_bag.py
│   │   └── plot_rt.py             # ROS 1 rospy live plotter
│   ├── patches/sophus-jazzy.patch # already applied to the bundled Sophus
│   ├── rviz_cfg/kilvo.rviz
│   ├── log/                       # plot scripts and an empty PCD placeholder; no run output
│   │   ├── plot.py, plot_d_imu.py, plot_d_foot_vel.py, plot_foot_info.py
│   │   └── PCD/.gitkeep
│   └── pics/                      # README images
├── Sophus/                        # double-only Sophus, revision intended to be a621ff, Jazzy patch applied
└── rpg_vikit/                     # FAST-LIVO2 vikit checkout
    ├── vikit_common/              # sources compiled into the kilvo target; package.xml is still catkin/ROS 1
    ├── vikit_ros/                 # ROS 1; explicitly not built
    └── vikit_py/                  # ROS 1 / Python 2 style utilities; not used by the Jazzy node
```

### What the important pieces are

| Path | Role |
| --- | --- |
| `KILVO/src/main.cpp` | Process entry. Creates rclcpp node `laserMapping` and runs `LIVMapper`. |
| `KILVO/src/LIVMapper.cpp` | Subscriptions, publishers, parameter load, LIO/VIO/KIO scheduling, auto-mode logic. |
| `KILVO/src/preprocess.cpp` | Converts `sensor_msgs/PointCloud2` into KILVO's internal cloud. Types 7 and 8 were added for this simulation. |
| `KILVO/src/kio.cpp` | Contact detection and kinematic update. Reads 6 foot positions and 6 foot velocities, not 29 joint angles. |
| `KILVO/scripts/kilvo_g1_leg_kinematics.py` | G1 29-DoF forward kinematics. Converts joint angles into the 6-slot foot `JointState`. |
| `KILVO/scripts/stream_g1_leg_kinematics.py` | Live ROS 2 bridge: `/joint_states` + `/tf_static` → `/kilvo/leg_kinematics`. |
| `KILVO/scripts/make_sim_time_bag.py` | Rebuilds one specific course-recording directory into a header-time MCAP. Not the Jingshu/34 GB bag path. |
| `KILVO/scripts/add_dataset_sensor_noise.py` | Offline noisy copy of a ROS 2 MCAP bag. |
| `KILVO/config/jingshu_50m*.yaml` | Jazzy parameter files for the simulation topics. |
| `KILVO/config/mid360_*.yaml`, `liko_dataset.yaml` | Original nested ROS 1 configs. They do not use `ros__parameters` and are not valid `ros2 run --params-file` inputs. |
| `KILVO/launch/*.launch` | Original `roslaunch` files. They call `rosparam`, `$(find kilvo)`, and ROS 1 `rviz`. |
| `rpg_vikit/vikit_common` | Camera models and math. Compiled inside `kilvo`, not as its own ROS 2 package. |
| `Sophus/` | Non-templated Sophus. `so2.cpp` already contains the Jazzy complex-number fix. |

### Main executable, packages, launch, config, dependencies

- **Executable:** `kilvo`, installed to `lib/kilvo/kilvo`. CMake target is in `KILVO/CMakeLists.txt` lines 110 and 158.
- **ROS 2 package:** one, named `kilvo` (`KILVO/package.xml`). Build type `ament_cmake`.
- **ROS 2 launch files:** none. There is no Python `launch/` file and no `ros2 launch` invocation in the Jazzy instructions.
- **How it is launched:** `ros2 run kilvo kilvo --ros-args --params-file <one of the jingshu or course yamls>`.
- **Dependencies declared in `package.xml`:** `rclcpp`, `builtin_interfaces`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, `visualization_msgs`, `pcl_conversions`, `tf2`, `tf2_geometry_msgs`, `tf2_ros`, `cv_bridge`, `image_transport`, plus exec-depends `launch`, `launch_ros`, `rviz2`.
- **System libraries in CMake:** Eigen3, PCL, OpenCV, Boost thread, optional OpenMP, optional mimalloc.
- **Vendored:** Sophus (subdirectory of `../Sophus`) and a static `vikit_common` built from selected `rpg_vikit/vikit_common/src/*.cpp` files. `img_align.cpp` is excluded because it calls `ros::package::getPath` (`CMakeLists.txt` lines 73–76).
- **Python runtime, not declared in `package.xml`:** `numpy`, `pyyaml`, `rclpy`, `rosbag2_py`, `cv_bridge` / OpenCV (`cv2`) for the bag converter. No `requirements.txt`.
- **Apt packages named in the docs:** `ros-jazzy-pcl-ros`, `ros-jazzy-pcl-conversions`, `ros-jazzy-cv-bridge`, `ros-jazzy-image-transport`, `ros-jazzy-tf2-geometry-msgs`, `ros-jazzy-rviz2`, `libpcl-dev`, `libeigen3-dev`, `libopencv-dev`, `libboost-thread-dev`.

The Python scripts are **not installed** by `colcon`. CMake installs `launch`, `config`, and `rviz_cfg` only (`CMakeLists.txt` lines 159–161). The docs invoke the scripts by absolute path.

### What kind of port this is

This is a **source-level ROS 2 port of the KILVO C++ estimator**, with simulation-specific additions. Evidence:

- `main.cpp` calls `rclcpp::init` and constructs `rclcpp::Node("laserMapping")`.
- Subscriptions use `node_->create_subscription<...>` (`LIVMapper.cpp` lines 304–314).
- `package.xml` uses `ament_cmake`, not `catkin`.
- The README’s first half is still the upstream ROS 1 Noetic / `catkin_make` / `roslaunch` manual. A later section, “ROS 2 Jazzy on Ubuntu 24.04” (`README.md` line 124), describes this checkout.
- `vikit_ros` is left as ROS 1 and is not built. The comment in `CMakeLists.txt` lines 73–74 says so.
- New code that is not in upstream KILVO: `preprocess` lidar types `XYZ_INSTANTANEOUS = 7` and `XYZ_TIMESTAMPED = 8` (`include/common_lib.h` lines 41–50), the three G1/bag Python scripts, the Jazzy parameter YAMLs, and `patches/sophus-jazzy.patch`.

It is not a ROS 1 node wrapped by `ros1_bridge`. The algorithm itself runs inside the rclcpp process.

Upstream Livox CustomMsg support is **not** part of the live ROS 2 path. `Preprocess::process()` switches on Ouster, Velodyne, L515, XT32, Pandar128, type 7, and type 8 (`preprocess.cpp` lines 65–96). There is no `avia_handler`. `lidar_type: 1` (AVIA / Livox, still set in `config/mid360_d455.yaml` line 34) hits `default` and prints `Error LiDAR Type`. The ROS 1 headers in `include/livox_ros_driver/` are not compiled into the node. The original paper dataset topic `/livox/lidar` as `livox_ros_driver/CustomMsg` cannot be consumed by this port without an external conversion to `PointCloud2`.

---

## 2. ROS 2 implementation

### Distribution

Documented target: **Ubuntu 24.04, ROS 2 Jazzy**.

- `HOW-TO-RUN.md` lines 3–4 and 17–22.
- `README.md` lines 124–156.
- Package dependencies are unversioned ROS 2 interfaces (`rclcpp`, `sensor_msgs`, …). There is no Humble/Iron/Jazzy `#if` in the code. Only Jazzy is documented. Other ROS 2 distros are **not verified**.

### How the ROS 1 code was adapted

Confirmed in this tree:

| Area | ROS 1 original | This checkout |
| --- | --- | --- |
| Build | `catkin_make` (`README.md` lines 84–91) | `colcon build --packages-select kilvo` |
| Node API | `roscpp` (implied by remaining launch files and `vikit_ros`) | `rclcpp` |
| Parameters | nested YAML + `<rosparam>` | flat dotted keys under `laserMapping.ros__parameters` |
| LiDAR subscribe | Livox `CustomMsg` for Mid-360 (`README.md` line 24, `lidar_type: 1`) | `sensor_msgs/msg/PointCloud2` only |
| Sim clouds | not in upstream configs | type 7 instantaneous XYZ; type 8 float32 xyz/intensity plus little-endian `UINT32[2]` `timestamp` |
| Camera | separate camera YAML loaded by the launch file | intrinsics are keys in the same params file; only `Pinhole` is accepted (`LIVMapper.cpp` lines 204–206) |
| TF | ROS 1 `tf` | `tf2_ros::TransformBroadcaster` (`LIVMapper.cpp` line 95) |
| Time | `ros::Time` | `rclcpp::Time`; `use_sim_time: true` in every Jazzy YAML |
| Leg input for G1 sim | upstream expects Cartesian foot `JointState` on `/g1/joint_state` | raw `/joint_states` must be converted first |
| Plotter | `plot_rt.py` launched from the XML launch file | still `import rospy` (`scripts/plot_rt.py` line 9). Not ported. |
| Vikit | separate catkin package | ROS-free `.cpp` files compiled into `kilvo` |

`main.cpp` sets `automatically_declare_parameters_from_overrides(true)`, so a Jazzy params file can declare the dotted keys without a matching `declare_parameter` for each one.

The bundled Sophus patch is already applied: `Sophus/sophus/so2.cpp` lines 31–32 assign `unit_complex_ = Complexd(1., 0.)`, matching `KILVO/patches/sophus-jazzy.patch`. `Sophus/CMakeLists.txt` line 52 is `LINK_LIBRARIES (${LIBS})`, which is the other hunk of that patch. Re-applying the patch on this tree would fail or be a no-op. The README’s `git apply` block is for a fresh Sophus checkout, not for this already-patched tree.

### Features implemented, disabled, or incomplete

Implemented in the C++ node, and selectable from YAML:

- Modes from `img_en`, `lidar_en`, `leg_en` (`LIVMapper.cpp` lines 283–287): `ONLY_LO`, `ONLY_LIO`, `LIVO`, `KILO`, `KILVO`, `ONLY_KIO`.
- IMU propagation, gravity initialization, online gyro/accel bias estimation (`imu.ba_bg_est_en: true` in the sim YAMLs).
- Voxel-map LIO.
- Direct photometric VIO.
- Kinematic update and contact state machine.
- `en_auto_mode` sensor-loss switching. The function returns immediately when the flag is false (`LIVMapper.cpp` line 614). **Every Jingshu and course YAML sets `common.en_auto_mode: false`.** Auto mode is compiled and present. It is **not enabled** in the simulation profiles, and no sim run of it is documented. **Not verified** on this dataset.
- Publishers: `/cloud_registered`, `/cloud_registered_rgb`, `/cloud_effected`, `/aft_mapped_to_init` (`nav_msgs/Odometry`), `/path`, `/rgb_img`, `/planes`, plus KIO debug topics `/pc_in_world` and `/realtime_plot/*`.

Disabled or unused in the Jingshu full profile (`config/jingshu_50m_full.yaml`):

- `vio.raycast_en: false`
- `vio.inverse_composition_en: false`
- `local_map.map_sliding_en: false`
- `pcd_save.pcd_save_en: false`
- `publish.pub_effect_point_en: false`
- `publish.pub_plane_en: false`
- `kio.ankle2sole_model: 0.0` (upstream Mid-360 YAML uses `0.085`)
- Depth and `camera_info` are never subscribed.

Incomplete relative to upstream KILVO or to a full ROS 2 product:

- No ROS 2 launch file. RViz is a separate `ros2 run rviz2` command.
- `plot_rt.py` and `log/plot_foot_info.py` still use `rospy`.
- Original `lidar_type: 1` Livox CustomMsg path is not wired up.
- Original ROS 1 YAMLs (`mid360_d455.yaml`, `mid360_mvs.yaml`, `liko_dataset.yaml`) are not loadable as Jazzy parameter files. Their keys are nested (`common:`, `preprocess:`) and there is no `laserMapping: ros__parameters:` block.
- Camera models other than Pinhole throw at startup (`LIVMapper.cpp` lines 205–206).
- `mean_gyr` is averaged during IMU init and then discarded. The comment at `IMU_Processing.cpp` lines 142–145 says the mean angular rate is stored as gyro bias. The next line sets `state_inout.bias_g = initial_bias_g`. No YAML sets `imu.initial_gyro_bias`, so the startup gyro bias is the code default **zero** (`LIVMapper.cpp` lines 157–162). Online bias estimation can still change it later because `ba_bg_est_en` is true.
- Debug text logs (`mat_pre.txt`, `mat_out.txt`, `lio_time.txt`) are written only when `common.debug_output_en: true`. All sim YAMLs set that flag false. `KILVO/log/` contains plot scripts and no `mat_*.txt`.

### Can it run on Ubuntu 24.04 and ROS 2 Jazzy?

**The source is written for that setup.** The documented build is:

```bash
cd "$KILVO_WS"
source /opt/ros/jazzy/setup.bash
colcon build --packages-select kilvo \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

(`HOW-TO-RUN.md` lines 31–36. That copy says the Sophus patch is already applied, which matches this tree.)

A successful compile of this checkout is **not verified**. There is no `build/`, `install/`, or compiler log in the folder. The README’s run claims imply that some machine built it. That machine’s workspace is not this folder.

This audit was performed on macOS. The CMake file uses `-march=native` and Linux-oriented ROS paths. The intended build host is the Ubuntu 24.04 Jazzy machine, not this Mac.

---

## 3. Sensor inputs

KILVO does not hard-code frequencies. Rates below are what the docs and noise script assume. The node will accept other rates, with the image gate noted below.

Subscriptions are created even when a sensor is disabled. The callback returns immediately when the matching `*_en` flag is 0 (`LIVMapper.cpp` lines 820, 854, 923, 964). QoS is `SensorDataQoS().keep_last(10)` (best effort, depth 10), line 306.

All Jazzy YAMLs set `use_sim_time: true`. Bag playback must publish `/clock` (`ros2 bag play --clock`).

### LiDAR

| Item | Value | Source |
| --- | --- | --- |
| Topic | `/point_cloud` | `jingshu_50m*.yaml` `common.lid_topic` |
| Type | `sensor_msgs/msg/PointCloud2` | `LIVMapper.cpp` lines 307–308 |
| Jingshu decoder | `preprocess.lidar_type: 8` (`XYZ_TIMESTAMPED`) | `jingshu_50m.yaml` line 39 |
| Course decoder | `preprocess.lidar_type: 7` (`XYZ_INSTANTANEOUS`) | `course_run_01.yaml` line 36 |
| Documented rate | 10 Hz, scan span 99.9 ms on Jingshu | `README.md` lines 342–347 |
| Blind range | 0.5 m | `preprocess.blind: 0.5` |
| Downsample | `point_filter_num: 1`, voxel `filter_size_surf: 0.2` | same YAML |
| Time offset | `time_offset.lidar_time_offset: 0.0` | same YAML |

Type 8 requirements (`preprocess.cpp` lines 138–176):

- little-endian cloud
- float32 fields `x`, `y`, `z`, `intensity`, each `count == 1`
- field `timestamp`, datatype `UINT32`, `count == 2` (packed uint64 nanoseconds, absolute time)
- no zero timestamps
- last timestamp strictly after first timestamp

The handler converts those times to milliseconds from the first point and stores them in `PointType.curvature`. It also sets `scan_start_time_offset` so the scan start can precede the cloud header stamp (`preprocess.cpp` lines 233–249, `LIVMapper.cpp` lines 831–844). Intensity and the timestamp field are the reason type 8 can deskew. The noise script preserves both.

Type 7 (`preprocess.cpp` lines 101–136) reads XYZ only, sets curvature to 0, and does not deskew. The README says the course clouds have no per-point times (`README.md` lines 217–218).

If a type-8 cloud is missing `timestamp` or `intensity`, the handler prints an error and returns an empty cloud. The mapper then logs `Received an empty point cloud` (`LIVMapper.cpp` lines 825–828).

Estimator measurement weights, which are **not** input noise injection:

- `lio.dept_err: 0.02`
- `lio.beam_err: 0.05`
- `lio.voxel_size: 0.3`

### IMU

| Item | Value | Source |
| --- | --- | --- |
| Topic | `/imu/data` | all Jazzy YAMLs |
| Type | `sensor_msgs/msg/Imu` | `LIVMapper.cpp` lines 309–310 |
| Enable | `imu.imu_en: true` | same |
| Assumed rate in the noise script | 200 Hz (`--imu-rate-hz`, default 200) | `add_dataset_sensor_noise.py` lines 178, 131–132 |
| Init length | `imu.imu_int_frame: 40` samples, not a frequency | YAML line 47 |
| Time offset | 0.0 | YAML |
| Fields KILVO reads | `angular_velocity`, `linear_acceleration` | `IMU_Processing.cpp` lines 121–132 |
| Process-noise scales | `imu.acc_cov: 0.5`, `imu.gyr_cov: 0.3` | YAML lines 48–49 |
| Bias random-walk diagonal | hardcoded `0.0001` per axis, overwriting the constructor value `0.1` | `LIVMapper.cpp` lines 270–271; constructor `IMU_Processing.cpp` lines 24–25 |
| Gravity constant inside the filter | `G_m_s2 = 9.81` | `common_lib.h` line 32 |
| Extrinsic IMU←LiDAR translation | `[-0.011, -0.02329, 0.04412]` m | `jingshu_50m.yaml` lines 19–22, identity rotation |

IMU messages that arrive before the first LiDAR cloud are dropped, except in `ONLY_KIO` (`LIVMapper.cpp` lines 855–858). A LiDAR/IMU header gap larger than 0.5 s produces `IMU and LiDAR not synced!`.

The message covariance fields are not read. Writing noise variances into `linear_acceleration_covariance` does not change the filter. The filter uses the YAML scales above.

`imu.initial_gyro_bias` exists and defaults to `[0, 0, 0]`. It is unset in every YAML.

### RGB camera

| Item | Jingshu YAMLs | Course YAMLs |
| --- | --- | --- |
| Topic | `/rgb` | `/camera/color/image_raw` |
| Type | `sensor_msgs/msg/Image` | same |
| Enabled in full KILVO | `img_en: 1` in `jingshu_50m_full.yaml` and `jingshu_50m_livo.yaml` | `img_en: 0` |
| Encoding accepted by the node | `bgr8` via `cv_bridge` | `LIVMapper.cpp` lines 955–958 |
| Resolution / intrinsics | 1280×720, fx=fy=924.1167086371247, cx=640, cy=360, distortion 0 | 640×480, fx=fy=462.058349609375, cx=320, cy=240, distortion 0 |
| Documented upstream camera rate | 10 Hz (`README.md` lines 26–32) | course RGB called unreliable (`README.md` lines 229–231) |

Image gates in `img_cbk` (`LIVMapper.cpp` lines 962–988):

- ignored when `img_en == 0`
- duplicate stamps closer than 0.001 s are dropped silently
- images before the first LiDAR stamp are dropped
- frames whose corrected stamp is less than 0.02 s after the previous accepted frame are dropped with `Image need Jumps`

A 10 Hz stream passes that 0.02 s gate. A stream faster than 50 Hz will drop frames. The actual rate of `/rgb` in the 34 GB bag is **not verified**.

`/camera_info` is not subscribed. Intrinsics come only from the params file. The Jingshu numbers are the simulation pinhole model, not the RealSense calibration in `dataset_info.md` (fx 623.87, and so on). Using the RealSense YAML on the simulation images would be the wrong calibration.

Camera-from-LiDAR extrinsic in the Jingshu YAMLs:

- `extrin_calib.Rcl` and `extrin_calib.Pcl: [0.0175, 0.0515742289175, -0.0285550452909]`

VIO weights: `vio.img_point_cov: 1000.0`, `vio.outlier_threshold: 1000.0`, patch 8, pyramid 4. These are estimator settings, not an image noise model.

### Depth camera

**Not used by KILVO.**

- No subscription to `/depth` or any depth image type in `LIVMapper.h` / `LIVMapper.cpp`.
- `HOW-TO-RUN.md` lines 9–10 and `README.md` lines 357–358 say the profile uses `/rgb` and does not consume `/depth` or `/camera_info`.
- `vio.cpp` builds an internal depth map by projecting the LiDAR cloud. That is not the `/depth` topic.
- The noise script deletes `/depth` from the output bag (`add_dataset_sensor_noise.py` line 226).

### Joint states and foot kinematics

KILVO’s leg callback does not interpret joint angles. `legobsTransfrom` (`LIVMapper.cpp` lines 897–918) reads:

- `position[0..2]` left foot XYZ
- `position[3..5]` right foot XYZ
- `velocity[0..2]` left foot velocity
- `velocity[3..5]` right foot velocity

It then applies:

```text
p_imu = extrinsic_R * (extR_urdf2Lid * p_input) + extrinsic_T
v_imu = extrinsic_R * (extR_urdf2Lid * v_input)
z is reduced by kio.ankle2sole_model before that rotation
```

Jingshu and course set `extR_urdf2Lid` to identity and `ankle2sole_model` to 0. There is no bounds check. A raw 29-DoF `/joint_states` message would be read as if the first six positions were foot coordinates in meters. That is why `leg_en` is 0 whenever `leg_topic` is `/joint_states` (`jingshu_50m.yaml` lines 8–13).

Full KILVO expects the bridge output:

| Item | Value |
| --- | --- |
| Input topic | `/joint_states` (`stream_g1_leg_kinematics.py` line 102) |
| Input type | `sensor_msgs/JointState` with G1 joint **names and positions** |
| Output topic | `/kilvo/leg_kinematics` |
| Output type | `sensor_msgs/JointState` |
| KILVO topic when legs are on | `common.leg_topic: /kilvo/leg_kinematics`, `common.leg_en: 1` (`jingshu_50m_full.yaml` lines 8–13) |
| Output names | `left_foot_x/y/z`, `right_foot_x/y/z` (`kilvo_g1_leg_kinematics.py` lines 44–47) |
| Output frame_id | `g1_lidar` (line 181) |
| Units | positions in meters, velocities in m/s, in KILVO’s pre-extrinsic LiDAR frame |

### How `/joint_states` becomes KILVO foot measurements

`kilvo_g1_leg_kinematics.py` implements Unitree’s 29-DoF G1 URDF chain (file header, lines 1–8; joint tables lines 17–41).

Required joint names (missing any one raises `ValueError`):

- waist: `waist_yaw_joint`, `waist_roll_joint`, `waist_pitch_joint`
- each leg: `hip_pitch`, `hip_roll`, `hip_yaw`, `knee`, `ankle_pitch`, `ankle_roll`

Foot reference point: center of the four ankle-roll collision spheres, `_SOLE_OFFSET = (0.035, 0, -0.03)` m in the ankle-roll frame (line 43). `ankle2sole_model` stays 0 so this offset is not applied twice (`README.md` lines 242–245).

Transform chain (`convert_joint_samples`, lines 129–185):

1. Read `/tf_static` and require `torso_link` → `imu_frame` (`torso_to_imu_from_tf`, lines 109–114).
2. Forward-kinematics from pelvis through the waist to the torso, then apply that fixed TF to get the IMU pose in the pelvis.
3. Forward-kinematics from pelvis to each ankle-roll, then add the sole offset.
4. Express both foot points in the IMU frame.
5. Invert KILVO’s `p_imu = R_ext * (R_urdf_to_lidar * p_input) + t_ext` so the published positions are in the pre-extrinsic LiDAR coordinates that `legobsTransfrom` expects.
6. Foot velocity is `numpy.gradient` of those foot positions against header timestamps (`edge_order=2`). **`JointState.velocity` from the bag is not read.**

The live bridge (`stream_g1_leg_kinematics.py`) keeps a 3-sample window and publishes the **middle** sample, so the foot topic lags the newest joint sample by one period (docstring lines 4–6; publish at line 93). It needs at least three joint messages and one `/tf_static` before the first output. Non-increasing stamps are ignored (lines 73–75).

The offline converter `make_sim_time_bag.py --with-leg-kinematics` calls the same `convert_joint_samples` and writes `/kilvo/leg_kinematics` into a new bag. That script is built for a course-recording directory (`recording/rosbag`, `camera_calibration.json`, `camera_frame_timestamps.csv`, `rgb/rgb_*_000000.png`), not for a plain MCAP folder. See lines 47–59 and 122–139.

Documented joint/foot rate for the Jingshu full run: 43,285 derived foot observations over 216.44 s, about 200 Hz (`README.md` lines 392–393). That rate is a README claim. The code does not check it.

KIO measurement weights in the Jingshu YAMLs: `kio.vel_cnt_cov: [1.0, 1.0, 1.0]`, `kio.pos_cnt_cov: 0.1`, `kio.en_adapt_cov: true`, `kio.height2terr: 0`. Contact thresholds in the Jingshu files are the generic defaults (`d_raise_thres: 10`, `d_conta_thres: 10`, `scale_k_sw2st: 13.0`). The course KILO file uses a different, recording-specific set (`course_run_01_kilo.yaml` lines 92–104): raise threshold 2, contact threshold 1000, scale 0.5.

---

## 4. Sensor noise

### Where noise lives

One implementation adds noise to sensor messages: `KILVO/scripts/add_dataset_sensor_noise.py`.

Search coverage: every Python, C++, YAML, launch, and Markdown file was searched for `noise`, `bias`, `sigma`, `random`, `seed`, `gaussian`, `markov`, `allan`, and `bag_noisy_seed42`.

Other hits are **not** input noise models:

| Location | What it actually is |
| --- | --- |
| `imu.acc_cov`, `imu.gyr_cov`, `set_*_bias_cov(0.0001)` | EKF process noise inside KILVO |
| `lio.dept_err`, `lio.beam_err`, `vio.img_point_cov`, `kio.*_cov` | estimator measurement weights |
| `voxel_map.cpp` `sigma_num`, `sigma_l` | plane-association gating |
| `state.bias_g`, `state.bias_a` | states the filter estimates |
| `imu.initial_gyro_bias` | optional startup gyro bias, default 0, unset in YAML |
| Sophus `sigma` | Sim(3) scale coordinate, unrelated |
| `rpg_vikit` robust-cost `INITIAL_SIGMA` | visual residual scale, unrelated |

No C++ or YAML file adds Gaussian, Gauss–Markov, or quantization noise to incoming measurements. KILVO consumes whatever is already in the bag.

### Has a noisy dataset been generated here?

**No.** This folder has no `noise_manifest.json`, no `bag_noisy_seed42`, and no MCAP. The README (`README.md` lines 402–423) documents the command and the model. It does not say the command finished, and it reports no KILVO metrics on a noisy bag.

### Has KILVO been executed on noisy data?

**Not verified. No supporting log or result file exists in this folder, and the README does not claim that run.**

### Is noise applied before SLAM?

**Yes, if the script is used as written.** It rewrites sensor messages into a new bag. SLAM is then pointed at that bag. The original bag is not opened for writing (`add_dataset_sensor_noise.py` lines 1–6, 185–191). The output path must not already exist.

Playback of the noisy bag, the leg bridge, and `ros2 run kilvo` are separate later steps. Those steps are not automated.

### Confirmed model, by sensor

Random source: `numpy.random.default_rng(seed)` with default `--seed 42` (lines 177, 196). One stream is used for the whole bag, in storage order. The IMU bias is drawn once, before messages are read (lines 211–216). Re-running with the same seed, the same bag order, and the same arguments reproduces the same bias and the same sample noise.

`G` in the script is `9.80665` (line 23). KILVO’s internal gravity constant is `9.81`. Those are different constants in different programs.

#### LiDAR — confirmed, applied to `/point_cloud` XYZ

Model: independent radial Gaussian perturbation. Intensity, ring/channel, reflectivity, and per-point timestamps are not modified (`lidar_noise`, lines 53–100; manifest text lines 280–291).

The script assumes the input cloud **already** contains RTX “Example_Rotary” range noise, and adds only the extra sigma needed to reach a Mid-360 target:

```text
target_sigma(r) = 0.030 m at range <= 0.2 m
                 = linear interpolation from 0.030 m at 0.2 m to 0.020 m at 10 m
                 = 0.020 m at range >= 10 m

base_variance   = (0.020 m)^2 + (0.004 m)^2 / 12
                = 0.000401333333 m^2
                ≈ (0.0200333 m)^2

extra_sigma(r)  = sqrt(max(target_sigma(r)^2 - base_variance, 0))
xyz            *= (range + N(0, extra_sigma)) / range
```

Constants (`add_dataset_sensor_noise.py` lines 37–44):

| Constant | Value | Unit |
| --- | --- | --- |
| `RTX_RANGE_SIGMA_M` | 0.020 | m, assumed already present, 1-sigma |
| `RTX_RANGE_RESOLUTION_M` | 0.004 | m, treated as a uniform quantization bin |
| `LIVOX_RANGE_SIGMA_NEAR_M` | 0.030 | m, 1-sigma at 0.2 m |
| `LIVOX_RANGE_SIGMA_FAR_M` | 0.020 | m, 1-sigma at 10 m and beyond |

Evaluated extra noise:

- At 0.2 m and closer, `extra_sigma ≈ 0.02233` m.
- At about **9.97 m and beyond**, `target_sigma^2` is at or below `base_variance`, so **extra range noise is zero**. The far Mid-360 spec (0.020 m) is already met by the assumed RTX floor.
- Points with non-finite range or range `<= 1e-6` m are left unchanged.

This is Gaussian white range noise, one draw per valid point, uncorrelated across points and scans. It is not an angle-noise model and not a beam-divergence model. The RTX floor is an **assumption** about the simulator USD, written in the script comments (lines 37–39). It is not measured from the bag by this script.

#### IMU — confirmed, applied to `/imu/data` gyro and accelerometer

Model name in the manifest string: “ICM-40609-D white noise plus one fixed per-recording bias” (lines 293–305).

White noise, per sample, independent on x/y/z (`perturb_imu`, lines 129–140):

```text
bandwidth_hz = imu_rate_hz / 2          # default 100 Hz at the default 200 Hz rate
accel_sigma  = (100e-6 * 9.80665) * sqrt(bandwidth_hz)
gyro_sigma   = radians(0.0045) * sqrt(bandwidth_hz)
```

At the default 200 Hz:

| Quantity | Value | Unit |
| --- | --- | --- |
| Accel noise density | `100e-6 * 9.80665 = 9.80665e-4` | m/s²/√Hz |
| Gyro noise density | `radians(0.0045) = 7.85398e-5` | rad/s/√Hz |
| Accel sample sigma | `0.00980665` | m/s² |
| Gyro sample sigma | `7.85398e-4` | rad/s |

Fixed bias, sampled once per bag, then added to every sample (lines 31–35, 211–216):

```text
accel_bias_sigma = (40e-3 * 9.80665) / 3 = 0.130755 m/s² per axis
gyro_bias_sigma  = radians(1.0) / 3      = 0.00581776 rad/s per axis
```

The `/3` is an explicit “limit ≈ 3 sigma” proxy. The datasheet initial-offset limits used are `40e-3 g` and `1 deg/s`.

**Gauss–Markov / Allan bias: not implemented.** Lines 31–33 and the manifest field `allan_gauss_markov` (lines 304–305) say the ICM-40609-D datasheet does not publish `sigma_min` or `T_min`, so the script uses a constant offset and records that this is not an Allan instability model. `README.md` lines 421–423 repeat that.

Also done to each IMU message:

- Diagonal of `linear_acceleration_covariance` and `angular_velocity_covariance` set to `sigma^2` (lines 144–152). KILVO does not read these fields.
- `orientation_covariance[0] = -1` (lines 153–156), the ROS convention for “orientation unknown.” The orientation quaternion itself is not noised. The comment says Isaac Sim had been putting ground-truth orientation in that message.

The white-noise bandwidth uses the CLI rate, not the measured inter-sample time. If the bag is not 200 Hz, the sigma is wrong unless `--imu-rate-hz` is changed. The actual IMU rate of the 34 GB bag is **not verified**.

#### RGB — confirmed, applied to `/rgb`

`rgb_noise` (lines 103–126): independent Gaussian on every channel, then round and clip to `[0, 255]`.

| Item | Value |
| --- | --- |
| Default sigma | 2.0 DN (`--rgb-sigma-dn`) |
| Encodings accepted | `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8` |
| Selection basis | comment and manifest: “assumption: noise specification gives no numeric pixel sigma” (lines 311) |

This is not a photon-transfer, PRNU, or exposure-time model. Any other encoding (`rgb16`, compressed image, `yuv422`) makes the script raise `ValueError`.

#### Joints — confirmed in the bag, only partly visible to KILVO

`perturb_joints` (lines 159–170):

```text
quantum = 2 * pi / 2^15 = 1.91748e-4 rad          # 15-bit encoder over one revolution
position_sigma (uniform quantization) = quantum / sqrt(12) = 5.53514e-5 rad

position := round(position / quantum) * quantum     # deterministic quantization, not additive Gaussian

velocity_sigma = sqrt(2) * position_sigma / dt
velocity += N(0, velocity_sigma)
```

`dt` is the measured header interval. The first sample, or a non-increasing stamp, uses `1 / imu_rate_hz` (lines 252–258). At a steady 200 Hz (`dt = 0.005 s`), `velocity_sigma ≈ 0.01566 rad/s`. The manifest records the min and max sigma actually used.

**What reaches KILVO:**

- Quantized **positions** are what the FK bridge reads (`kilvo_g1_leg_kinematics.py` line 154, `dict(zip(msg.name, msg.position))`). Quantization therefore moves the foot points, and the bridge’s `np.gradient` then turns that position error into foot-velocity error.
- The Gaussian noise written to `JointState.velocity` is **not read** by `convert_joint_samples` or by `stream_g1_leg_kinematics.py`. KILVO’s velocity slots are the gradient of the converted foot positions.
- Joint effort is not modified.

So: position quantization is on the KILVO input path. The script’s joint-velocity Gaussian is in the noisy bag and is unused by the shipped leg pipeline.

#### Depth — not noised; topic dropped

`omitted_topics = {"/depth"}` (line 226). Those messages are not copied. The manifest key says this is to reduce output size (line 322). There is no depth noise model.

#### Ground truth and other topics

Topics other than `/point_cloud`, `/rgb`, `/imu/data`, `/joint_states`, and `/depth` are serialized through unchanged (lines 244–262, manifest line 321). That includes TF, `/clock` if present, camera info, and every ground-truth topic. The script does not know their names. It preserves them because they are not in the noise set.

The script **requires** all four noised topics to exist (line 195). A bag without `/rgb` or `/joint_states` will not start, even for an LIO-only experiment.

#### Topics the script noised, in order

| Topic | Operation |
| --- | --- |
| `/point_cloud` | radial Gaussian XYZ |
| `/rgb` | per-channel Gaussian, clip to uint8 |
| `/imu/data` | fixed bias + white noise on accel and gyro |
| `/joint_states` | 15-bit position quantization + Gaussian velocity |

### Comments versus code

The Gauss–Markov discussion is a comment plus a manifest string explaining a model that was **not coded**. There is no function that integrates a Markov bias, no `T_min`, and no time-correlated IMU state in the script.

`bag_noisy_seed42` appears only as the example output path in `README.md` line 410. It is not a directory in this checkout.

---

## 5. Execution and existing results

### How KILVO is launched

Jingshu full run, from `HOW-TO-RUN.md` lines 44–79 and `README.md` lines 362–390. Three terminals, after `source /opt/ros/jazzy/setup.bash` and `source <workspace>/install/setup.bash`:

1. Leg bridge:

```bash
python3 KILVO/scripts/stream_g1_leg_kinematics.py \
  --config KILVO/config/jingshu_50m.yaml
```

The bridge reads extrinsics from `jingshu_50m.yaml`. The full-sensor YAML has the same extrinsics. The bridge default topics are `/joint_states` and `/kilvo/leg_kinematics`.

2. Estimator:

```bash
ros2 run kilvo kilvo --ros-args --params-file \
  KILVO/config/jingshu_50m_full.yaml
```

3. Bag, half speed, simulation clock:

```bash
ros2 bag play <bag_directory> \
  --clock --rate 0.5 --read-ahead-queue-size 10000 \
  --topics /tf_static /imu/data /joint_states /point_cloud /rgb
```

LIO-only omits the bridge and uses `jingshu_50m.yaml`, with topics `/tf_static /imu/data /point_cloud` plus `/ground_truth/g1_lidar` if a comparison recorder is listening. KILVO itself does not subscribe to ground truth.

Outputs to record: `/aft_mapped_to_init`, `/path`, `/cloud_registered`. Optional RViz: `ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix kilvo)/share/kilvo/rviz_cfg/kilvo.rviz"`.

There is no evaluation node in this repository. No `evo`, ATE, or RPE script is present. The README’s error numbers were computed outside this tree.

### Datasets the README says were processed

| Profile | Bag the README names | Sensors enabled | Result directory the README names | In this folder? |
| --- | --- | --- | --- | --- |
| Course LIO | `course_run_01_kilvo_lio` after `make_sim_time_bag.py` | LiDAR+IMU, type 7 | not given as a folder of plots; numbers are in the README | No |
| Course KILO, contact-tuned | `course_run_01_kilvo_kilo` | LiDAR+IMU+derived feet | `.../course_run_01_kilvo_kilo_validation/contact_tuned_full/` | No |
| Jingshu LIO | `02_Full_50m_Dataset/bag` (`bag_0.mcap`) | LiDAR+IMU, type 8 | `.../kilvo_validation_full/` (`trajectory.png`, `trajectory.csv`, `summary.txt`) | No |
| Jingshu full KILVO | same bag, live FK bridge | LiDAR+IMU+RGB+feet | `.../kilvo_validation_full_sensors/` | No |
| Jingshu noisy | `bag_noisy_seed42` | command only | none | No |

`KILVO/log/` has plotting scripts and `PCD/.gitkeep`. It has no trajectory, no PCD, and no debug text dumps.

### Numbers written in the README

These are **claims**. Treat them as unverified until the CSVs and logs are produced or shared. None of them is labeled ATE or RPE. The alignment described is a **fixed 2D rotation and translation, no scale**. Vertical error and full SE(3) ATE are not reported. Tracking coverage as a percentage is not reported. The pose counts are the closest proxy, and only if the runs really finished the full bag.

**Course LIO** (`README.md` lines 217–227), reference `/odom`, which the README says is not independent ground truth:

- 901 odometry messages, clean exit, full 1× replay.
- Horizontal RMS 3.85 m, 95th percentile 8.98 m, max 9.60 m.
- Path length 49.85 m versus 49.80 m.
- Net displacement 14.88 m versus 0.21 m. Loop not closed.
- An earlier run had much lower error. The README says the full course trajectory is not repeatable.

**Course KILO after contact retuning** (`README.md` lines 279–307):

- Converted bag contains 21,040 foot messages.
- Untuned failure mode: both feet stayed in contact; foot score peaked near 0.22 while lift-off required 10; a 50-message gate at 200 Hz is 0.25 s, and the IMU contact branch kept resetting it.
- Tuned full 0.5× replay, 105.23 s, 21,835 odometry messages.
- Horizontal RMS 0.103 m, 95th 0.170 m, max 0.456 m.
- Path length at 1 Hz: 49.99 m versus 49.42 m. Raw 200 Hz path length 80.03 m, attributed to high-rate jitter.
- Endpoint error after alignment 0.335 m.
- Contact duty: left 55%, right 58%. Median stance 0.25 s, median swing 0.195 s.

**Jingshu LIO** (`README.md` lines 342–350), reference `/ground_truth/g1_lidar`:

- 216.44 s bag, 0.5×, 2,159 odometry messages.
- Horizontal RMS 0.253 m, 95th 0.367 m, max 0.427 m.
- Path length 52.54 m versus 53.27 m.
- Per-point timestamp span 99.9 ms. Recorder reported no transport drops.

**Jingshu full KILVO** (`README.md` lines 392–400):

- Same 216.44 s, all four modalities.
- 41,999 poses and 43,285 foot observations.
- Horizontal RMS 0.112 m, 95th 0.248 m, max 0.418 m.
- At 10 Hz, path length 59.05 m versus 53.26 m. The README says the track is close and has extra path variation.
- Repeated `dt = 0` warnings. No transport drops reported by the recorder.

**Noisy Jingshu:** no metrics.

### Clean or noisy?

Every numeric result above is for the **unmodified** bag. The noise section of the README starts after those results and only shows how to create a copy. It contains no error table.

### Errors and warnings that are real in the source, versus ones only mentioned in the README

In source, these can fire:

| Message | Where | When |
| --- | --- | --- |
| `Error LiDAR Type: %d` | `preprocess.cpp` line 95 | `lidar_type` not in {2,3,4,5,6,7,8}. Type 1 does this. |
| `XYZ_TIMESTAMPED expects ...` | `preprocess.cpp` lines 161–173 | type 8 cloud lacks the expected fields |
| `Received an empty point cloud` | `LIVMapper.cpp` line 827 | decoder returned no points |
| `IMU and LiDAR not synced!` | `LIVMapper.cpp` line 866 | header gap > 0.5 s |
| `imu loop back` / `lidar loop back` / `leg loop back` / `image loop back` | callbacks | decreasing header time |
| `Image need Jumps` | `LIVMapper.cpp` line 984 | image period < 0.02 s |
| `dt = %lf` | `IMU_Processing.cpp` line 463 | LIO propagation `dt == 0` or `dt <= -0.01` |
| `maybe error for Recovery IMUpose` | `IMU_Processing.cpp` line 433 | recovery pose offset < 0, then forced to 0 |
| `Bias Estimation Disabled !!!!!` | `IMU_Processing.cpp` line 67 | only if `ba_bg_est_en` is false. Sim YAMLs leave it true. |
| `Only the vikit Pinhole camera model is supported` | `LIVMapper.cpp` line 206 | `cam_model` other than `Pinhole` |

The README’s “repeated `dt = 0` warnings” on the full Jingshu run match the format string at `IMU_Processing.cpp` line 463. The count, the printed values, and whether they changed the trajectory are **not verified**. No log file is in this folder.

`KILVO/log/plot.py` expects `mat_pre.txt` and `mat_out.txt` beside it. Those files are absent, which is consistent with `debug_output_en: false`.

---

## 6. Reusing this work on the 34 GB MCAP

The dataset you described publishes `/point_cloud`, `/imu/data`, `/rgb`, `/depth`, `/joint_states`, and ground-truth topics. Those names are exactly what the Jingshu profile and the noise script expect, except that KILVO never reads `/depth` or the ground-truth topics.

**Direct use is plausible and not yet verified.** The bag is not in this folder, so the following still have to be checked on the Ubuntu machine with `ros2 bag info` and one decoded message of each type:

1. Storage is MCAP and the directory contains `metadata.yaml`. Both scripts open `storage_id="mcap"`.
2. For `lidar_type: 8`, each cloud is little-endian and has float32 `x,y,z,intensity` plus `timestamp` as `UINT32` count 2. If the cloud is XYZ only, use `course_run_01.yaml`’s type 7 instead. Type 7 will not deskew. Deskew is a large accuracy term on a 10 Hz rotating scan (the README’s Jingshu span is 99.9 ms).
3. `/tf_static` contains `torso_link` → `imu_frame`. Without it the leg bridge refuses to publish (`kilvo_g1_leg_kinematics.py` lines 94 and 112–114).
4. `/joint_states` names include the 15 waist and leg joints listed in section 3. Extra arm joints are fine. Missing leg joints abort the conversion.
5. `/rgb` is `bgr8` or another encoding `cv_bridge` can convert to `bgr8`, and the resolution matches 1280×720 if the Jingshu intrinsics are correct. A 640×480 image with the 1280×720 intrinsics will run and be wrong.
6. Header stamps are the simulation clock. `use_sim_time: true` requires `ros2 bag play --clock`. The course recording needed `make_sim_time_bag.py` because storage time and header time disagreed (`README.md` lines 165–170). The README says the Jingshu `bag_0.mcap` does **not** need that conversion (lines 320–321). Which of those two your 34 GB file is, is **not verified**. Do not run `make_sim_time_bag.py` on a plain MCAP directory. It looks for `<recording>/rosbag`, `camera_calibration.json`, and a PNG sidecar tree.
7. Play the ground-truth topic into a recorder if you want it alongside the estimate. KILVO will not align itself to it.

If those checks match the Jingshu bag, the modifications required to **try** the existing full pipeline are configuration choices, not code edits:

- Params file: `KILVO/config/jingshu_50m_full.yaml` for LiDAR+IMU+RGB+legs, or `jingshu_50m.yaml` for LIO only.
- Run `stream_g1_leg_kinematics.py` whenever `leg_en: 1`.
- Play `/tf_static /imu/data /joint_states /point_cloud /rgb`.
- Leave `/depth` and the ground-truth topics out of KILVO’s subscriptions. Include ground truth in a separate `ros2 bag record` if you are scoring the run.

If the point layout, image size, or extrinsics differ, change the YAML. Do not point `leg_topic` at raw `/joint_states` while `leg_en` is 1.

### Running KILVO on a noisy copy without touching the original

The script already refuses to write the input and refuses to overwrite an existing output (`add_dataset_sensor_noise.py` lines 185–191).

```bash
source /opt/ros/jazzy/setup.bash
python3 KILVO/scripts/add_dataset_sensor_noise.py \
  /path/to/original_bag_directory \
  /path/to/bag_noisy_seed42 \
  --seed 42 --imu-rate-hz 200 --rgb-sigma-dn 2
```

Then repeat the same three-terminal launch, with `ros2 bag play` pointed at `bag_noisy_seed42`. Keep recording ground truth from that bag: the script copies ground-truth topics byte-for-byte. Keep the original directory mounted read-only if you want a stronger guarantee than the script’s own “never open for write” behavior.

Consequences to plan for before generating a 30-plus GB copy:

- `/depth` will be **missing** in the noisy bag. KILVO does not need it. ORB-SLAM3 in RGB-D mode does. For a shared noisy dataset, the omission set has to be changed so `/depth` is copied unchanged, or depth has to be merged back from the original. That change is not in the current script. This audit did not modify the script.
- The noisy bag still contains raw `/joint_states`, not `/kilvo/leg_kinematics`. The bridge must run at playback time. It will see quantized positions and will ignore the noised joint velocities.
- `/rgb` must be one of the five uncompressed encodings listed above, or the script stops.
- Output size is on the order of the input minus depth. The README calls the Jingshu source “the original 35 GB bag” (line 404). Your file is 34 GB. Free space for a second copy is required. The script writes `<output>.partial` and renames it only after success.
- After a successful run, read `<output>/noise_manifest.json` for the seed, the sampled IMU bias, and the message counts. That file is the evidence that this seed was actually applied. It does not exist yet.
- KILVO’s YAML noise weights (`acc_cov`, `gyr_cov`, `dept_err`, `img_point_cov`) stay as they are. They are filter settings. Matching them to the injected sigmas is a separate experiment and is not done in the shipped configs.

---

## 7. What remains unfinished

### Completed in this folder (code present and consistent)

- ROS 2 Jazzy package `kilvo` with an rclcpp node, parameter files, and a documented `ros2 run` command.
- PointCloud2 input, including a timestamped Mid-360-style decoder (type 8) and an XYZ-only decoder (type 7).
- G1 29-DoF forward kinematics and a live `/joint_states` → `/kilvo/leg_kinematics` bridge.
- Jingshu profiles for LIO, LIVO, KILO, and full KILVO, with simulation extrinsics and pinhole intrinsics.
- Course profiles, including a contact-threshold retune for one recording.
- An offline, seeded, non-destructive noise copier with an explicit manifest.
- Sophus Jazzy patch already applied to the vendored tree.
- `vikit_common` built without ROS 1.

### Partial

- ROS 2 port of the **original** KILVO dataset path. Livox `CustomMsg` and `lidar_type: 1` are not connected. The ROS 1 launch files and ROS 1 YAMLs remain.
- Live plotting. `plot_rt.py` is still rospy.
- Multimodal auto switch. Implemented, forced off in every sim YAML, no sim result documented.
- Startup gyro-bias comment versus code. Mean gyro is computed and not stored. Stored bias is the unset parameter, i.e. zero, until the EKF updates it.
- Joint noise. Position quantization is on the FK path. The velocity Gaussian is not.
- Depth. Dropped by the noise script, unused by KILVO.
- IMU covariance written by the noise script. Not read by KILVO.
- Camera support. Pinhole only. Course RGB is documented as unstable and left disabled. Jingshu RGB is enabled only in the LIVO and full YAMLs.
- Evaluation. No ATE/RPE tool, no committed trajectory, no committed summary.
- Python tools. Not installed by `ament`. No package tests.

### Not verified

- That this tree compiles on Jazzy.
- That any of the README runs were produced by this exact tree.
- The files `trajectory.csv`, `trajectory.png`, `summary.txt`, contact plots, and rosbag-record logs.
- Horizontal RMS, path length, pose counts, contact duty cycle, and “no transport drops.”
- That `dt = 0` warnings were numerous, harmless, or specific to the full-sensor run.
- That `add_dataset_sensor_noise.py` has ever been executed.
- That KILVO has been run on noisy measurements.
- The 34 GB bag’s point fields, TF frames, image encoding, image size, joint names, IMU rate, and whether header time already matches storage time.
- Repeatability. The README itself says the course LIO result was not repeatable.
- Standard ATE, RPE, and tracking-coverage percentage. They are absent, not merely unstated under another name.

### What the final project still needs

1. On the Ubuntu 24.04 Jazzy machine, build this package and confirm `ros2 run kilvo kilvo` starts.
2. Inspect one LiDAR, IMU, image, joint, TF, and ground-truth message from the 34 GB bag. Decide type 7 versus type 8 before a full replay.
3. Run a short `--playback-duration` LIO pass, then a full clean LIO pass, and record `/aft_mapped_to_init` plus ground truth.
4. Run the leg bridge and a full KILVO pass the same way.
5. Generate `bag_noisy_seed42` as a new directory. Confirm `noise_manifest.json`. If ORB-SLAM3 needs `/depth`, copy depth through before relying on that bag for every algorithm.
6. Replay KILVO on the noisy bag with the same config, the same bridge, and the same ground-truth topics.
7. Score clean and noisy trajectories with the same metric you will use for FAST-LIO2 and ORB-SLAM3. The README’s 2D RMS is not that metric unless the team adopts it on purpose. `evo` ATE/RPE is not in this folder.
8. Keep filter covariances (`acc_cov`, `dept_err`, and so on) distinct from injected sensor noise when you write the report. They are different knobs.
9. Save the new logs and CSVs with the project. This shared folder does not contain them.

### Do you still need ROS 1?

**No, for the simulation comparison on this port.**

The Jazzy node, the G1 bridge, the noise script, and the Jingshu parameter files use ROS 2 only. Installing Noetic is extra work and is not on the path in `HOW-TO-RUN.md`.

ROS 1 would matter only for a different experiment:

- `roslaunch` of `KILVO/launch/*.launch`
- the original KILVO rosbag with `/livox/lidar` as `livox_ros_driver/CustomMsg`
- `scripts/plot_rt.py` and `log/plot_foot_info.py`

None of those is required to run KILVO on `/point_cloud` + `/imu/data` + `/rgb` + `/joint_states`.

---

## 8. Evidence index

| Finding | Evidence | Status |
| --- | --- | --- |
| Jazzy is the documented target | `HOW-TO-RUN.md` lines 3–4, 17–36; `README.md` lines 124–156 | Confirmed as documentation. Build not verified. |
| Single ROS 2 package and executable | `KILVO/package.xml`; `KILVO/src/main.cpp`; `CMakeLists.txt` lines 110, 158 | Confirmed in source. |
| Launch files are ROS 1 | `KILVO/launch/mapping_mid360_d455i.launch` lines 1–16 (`<rosparam>`, `pkg="rviz"`) | Confirmed. Not the Jazzy entry point. |
| LiDAR topic and type 8 layout | `config/jingshu_50m.yaml` lines 5–6, 38–39; `preprocess.cpp` lines 138–176 | Confirmed in source. Bag layout not verified. |
| IMU topic and fields used | `LIVMapper.cpp` lines 309–310, 852–860; `IMU_Processing.cpp` lines 121–132 | Confirmed. |
| RGB topic, bgr8, 1280×720 Jingshu intrinsics | `jingshu_50m_full.yaml` lines 7, 12, 66–78; `LIVMapper.cpp` lines 955–958 | Confirmed in config. Image messages not verified. |
| Depth unused | no `/depth` subscription; `HOW-TO-RUN.md` lines 9–10 | Confirmed. |
| Foot conversion chain | `kilvo_g1_leg_kinematics.py` lines 43–47, 109–185; `LIVMapper.cpp` lines 897–918 | Confirmed in source. |
| Bridge ignores joint velocity | `convert_joint_samples` uses `msg.position` and `np.gradient` only (lines 154, 162) | Confirmed. |
| Noise script models and constants | `add_dataset_sensor_noise.py` lines 23–44, 53–170, 271–322 | Confirmed as code. Execution not verified. |
| Gauss–Markov not coded | same file lines 31–33 and 305 | Confirmed. |
| No noisy artifact in the folder | no `noise_manifest.json`, no MCAP, no `bag_noisy_seed42` | Confirmed by file listing. |
| Clean-run metrics | `README.md` lines 217–227, 279–307, 342–350, 392–400 | README claims only. Artifacts absent. |
| ATE / RPE | no matches in project scripts or result files | Not computed here. |
| `dt = 0` warning site | `IMU_Processing.cpp` line 463; mentioned `README.md` line 398 | Code path confirmed. Log count not verified. |
| ROS 1 not required for the PointCloud2 pipeline | Jazzy run sections versus ROS 1 launch files | Confirmed from the run instructions. |

---

## The five most important conclusions

1. This is a real ROS 2 Jazzy port of the KILVO estimator, launched with `ros2 run` and a params file. The `launch/*.launch` files are leftover ROS 1. ROS 1 is not required for the Unitree simulation pipeline.
2. A seeded offline noise model exists and is specific: Mid-360 residual range noise, ICM-40609 white noise plus one fixed bias, 2 DN RGB noise, and 15-bit joint quantization. Gauss–Markov bias is documented as not implemented. No noisy bag and no noisy KILVO result are in this folder.
3. The leg bridge will pass quantized joint positions into KILVO and will drop the script’s joint-velocity noise, because foot velocity is recomputed by differentiating positions.
4. The README’s error numbers are 2D-aligned horizontal RMS on clean data, not ATE or RPE, and the CSVs and logs are not in the shared folder. Do not treat them as verified results of this checkout.
5. The 34 GB bag’s topic names match the Jingshu profile. It can be the input if, and only if, the point timestamps, `torso_link`→`imu_frame`, G1 joint names, RGB encoding, and simulation clock match what the type-8 config and the bridge require. That match is not verified from this folder.

## Exact confirmed noise models and parameters

All of the following are in `KILVO/scripts/add_dataset_sensor_noise.py`. They are applied only when that script is run. Default seed is 42.

**LiDAR, radial Gaussian, meters.**

- Assumed existing RTX sigma: 0.020 m.
- Assumed existing range quantization: 0.004 m uniform, variance `0.004²/12`.
- Target 1-sigma: 0.030 m at ≤ 0.2 m, linear in range to 0.020 m at 10 m, then 0.020 m.
- Added sigma: quadrature residual only. About 0.02233 m near 0.2 m. Zero from about 9.97 m outward.
- Intensity and point timestamps preserved.

**IMU, white Gaussian plus one fixed bias. Not Gauss–Markov.**

- Accel density: `9.80665e-4` m/s²/√Hz. At 200 Hz, sample sigma `0.00980665` m/s².
- Gyro density: `7.85398e-5` rad/s/√Hz (`0.0045 deg/s/√Hz`). At 200 Hz, sample sigma `7.85398e-4` rad/s.
- Fixed accel bias, per axis, once per bag: Normal(0, `0.130755` m/s²), from `(0.040 g) / 3`.
- Fixed gyro bias, per axis, once per bag: Normal(0, `0.00581776` rad/s), from `(1 deg/s) / 3`.
- Orientation quaternion not noised. `orientation_covariance[0]` set to -1.
- Message covariances are filled and then ignored by KILVO.

**RGB.** Independent Gaussian, sigma 2 DN per channel, round, clip to 0–255. The value 2 is an assumption stated in the script.

**Joints.** Position quantized to `2π/32768` rad (`1.91748e-4` rad). Equivalent uniform sigma `5.53514e-5` rad. Velocity noise sigma `√2 * 5.53514e-5 / dt` rad/s, about `0.01566` rad/s at 200 Hz. Only the position quantization affects KILVO through the shipped bridge.

**Depth.** No model. Topic removed.

**Ground truth.** Unmodified.

**Inside KILVO, not input noise:** `imu.acc_cov = 0.5`, `imu.gyr_cov = 0.3`, bias-walk covariance `0.0001`, `lio.dept_err = 0.02`, `lio.beam_err = 0.05`, `vio.img_point_cov = 1000`, `kio.pos_cnt_cov = 0.1`, `kio.vel_cnt_cov = [1, 1, 1]`.

## Next recommended technical steps

1. On Ubuntu 24.04, source Jazzy and `colcon build --packages-select kilvo`. Confirm the node starts with `jingshu_50m.yaml`.
2. Inspect the 34 GB bag: fields of one `/point_cloud`, encoding and size of one `/rgb`, joint names, `torso_link`→`imu_frame` in `/tf_static`, IMU header period, and ground-truth topic type. Choose lidar type 8 only if the `UINT32[2]` timestamp field is present.
3. Record a short clean LIO run, then a short full KILVO run with the leg bridge, using `--playback-duration` before spending hours at 0.5× on 34 GB.
4. Create the noisy bag in a new directory with seed 42. Read `noise_manifest.json` and archive it. If the comparison needs `/depth`, copy that topic unchanged into the noisy bag before ORB-SLAM3 uses it.
5. Run the same KILVO command on the noisy bag. Score clean and noisy outputs with one shared trajectory metric, and keep the original bag and its ground truth unchanged.

## Questions that must be answered by Samson

1. Were the README numbers produced from this source tree, and can you share `kilvo_validation_full/`, `kilvo_validation_full_sensors/`, and `course_run_01_kilvo_kilo_validation/contact_tuned_full/` (`trajectory.csv`, `summary.txt`, plots, and the rosbag-record log)?
2. Did `add_dataset_sensor_noise.py` finish on the 35 GB bag, and was KILVO ever run on `bag_noisy_seed42`? If yes, where are the manifest and the trajectory?
3. Is our 34 GB MCAP the same file as `02_Full_50m_Dataset/bag/bag_0.mcap`, or a different export that might lack per-point timestamps or `torso_link`→`imu_frame`?
4. What is the `/rgb` encoding, resolution, and rate, and what is the measured `/imu/data` rate? The noise script assumes 200 Hz IMU and an uncompressed 8-bit image.
5. Was the joint-velocity Gaussian intended to reach KILVO? The bridge replaces foot velocity with a position gradient, so that term currently stops at `/joint_states`.
6. For the full Jingshu run, how many `dt = 0` warnings occurred, and did that run use the default contact thresholds in `jingshu_50m_full.yaml` (raise 10, contact 10)?
7. Is `/ground_truth/g1_lidar` the LiDAR pose in the same frame the 2D alignment used, and was any 3D ATE or RPE computed off to the side of this repository?
8. Did `en_auto_mode` get a sim test, or should the project report it as unused?
