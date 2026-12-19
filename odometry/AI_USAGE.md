# AI usage disclosure

This odometry contribution was prepared with AI assistance.

- Cursor / Grok was used to inspect the experiment archives, organize the ROS 2 KILVO sources and evaluation scripts, replace hardcoded personal paths with environment variables, and draft the setup notes in this folder.
- Earlier KILVO ROS 2 porting notes in `kilvo_sources/KILVO_ROS2_AUDIT.md` were produced as a read-only AI-assisted audit of the Jazzy source tree.
- Algorithm behavior, noise models, timestamp reordering, leg-kinematics conversion, modality flags, and ATE/RPE formulas were kept from the original experiment scripts and KILVO sources.

The reported 140-second clean-data 3D ATE values were recomputed from the archived result bags and LiDAR ground-truth poses:

| Configuration | 3D ATE RMSE |
|---|---:|
| LiDAR + IMU | 0.1698 m |
| LiDAR + IMU + RGB | 0.2319 m |
| LiDAR + IMU + legs | 0.5149 m |
