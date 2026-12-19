# ORB-SLAM3 noisy RGB-D scripts

These scripts replay the G1 50 m RGB-D streams with injected noise, record ORB-SLAM3 `/slam_status`, and compare clean versus noisy map-wise ATE.

ORB-SLAM3 itself is not vendored here. Use the team's existing ORB-SLAM3 install and the `orb_slam3_msgs` interface expected by the recorder.

## Paths

```bash
export G1_BAG=/path/to/full_50m/bag
export G1_RESULTS_DIR=/path/to/results
```

## Run

```bash
source /opt/ros/jazzy/setup.bash
python3 record_orb_rgbd_noisy.py
python3 ordered_g1_orb_noisy_player.py
python3 evaluate_orb_clean_vs_noisy.py
```

The player reads `/rgb` and `/depth` from `G1_BAG`, applies seed-42 Gaussian RGB noise (`sigma = 2`) and distance-dependent depth noise, and publishes at 0.25x. Start ORB-SLAM3 and the recorder before pressing Enter.

The evaluator writes `noisy_orbslam3/orb_clean_vs_noisy_map_ate.csv` under `G1_RESULTS_DIR`. Each tracked map is aligned independently with rigid SE(3); tracking gaps are not interpolated.
