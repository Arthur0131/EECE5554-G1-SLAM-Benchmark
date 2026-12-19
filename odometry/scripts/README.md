# Experiment scripts

Run these on Ubuntu 24.04 with ROS 2 Jazzy after building KILVO.

```bash
export G1_BAG=/path/to/full_50m/bag
export G1_GT_BAG=/path/to/full_50m/bag
export G1_RESULTS_DIR=/path/to/results
```

## Playback

`playback/` contains the ordered players used for timestamp synchronization. Each player publishes `/clock` from message header stamps and can reorder messages inside a 200 ms buffer.

| Script | Condition |
|---|---|
| `ordered_g1_kilvo_lio_140s.py` | Clean LiDAR+IMU, 140 s |
| `ordered_g1_kilvo_clean_sorted_player.py` | Clean, timestamp-sorted, full length |
| `ordered_g1_kilvo_clean_sorted_20s.py` | Clean, timestamp-sorted, 20 s |
| `ordered_g1_kilvo_white_sorted_player.py` | White noise, timestamp-sorted |
| `ordered_g1_kilvo_white_sorted_20s.py` | White noise, 20 s |
| `ordered_g1_kilvo_bias_sorted_20s.py` | White noise + fixed IMU bias, 20 s |
| `ordered_g1_kilvo_clean_full_player.py` | Clean, original bag order |
| `ordered_g1_kilvo_white_player.py` | White noise, original bag order |
| `ordered_g1_kilvo_white_full_player.py` | White noise, original bag order, full length |

Start KILVO, and the leg bridge when legs are enabled, before pressing Enter.

## Evaluation

```bash
python3 evaluation/evaluate_kilvo_lio_140s.py
python3 evaluation/evaluate_kilvo_rgb_no_leg_140s.py
python3 evaluation/evaluate_kilvo_leg_no_rgb_140s.py
python3 evaluation/compare_kilvo_140s_all.py
```

ATE uses rigid SE(3) alignment without scale. Ground truth is `/ground_truth/g1_lidar`.

## Noise

`add_dataset_sensor_noise.py` writes a new MCAP bag and does not modify the input. Playback scripts import the same noise functions.
