import os
import ast
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

tree = ast.parse((Path(__file__).resolve().parent / "evaluate_kilvo_white.py").read_text())
func = next(
    n for n in tree.body
    if isinstance(n, ast.FunctionDef) and n.name == "load_poses"
)

ns = globals()
exec(compile(ast.Module(body=[func], type_ignores=[]),
             "evaluate_kilvo_white.py", "exec"), ns)
load_poses = ns["load_poses"]

bags = {
    "LiDAR + IMU": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_lio_clean_sorted_140s"),
    "LiDAR + IMU + RGB": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_rgb_no_leg_clean_sorted_140s"),
    "LiDAR + IMU + legs": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_leg_no_rgb_clean_sorted_140s"),
    "Full KILVO": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_clean_sorted_full"),
}

gt, gp, _ = load_poses(
    os.environ.get("G1_GT_BAG", "data/full_50m/bag"),
    "/ground_truth/g1_lidar",
    PoseStamped
)

runs = {}
for name, path in bags.items():
    t, p, _ = load_poses(path, "/aft_mapped_to_init", Odometry)
    order = np.argsort(t)
    t, p = t[order], p[order]
    t, unique_indices = np.unique(t, return_index=True)
    runs[name] = (t, p[unique_indices])

start = max(t[0] for t, p in runs.values())
end = min(140.0, *(t[-1] for t, p in runs.values()))
grid = np.arange(start, end, 0.1)

ground = np.column_stack([
    np.interp(grid, gt, gp[:, k]) for k in range(3)
])

print(f"\nCommon interval: {grid[0]:.2f} to {grid[-1]:.2f} s")
print(f"Uniform comparison: 10 Hz, {len(grid)} samples")

print("\n=== EQUAL-TIME KILVO COMPARISON ===")
print(f"{'Configuration':<23} {'3D ATE':>10} {'XY ATE':>10} {'Max error':>11}")

for name, (t, p) in runs.items():
    estimated = np.column_stack([
        np.interp(grid, t, p[:, k]) for k in range(3)
    ])

    ec = estimated - estimated.mean(axis=0)
    gc = ground - ground.mean(axis=0)

    u, _, vt = np.linalg.svd(ec.T @ gc)
    R = vt.T @ np.diag(
        [1, 1, np.linalg.det(vt.T @ u.T)]
    ) @ u.T

    aligned = ec @ R.T + ground.mean(axis=0)
    diff = aligned - ground
    err = np.linalg.norm(diff, axis=1)

    ate3 = np.sqrt(np.mean(err ** 2))
    atexy = np.sqrt(np.mean(np.sum(diff[:, :2] ** 2, axis=1)))

    print(
        f"{name:<23} {ate3:10.4f} {atexy:10.4f} {err.max():11.4f}"
    )

    print("  Errors by time:", end=" ")
    for sec in [120, 125, 130, 135, 139]:
        k = np.argmin(np.abs(grid - sec))
        print(f"{sec}s={err[k]:.2f}m", end="  ")
    print()
