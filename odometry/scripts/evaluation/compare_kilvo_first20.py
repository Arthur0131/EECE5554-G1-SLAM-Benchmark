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
    "Clean original": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_clean_control_retry"),
    "White noise": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_white_noise_full"),
    "Clean sorted": os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_clean_sorted_20s"),
}

print("Loading ground truth...")
gt, gp, _ = load_poses(
    os.environ.get("G1_GT_BAG", "data/full_50m/bag"),
    "/ground_truth/g1_lidar",
    PoseStamped
)

runs = {}
for name, path in bags.items():
    print("Loading:", name)
    runs[name] = load_poses(
        path, "/aft_mapped_to_init", Odometry
    )

start = max(v[0][0] for v in runs.values())
end = min(20.0, *(v[0][-1] for v in runs.values()))

print(f"\nCommon interval: {start:.3f} to {end:.3f} s")
print("\n=== FIRST 20-SECOND COMPARISON ===")
print(f"{'Run':<18} {'Poses':>7} {'3D ATE':>10} {'XY ATE':>10} {'Path (m)':>10}")

for name, (t, p, _) in runs.items():
    mask = (t >= start) & (t <= end)
    t, p = t[mask], p[mask]

    ground = np.column_stack([
        np.interp(t, gt, gp[:, k]) for k in range(3)
    ])

    pc = p.mean(axis=0)
    gc = ground.mean(axis=0)

    u, _, vt = np.linalg.svd((p-pc).T @ (ground-gc))
    d = np.linalg.det(vt.T @ u.T)
    R = vt.T @ np.diag([1, 1, np.sign(d)]) @ u.T

    aligned = (p-pc) @ R.T + gc
    error = aligned-ground

    ate3 = np.sqrt(np.mean(np.sum(error**2, axis=1)))
    atexy = np.sqrt(np.mean(np.sum(error[:, :2]**2, axis=1)))
    distance = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()

    print(f"{name:<18} {len(t):>7} {ate3:>10.4f} {atexy:>10.4f} {distance:>10.3f}")

mask = (gt >= start) & (gt <= end)
gt_distance = np.linalg.norm(
    np.diff(gp[mask], axis=0), axis=1
).sum()

print(f"\nGround-truth path length: {gt_distance:.3f} m")
print("ATE values in meters.")
