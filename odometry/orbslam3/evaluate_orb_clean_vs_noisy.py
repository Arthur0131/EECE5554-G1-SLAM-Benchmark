from pathlib import Path
import os
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

base = Path(os.environ.get("G1_RESULTS_DIR", "results")).expanduser()

gt = pd.read_csv(base / "groundtruth_full50m.csv")
gt = gt.sort_values("timestamp")

gt_t = gt.timestamp.to_numpy()
imu = gt[["x", "y", "z"]].to_numpy()

cam = imu + Rotation.from_quat(
    gt[["qx", "qy", "qz", "qw"]].to_numpy()
).apply([0.045744402, -0.00579, 0.060100128])


def evaluate(label, filename):
    orb = pd.read_csv(base / filename)
    orb = orb.sort_values("timestamp")

    total = len(orb)
    tracked = orb[orb.tracking_state == 2]
    percent = 100 * len(tracked) / total

    print(f"\n=== {label} ORB-SLAM3 ===")
    print(f"Tracking: {len(tracked)}/{total} ({percent:.2f}%)")
    print(f"Number of maps: {tracked.map_id.nunique()}")

    results = []

    for map_id, sub in tracked.groupby("map_id"):
        sub = sub.sort_values("timestamp")
        t = sub.timestamp.to_numpy()

        j = np.searchsorted(gt_t, t)
        lo = np.clip(j - 1, 0, len(gt_t) - 1)
        hi = np.clip(j, 0, len(gt_t) - 1)

        ix = np.where(
            abs(gt_t[lo] - t) <= abs(gt_t[hi] - t),
            lo, hi
        )

        valid = abs(gt_t[ix] - t) < 0.0031

        p = sub.loc[valid, ["x", "y", "z"]].to_numpy()
        q = cam[ix[valid]]

        if len(p) < 5:
            print(f"Map {map_id}: insufficient matched poses")
            continue

        pc = p.mean(axis=0)
        qc = q.mean(axis=0)

        u, s, vt = np.linalg.svd((p-pc).T @ (q-qc))
        d = np.eye(3)
        d[-1, -1] = np.linalg.det(vt.T @ u.T)

        rot = vt.T @ d @ u.T
        aligned = (p-pc) @ rot.T + qc

        error = np.linalg.norm(aligned-q, axis=1)

        ate = np.sqrt(np.mean(error**2))
        xy = np.sqrt(np.mean(
            np.sum((aligned[:, :2]-q[:, :2])**2, axis=1)
        ))

        print(
            f"Map {map_id}: {len(p)} poses | "
            f"ATE = {ate:.4f} m | "
            f"XY = {xy:.4f} m"
        )

        results.append({
            "condition": label,
            "map_id": map_id,
            "poses": len(p),
            "start_s": float(t[valid][0]),
            "end_s": float(t[valid][-1]),
            "ate_3d_rmse_m": float(ate),
            "ate_xy_rmse_m": float(xy)
        })

    return results


clean = evaluate(
    "CLEAN",
    "orbslam3_rgbd_full50m.csv"
)

noisy = evaluate(
    "NOISY",
    "noisy_orbslam3/orbslam3_rgbd_full50m.csv"
)

output = base / "noisy_orbslam3/orb_clean_vs_noisy_map_ate.csv"

pd.DataFrame(clean + noisy).to_csv(output, index=False)

print("\nSUCCESS: Evaluation completed.")
print("Saved:", output)
