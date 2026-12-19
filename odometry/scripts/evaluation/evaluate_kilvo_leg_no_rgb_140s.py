import os
import numpy as np
import rosbag2_py

from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation, Slerp


def load_poses(path, topic, msg_type):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr")
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    times, positions, quaternions = [], [], []

    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, msg_type)

        pose = msg.pose.pose if msg_type == Odometry else msg.pose

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = pose.position
        q = pose.orientation

        times.append(t)
        positions.append([p.x, p.y, p.z])
        quaternions.append([q.x, q.y, q.z, q.w])

    return (
        np.asarray(times),
        np.asarray(positions),
        np.asarray(quaternions)
    )


print("Loading KILVO trajectory...")
et, ep, eq = load_poses(
    os.path.join(os.environ.get("G1_RESULTS_DIR", "results"), "kilvo_leg_no_rgb_clean_sorted_140s"),
    "/aft_mapped_to_init",
    Odometry
)

print("Loading lidar ground truth...")
gt, gp, gq = load_poses(
    os.environ.get("G1_GT_BAG", "data/full_50m/bag"),
    "/ground_truth/g1_lidar",
    PoseStamped
)

# Synchronize using simulation timestamps.
valid = (et >= gt[0]) & (et <= gt[-1])
et, ep, eq = et[valid], ep[valid], eq[valid]

ground = np.column_stack([
    np.interp(et, gt, gp[:, k]) for k in range(3)
])

ground_rot = Slerp(gt, Rotation.from_quat(gq))(et)
estimated_rot = Rotation.from_quat(eq)

# Rigid SE(3) alignment, without scaling.
pc = ep.mean(axis=0)
gc = ground.mean(axis=0)

u, _, vt = np.linalg.svd((ep - pc).T @ (ground - gc))
rot = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T

aligned = (ep - pc) @ rot.T + gc

error = aligned - ground
ate3 = np.linalg.norm(error, axis=1)
atexy = np.linalg.norm(error[:, :2], axis=1)

rmse = lambda a: np.sqrt(np.mean(a ** 2))

print("\n=== KILVO LEG NO RGB 140S RESULTS ===")
print("Matched poses:", len(et))
print("Duration (s):", round(et[-1] - et[0], 3))
print("3D ATE RMSE (m):", round(rmse(ate3), 6))
print("Horizontal ATE RMSE (m):", round(rmse(atexy), 6))
print("Vertical RMSE (m):", round(rmse(error[:, 2]), 6))
print("3D ATE median (m):", round(np.median(ate3), 6))
print("3D ATE maximum (m):", round(np.max(ate3), 6))

# Relative pose error over approximately 1 second.
i = np.arange(len(et))
j = np.searchsorted(et, et + 1.0)
j = np.minimum(j, len(et) - 1)

valid = np.abs(et[j] - et[i] - 1.0) < 0.01
i, j = i[valid], j[valid]

ground_delta = ground_rot[i].inv().apply(ground[j] - ground[i])
estimated_delta = estimated_rot[i].inv().apply(ep[j] - ep[i])

rpe_t = np.linalg.norm(estimated_delta - ground_delta, axis=1)

ground_relative = ground_rot[i].inv() * ground_rot[j]
estimated_relative = estimated_rot[i].inv() * estimated_rot[j]
rpe_r = np.degrees(
    (ground_relative.inv() * estimated_relative).magnitude()
)

print("\n=== 1-SECOND RPE ===")
print("RPE pairs:", len(i))
print("Translation RMSE (m):", round(rmse(rpe_t), 6))
print("Rotation RMSE (deg):", round(rmse(rpe_r), 6))
