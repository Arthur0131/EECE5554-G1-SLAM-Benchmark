#!/usr/bin/env python3
"""Convert the project's raw G1 joint states to KILVO foot observations.

The leg and waist joint origins/axes follow Unitree's 29-DoF G1 description:
https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/g1_29dof.urdf
The foot reference point is the center of the four ankle-roll collision spheres
(0.035, 0, -0.03 m in each ankle-roll link frame).
"""

from __future__ import annotations

import math

import numpy as np
from sensor_msgs.msg import JointState


_WAIST = (
    ("waist_yaw_joint", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ("waist_roll_joint", (-0.0039635, 0.0, 0.035), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ("waist_pitch_joint", (0.0, 0.0, 0.019), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
)

_LEGS = {
    "left": (
        ("left_hip_pitch_joint", (0.0, 0.064452, -0.1027), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("left_hip_roll_joint", (0.0, 0.052, -0.030465), (0.0, -0.1749, 0.0), (1.0, 0.0, 0.0)),
        ("left_hip_yaw_joint", (0.025001, 0.0, -0.12412), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
        ("left_knee_joint", (-0.078273, 0.0021489, -0.17734), (0.0, 0.1749, 0.0), (0.0, 1.0, 0.0)),
        ("left_ankle_pitch_joint", (0.0, -9.4445e-5, -0.30001), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("left_ankle_roll_joint", (0.0, 0.0, -0.017558), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ),
    "right": (
        ("right_hip_pitch_joint", (0.0, -0.064452, -0.1027), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("right_hip_roll_joint", (0.0, -0.052, -0.030465), (0.0, -0.1749, 0.0), (1.0, 0.0, 0.0)),
        ("right_hip_yaw_joint", (0.025001, 0.0, -0.12412), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
        ("right_knee_joint", (-0.078273, -0.0021489, -0.17734), (0.0, 0.1749, 0.0), (0.0, 1.0, 0.0)),
        ("right_ankle_pitch_joint", (0.0, 9.4445e-5, -0.30001), (0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        ("right_ankle_roll_joint", (0.0, 0.0, -0.017558), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
    ),
}

_SOLE_OFFSET = np.array((0.035, 0.0, -0.03), dtype=np.float64)
_OUTPUT_NAMES = [
    "left_foot_x", "left_foot_y", "left_foot_z",
    "right_foot_x", "right_foot_y", "right_foot_z",
]


def _translation_rotation(xyz, rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array(((1, 0, 0), (0, cr, -sr), (0, sr, cr)), dtype=np.float64)
    ry = np.array(((cp, 0, sp), (0, 1, 0), (-sp, 0, cp)), dtype=np.float64)
    rz = np.array(((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)), dtype=np.float64)
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = rz @ ry @ rx
    out[:3, 3] = xyz
    return out


def _axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=np.float64)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    c, s, one_minus_c = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array(
        (
            (c + x * x * one_minus_c, x * y * one_minus_c - z * s, x * z * one_minus_c + y * s),
            (y * x * one_minus_c + z * s, c + y * y * one_minus_c, y * z * one_minus_c - x * s),
            (z * x * one_minus_c - y * s, z * y * one_minus_c + x * s, c + z * z * one_minus_c),
        ),
        dtype=np.float64,
    )


def _chain_transform(joints, q):
    transform = np.eye(4, dtype=np.float64)
    for name, xyz, rpy, axis in joints:
        joint = _translation_rotation(xyz, rpy)
        joint[:3, :3] = joint[:3, :3] @ _axis_rotation(axis, q[name])
        transform = transform @ joint
    return transform


def _transform_from_tf(transform):
    t = transform.translation
    q = transform.rotation
    quat = np.asarray((q.x, q.y, q.z, q.w), dtype=np.float64)
    norm = np.linalg.norm(quat)
    if norm < 1e-12:
        raise ValueError("/tf_static contains an invalid torso_link -> imu_frame quaternion")
    x, y, z, w = quat / norm
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = np.array(
        (
            (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
        ),
        dtype=np.float64,
    )
    out[:3, 3] = (t.x, t.y, t.z)
    return out


def torso_to_imu_from_tf(tf_message):
    """Get the fixed torso_link -> imu_frame transform in a TFMessage."""
    for transform in tf_message.transforms:
        if transform.header.frame_id.lstrip("/") == "torso_link" and transform.child_frame_id.lstrip("/") == "imu_frame":
            return _transform_from_tf(transform.transform)
    raise ValueError("No torso_link -> imu_frame transform found in /tf_static")


def _point_in_imu(joints, torso_to_imu):
    pelvis_to_torso = _chain_transform(_WAIST, joints)
    pelvis_to_imu = pelvis_to_torso @ torso_to_imu
    imu_to_pelvis = np.linalg.inv(pelvis_to_imu)
    points = []
    for side in ("left", "right"):
        pelvis_to_ankle = _chain_transform(_LEGS[side], joints)
        sole_point = pelvis_to_ankle @ np.r_[ _SOLE_OFFSET, 1.0]
        points.append((imu_to_pelvis @ sole_point)[:3])
    return np.concatenate(points)


def convert_joint_samples(samples, tf_static, extrinsic_r, extrinsic_t, urdf_to_lidar):
    """Return timestamped JointState messages with KILVO's six foot XYZ slots.

    ``samples`` is a sequence of ``(header_stamp_ns, JointState)`` pairs. Feet
    are calculated in the pelvis frame from joint angles, then expressed in the
    IMU frame using the current waist pose and the bag's fixed TF. Finally they
    are mapped back into KILVO's expected pre-extrinsic LiDAR coordinates.
    """
    if len(samples) < 3:
        raise ValueError("At least three joint samples are required for foot velocities")
    torso_to_imu = torso_to_imu_from_tf(tf_static)
    ext_r = np.asarray(extrinsic_r, dtype=np.float64).reshape(3, 3)
    ext_t = np.asarray(extrinsic_t, dtype=np.float64).reshape(3)
    urdf_r = np.asarray(urdf_to_lidar, dtype=np.float64).reshape(3, 3)

    samples = sorted(samples, key=lambda item: item[0])
    times = np.asarray([stamp for stamp, _ in samples], dtype=np.float64) * 1e-9
    if np.any(np.diff(times) <= 0):
        raise ValueError("Joint sample header timestamps must be unique and increasing")

    feet_imu = np.empty((len(samples), 6), dtype=np.float64)
    required = {name for chain in (*_LEGS.values(), _WAIST) for name, _, _, _ in chain}
    for i, (_, msg) in enumerate(samples):
        if len(msg.name) != len(msg.position):
            raise ValueError("JointState.name and JointState.position lengths differ")
        q = dict(zip(msg.name, msg.position))
        missing = required.difference(q)
        if missing:
            raise ValueError("JointState is missing required G1 joints: " + ", ".join(sorted(missing)))
        feet_imu[i] = _point_in_imu(q, torso_to_imu)

    if not np.all(np.isfinite(feet_imu)):
        raise ValueError("Computed foot positions contain non-finite values")
    velocities_imu = np.gradient(feet_imu, times, axis=0, edge_order=2)
    if not np.all(np.isfinite(velocities_imu)):
        raise ValueError("Computed foot velocities contain non-finite values")

    # KILVO's legobsTransfrom performs p_imu = extR * (Rfl * p_input) + extT.
    inverse_rotation = urdf_r.T @ ext_r.T
    feet_input = (
        inverse_rotation @ (feet_imu.reshape(-1, 2, 3) - ext_t)[..., None]
    ).squeeze(-1).reshape(-1, 6)
    velocities_input = (
        inverse_rotation @ velocities_imu.reshape(-1, 2, 3)[..., None]
    ).squeeze(-1).reshape(-1, 6)
    if not np.all(np.isfinite(feet_input)) or not np.all(np.isfinite(velocities_input)):
        raise ValueError("Converted KILVO foot observations contain non-finite values")

    output = []
    for i, (stamp_ns, source) in enumerate(samples):
        msg = JointState()
        msg.header.stamp = source.header.stamp
        msg.header.frame_id = "g1_lidar"
        msg.name = _OUTPUT_NAMES
        msg.position = feet_input[i].tolist()
        msg.velocity = velocities_input[i].tolist()
        output.append((stamp_ns, msg))
    return output
