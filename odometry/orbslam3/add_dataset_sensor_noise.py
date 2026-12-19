#!/usr/bin/env python3
"""Create a deterministic, noise-augmented copy of a ROS 2 MCAP bag.

The script is tailored to the Jingshu G1 bag: Livox Mid-360 point clouds,
ICM-40609 IMU, RGB images, and encoder joint states. It never edits the input.
See the generated noise_manifest.json for assumptions and the exact parameters.
"""
from __future__ import annotations

import argparse
from array import array
import json
import math
from pathlib import Path
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message


G = 9.80665
JOINT_QUANTUM_RAD = 2.0 * math.pi / (2**15)
JOINT_QUANTIZATION_STD_RAD = JOINT_QUANTUM_RAD / math.sqrt(12.0)

# ICM-40609-D typical noise densities from the manufacturer's datasheet.
IMU_ACCEL_NOISE_DENSITY_M_S2_SQRT_HZ = 100e-6 * G
IMU_GYRO_NOISE_DENSITY_RAD_S_SQRT_HZ = math.radians(0.0045)

# Published board-level initial offset limits. The datasheet does not publish
# Allan-minimum (sigma_min, T_min) values, so use a fixed, per-bag bias proxy:
# Gaussian sigma = limit/3. It is not an Allan-derived Gauss-Markov process.
IMU_ACCEL_INITIAL_OFFSET_LIMIT_M_S2 = 40e-3 * G
IMU_GYRO_INITIAL_OFFSET_LIMIT_RAD_S = math.radians(1.0)

# The sensor USD inherited these generic RTX LiDAR terms. Treat rangeAccuracy
# as an existing 1-sigma term and rangeResolution as a uniform quantization
# interval when adding only the residual needed to reach the Mid-360 target.
RTX_RANGE_SIGMA_M = 0.020
RTX_RANGE_RESOLUTION_M = 0.004
LIVOX_RANGE_SIGMA_NEAR_M = 0.030  # at 0.2 m, 1 sigma
LIVOX_RANGE_SIGMA_FAR_M = 0.020   # at 10 m, 1 sigma
LIVOX_NEAR_SPEC_M = 0.2
LIVOX_FAR_SPEC_M = 10.0


def message_stamp_ns(msg) -> int:
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def lidar_noise(msg, rng: np.random.Generator) -> int:
    """Perturb XYZ range, preserving reflectivity, channel, and point time."""
    fields = {field.name: field for field in msg.fields}
    if not all(name in fields for name in ("x", "y", "z")):
        raise ValueError("PointCloud2 has no x/y/z fields")
    if any(fields[name].datatype != 7 for name in ("x", "y", "z")):
        raise ValueError("PointCloud2 x/y/z fields must be FLOAT32")
    if msg.point_step < 12 or len(msg.data) < msg.row_step * msg.height:
        raise ValueError("Malformed PointCloud2 dimensions")

    byte_order = ">" if msg.is_bigendian else "<"
    xyz_dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [byte_order + "f4"] * 3,
        "offsets": [fields[name].offset for name in ("x", "y", "z")],
        "itemsize": msg.point_step,
    })
    data = bytearray(msg.data)
    points = np.ndarray(
        (msg.height, msg.width), dtype=xyz_dtype, buffer=data,
        strides=(msg.row_step, msg.point_step),
    )
    x, y, z = points["x"], points["y"], points["z"]
    distance = np.sqrt(x * x + y * y + z * z).astype(np.float32, copy=False)
    valid = np.isfinite(distance) & (distance > 1e-6)
    if not np.any(valid):
        return 0

    target_sigma = np.interp(
        distance[valid],
        [LIVOX_NEAR_SPEC_M, LIVOX_FAR_SPEC_M],
        [LIVOX_RANGE_SIGMA_NEAR_M, LIVOX_RANGE_SIGMA_FAR_M],
    )
    target_sigma = np.where(
        distance[valid] < LIVOX_NEAR_SPEC_M,
        LIVOX_RANGE_SIGMA_NEAR_M,
        target_sigma,
    )
    base_variance = RTX_RANGE_SIGMA_M**2 + RTX_RANGE_RESOLUTION_M**2 / 12.0
    extra_sigma = np.sqrt(np.maximum(target_sigma**2 - base_variance, 0.0))
    radial_delta = rng.normal(0.0, extra_sigma).astype(np.float32)
    scale = np.ones(distance.shape, dtype=np.float32)
    scale[valid] = (distance[valid] + radial_delta) / distance[valid]
    x *= scale
    y *= scale
    z *= scale
    msg.data[:] = array("B", data)
    return int(np.count_nonzero(valid))


def rgb_noise(msg, rng: np.random.Generator, sigma_dn: float) -> int:
    encodings = {
        "rgb8": 3,
        "bgr8": 3,
        "rgba8": 4,
        "bgra8": 4,
        "mono8": 1,
    }
    channels = encodings.get(msg.encoding.lower())
    if channels is None:
        raise ValueError(f"Unsupported RGB image encoding: {msg.encoding!r}")
    packed_row = msg.width * channels
    if msg.step < packed_row or len(msg.data) < msg.step * msg.height:
        raise ValueError("Malformed Image dimensions")

    data = bytearray(msg.data)
    image = np.ndarray(
        (msg.height, msg.width, channels), dtype=np.uint8, buffer=data,
        strides=(msg.step, channels, 1),
    )
    noise = rng.normal(0.0, sigma_dn, size=image.shape)
    image[:] = np.clip(np.rint(image.astype(np.float32) + noise), 0, 255).astype(np.uint8)
    msg.data[:] = array("B", data)
    return int(msg.width * msg.height)


def perturb_imu(msg, rng: np.random.Generator, rate_hz: float, fixed_accel_bias, fixed_gyro_bias):
    # Datasheet noise densities are converted to RMS over the 100 Hz Nyquist
    # bandwidth of the recorded 200 Hz stream.
    bandwidth_hz = rate_hz / 2.0
    accel_sigma = IMU_ACCEL_NOISE_DENSITY_M_S2_SQRT_HZ * math.sqrt(bandwidth_hz)
    gyro_sigma = IMU_GYRO_NOISE_DENSITY_RAD_S_SQRT_HZ * math.sqrt(bandwidth_hz)
    accel = msg.linear_acceleration
    gyro = msg.angular_velocity
    accel_values = np.array([accel.x, accel.y, accel.z])
    gyro_values = np.array([gyro.x, gyro.y, gyro.z])
    accel_values += fixed_accel_bias + rng.normal(0.0, accel_sigma, 3)
    gyro_values += fixed_gyro_bias + rng.normal(0.0, gyro_sigma, 3)
    accel.x, accel.y, accel.z = map(float, accel_values)
    gyro.x, gyro.y, gyro.z = map(float, gyro_values)

    # Report the white measurement variances in ROS covariance fields. The
    # separate ground-truth pose topics remain untouched.
    for covariance, variance in (
        (msg.linear_acceleration_covariance, accel_sigma**2),
        (msg.angular_velocity_covariance, gyro_sigma**2),
    ):
        covariance[0] = variance
        covariance[4] = variance
        covariance[8] = variance
    # Isaac Sim puts ground-truth orientation in this field; ICM-40609 does
    # not estimate orientation. Mark it unavailable so consumers do not mistake
    # the simulator value for a measured orientation.
    msg.orientation_covariance[0] = -1.0


def perturb_joints(msg, rng: np.random.Generator, dt_s: float):
    if msg.position:
        positions = np.asarray(msg.position, dtype=np.float64)
        msg.position = array(
            "d", (np.rint(positions / JOINT_QUANTUM_RAD) * JOINT_QUANTUM_RAD).tolist()
        )
    velocity_sigma = math.sqrt(2.0) * JOINT_QUANTIZATION_STD_RAD / dt_s
    if msg.velocity:
        velocities = np.asarray(msg.velocity, dtype=np.float64)
        velocities += rng.normal(0.0, velocity_sigma, velocities.shape)
        msg.velocity = array("d", velocities.tolist())
    return velocity_sigma


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_bag", type=Path, help="input ROS 2 bag directory")
    parser.add_argument("output_bag", type=Path, help="new output bag directory")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--imu-rate-hz", type=float, default=200.0)
    parser.add_argument(
        "--rgb-sigma-dn", type=float, default=2.0,
        help="per-channel Gaussian standard deviation in 8-bit intensity levels (default: 2)",
    )
    args = parser.parse_args()

    source = args.input_bag.resolve()
    output = args.output_bag.resolve()
    partial = output.with_name(output.name + ".partial")
    if not source.is_dir():
        parser.error(f"input bag directory does not exist: {source}")
    if output.exists() or partial.exists():
        parser.error(f"output or partial path already exists: {output} / {partial}")
    if args.imu_rate_hz <= 0 or args.rgb_sigma_dn < 0:
        parser.error("IMU rate must be positive and RGB sigma non-negative")

    required = {"/point_cloud", "/rgb", "/imu/data", "/joint_states"}
    rng = np.random.default_rng(args.seed)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(source), storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    topic_metadata = reader.get_all_topics_and_types()
    topics = {topic.name: topic for topic in topic_metadata}
    missing = sorted(required - topics.keys())
    if missing:
        raise ValueError("Input bag is missing required topics: " + ", ".join(missing))
    classes = {name: get_message(topic.type) for name, topic in topics.items()}

    # Sample one fixed IMU offset per recording from manufacturer initial
    # tolerance limits, using the explicit +/-3-sigma approximation noted above.
    accel_bias_sigma = IMU_ACCEL_INITIAL_OFFSET_LIMIT_M_S2 / 3.0
    gyro_bias_sigma = IMU_GYRO_INITIAL_OFFSET_LIMIT_RAD_S / 3.0
    accel_bias = rng.normal(0.0, accel_bias_sigma, 3)
    gyro_bias = rng.normal(0.0, gyro_bias_sigma, 3)

    output.parent.mkdir(parents=True, exist_ok=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(partial), storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    omitted_topics = {"/depth"}
    for topic in topic_metadata:
        if topic.name not in omitted_topics:
            writer.create_topic(topic)

    counts = {name: 0 for name in required}
    omitted_counts = {name: 0 for name in omitted_topics}
    points_changed = 0
    pixels_changed = 0
    last_joint_stamp = None
    velocity_sigma_values = []
    total = 0
    try:
        while reader.has_next():
            topic, serialized, bag_timestamp = reader.read_next()
            if topic in omitted_topics:
                omitted_counts[topic] += 1
                continue
            if topic in required:
                msg = deserialize_message(serialized, classes[topic])
                if topic == "/point_cloud":
                    points_changed += lidar_noise(msg, rng)
                elif topic == "/rgb":
                    pixels_changed += rgb_noise(msg, rng, args.rgb_sigma_dn)
                elif topic == "/imu/data":
                    perturb_imu(msg, rng, args.imu_rate_hz, accel_bias, gyro_bias)
                elif topic == "/joint_states":
                    stamp = message_stamp_ns(msg)
                    if last_joint_stamp is None or stamp <= last_joint_stamp:
                        dt_s = 1.0 / args.imu_rate_hz
                    else:
                        dt_s = (stamp - last_joint_stamp) * 1e-9
                    last_joint_stamp = stamp
                    velocity_sigma_values.append(perturb_joints(msg, rng, dt_s))
                serialized = serialize_message(msg)
                counts[topic] += 1
            writer.write(topic, serialized, bag_timestamp)
            total += 1
            if total % 10000 == 0:
                print(f"Processed {total:,} messages", flush=True)
    except BaseException:
        del writer
        raise
    del writer

    manifest = {
        "seed": args.seed,
        "input_bag": str(source),
        "topics_noised": sorted(required),
        "topics_preserved_unchanged": sorted(set(topics) - required - omitted_topics),
        "topics_omitted": sorted(omitted_topics),
        "message_count_total": total,
        "message_count_noised": counts,
        "message_count_omitted": omitted_counts,
        "lidar": {
            "source": "Livox Mid-360 specs; input sim model already has RTX Example_Rotary range noise",
            "target_range_sigma_1sigma_m": {
                "0.2m": LIVOX_RANGE_SIGMA_NEAR_M,
                "10m_and_farther": LIVOX_RANGE_SIGMA_FAR_M,
                "between": "linearly interpolated",
            },
            "input_rtx_range_sigma_assumption_m": RTX_RANGE_SIGMA_M,
            "input_range_quantization_interval_m": RTX_RANGE_RESOLUTION_M,
            "extra_noise_added_in_quadrature_only_to_reach_target": True,
            "valid_xyz_points_perturbed": points_changed,
            "intensity_and_point_timestamps_preserved": True,
        },
        "imu": {
            "model": "ICM-40609-D white noise plus one fixed per-recording bias",
            "sample_rate_hz": args.imu_rate_hz,
            "white_noise_density_accel_m_s2_sqrt_hz": IMU_ACCEL_NOISE_DENSITY_M_S2_SQRT_HZ,
            "white_noise_density_gyro_rad_s_sqrt_hz": IMU_GYRO_NOISE_DENSITY_RAD_S_SQRT_HZ,
            "white_sigma_accel_m_s2_at_rate": IMU_ACCEL_NOISE_DENSITY_M_S2_SQRT_HZ * math.sqrt(args.imu_rate_hz / 2.0),
            "white_sigma_gyro_rad_s_at_rate": IMU_GYRO_NOISE_DENSITY_RAD_S_SQRT_HZ * math.sqrt(args.imu_rate_hz / 2.0),
            "bias_model": "fixed Gaussian offset; per-axis sigma = published initial offset limit / 3",
            "accel_initial_offset_limit_m_s2": IMU_ACCEL_INITIAL_OFFSET_LIMIT_M_S2,
            "gyro_initial_offset_limit_rad_s": IMU_GYRO_INITIAL_OFFSET_LIMIT_RAD_S,
            "sampled_accel_bias_m_s2": accel_bias.tolist(),
            "sampled_gyro_bias_rad_s": gyro_bias.tolist(),
            "allan_gauss_markov": "not applied: official ICM-40609-D datasheet does not publish sigma_min or T_min; fixed-offset proxy is explicitly not an Allan-derived instability model",
            "orientation_field": "marked unavailable (ROS covariance[0] = -1) because input contained simulator ground truth",
        },
        "rgb": {
            "noise": "independent additive Gaussian per channel, clipped to uint8",
            "sigma_dn": args.rgb_sigma_dn,
            "sigma_selection": "assumption: noise specification gives no numeric pixel sigma",
            "pixels_processed": pixels_changed,
        },
        "joints": {
            "position_quantization_step_rad": JOINT_QUANTUM_RAD,
            "position_quantization_sigma_rad": JOINT_QUANTIZATION_STD_RAD,
            "velocity_noise": "independent Gaussian; sigma = sqrt(2) * position_quantization_sigma / measured sample interval",
            "velocity_noise_sigma_rad_s_min": float(min(velocity_sigma_values)) if velocity_sigma_values else None,
            "velocity_noise_sigma_rad_s_max": float(max(velocity_sigma_values)) if velocity_sigma_values else None,
        },
        "unmodified": "original bag; camera_info, TF, clock, and all ground-truth topics",
        "depth": "omitted to reduce output size",
        "links": {
            "livox_mid360_specs": "https://www.livoxtech.com/mid-360/specs",
            "icm40609_datasheet": "https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000330_icm-40609-d_v1.2.pdf",
        },
    }
    (partial / "noise_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    partial.rename(output)
    print(f"Wrote {total:,} messages to {output}", flush=True)
    print(f"Noise manifest: {output / 'noise_manifest.json'}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
