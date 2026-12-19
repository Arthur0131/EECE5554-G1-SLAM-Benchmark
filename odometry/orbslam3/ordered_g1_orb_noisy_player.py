import os
import time
from array import array

import numpy as np
import rclpy
import rosbag2_py

from sensor_msgs.msg import Image
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy

import add_dataset_sensor_noise as noise

# Dataset
BAG = os.path.expanduser(
    os.environ.get("G1_BAG", "data/full_50m/bag")
)

# Playback settings
RATE = 0.25
SEED = 42

# RGB noise
RGB_SIGMA = 2.0

# Depth noise parameters
FX = 924.1167086371247
BASELINE_M = 0.05
DISPARITY_SIGMA_PX = 0.1

rgb_rng = np.random.default_rng(SEED)
depth_rng = np.random.default_rng(SEED + 1)


def add_depth_noise(msg):

    if msg.encoding != "32FC1":
        raise ValueError(
            f"Unexpected depth encoding: {msg.encoding}"
        )

    raw = bytearray(msg.data)

    dtype = ">f4" if msg.is_bigendian else "<f4"

    depth = np.ndarray(
        shape=(msg.height, msg.width),
        dtype=dtype,
        buffer=raw,
        strides=(msg.step, 4)
    )

    valid = np.isfinite(depth) & (depth > 0)

    z = depth[valid].astype(np.float64)

    sigma = (
        z**2 * DISPARITY_SIGMA_PX
        / (FX * BASELINE_M)
    )

    noisy_z = z + depth_rng.normal(
        0.0, sigma
    )

    depth[valid] = np.maximum(noisy_z, 0.001)

    msg.data[:] = array("B", raw)


# Initialize ROS 2
rclpy.init()

node = rclpy.create_node(
    "orb_rgbd_noisy_player"
)

qos = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE
)

rgb_pub = node.create_publisher(
    Image, "/rgb", qos
)

depth_pub = node.create_publisher(
    Image, "/depth", qos
)

# Open original bag (read-only)
reader = rosbag2_py.SequentialReader()

reader.open(
    rosbag2_py.StorageOptions(
        uri=BAG,
        storage_id="mcap"
    ),
    rosbag2_py.ConverterOptions("cdr", "cdr")
)

reader.set_filter(
    rosbag2_py.StorageFilter(
        topics=["/rgb", "/depth"]
    )
)

print("ORB-SLAM3 NOISY PLAYER READY")
print("Random seed:", SEED)
print("RGB Gaussian sigma:", RGB_SIGMA)
print("Depth model: distance-dependent Gaussian")
print("Playback speed:", RATE)
print()
print("Start ORB-SLAM3 and recorder first.")

input("Press Enter to begin playback...")

first_stamp = None
wall_start = None

counts = {
    "/rgb": 0,
    "/depth": 0
}

try:

    while reader.has_next():

        topic, data, _ = reader.read_next()

        msg = deserialize_message(
            data, Image
        )

        stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

        if first_stamp is None:
            first_stamp = stamp
            wall_start = time.monotonic()

        target = (
            wall_start
            + (stamp - first_stamp) / RATE
        )

        delay = target - time.monotonic()

        if delay > 0:
            time.sleep(delay)

        if topic == "/rgb":

            noise.rgb_noise(
                msg, rgb_rng, RGB_SIGMA
            )

            rgb_pub.publish(msg)

        elif topic == "/depth":

            add_depth_noise(msg)

            depth_pub.publish(msg)

        counts[topic] += 1

        if sum(counts.values()) % 500 == 0:
            print(
                "Published:", counts,
                flush=True
            )

except KeyboardInterrupt:
    print("Playback interrupted.")

finally:
    print("Final message counts:", counts)

    node.destroy_node()
    rclpy.shutdown()
