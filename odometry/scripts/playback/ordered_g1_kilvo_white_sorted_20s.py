import os
import sys
from pathlib import Path
import time
import itertools
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import add_dataset_sensor_noise as noise

import rclpy
import rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Imu, PointCloud2, Image, JointState
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

RATE = 0.25
BAG = os.path.expanduser(os.environ.get("G1_BAG", "data/full_50m/bag"))

NOISE_SEED = 42
IMU_RATE_HZ = 200.0

rng = np.random.default_rng(NOISE_SEED)

accel_bias = rng.normal(
    0.0, noise.IMU_ACCEL_INITIAL_OFFSET_LIMIT_M_S2 / 3.0, 3
)
gyro_bias = rng.normal(
    0.0, noise.IMU_GYRO_INITIAL_OFFSET_LIMIT_RAD_S / 3.0, 3
)

accel_bias[:] = 0.0
gyro_bias[:] = 0.0
print("KILVO white-noise test, seed:", NOISE_SEED)
print("IMU fixed bias disabled")
print("Accelerometer bias:", accel_bias)
print("Gyroscope bias:", gyro_bias)

rclpy.init()
node = rclpy.create_node("ordered_g1_player")

qos = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE
)

tf_qos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

publishers = {
    "/imu/data": node.create_publisher(Imu, "/imu/data", qos),
    "/point_cloud": node.create_publisher(PointCloud2, "/point_cloud", qos),
    "/tf_static": node.create_publisher(TFMessage, "/tf_static", tf_qos),
    "/rgb": node.create_publisher(Image, "/rgb", qos),
    "/joint_states": node.create_publisher(JointState, "/joint_states", qos)
}

types = {
    "/imu/data": Imu,
    "/point_cloud": PointCloud2,
    "/tf_static": TFMessage,
    "/rgb": Image,
    "/joint_states": JointState
}

clock_pub = node.create_publisher(Clock, "/clock", qos)
last_joint_stamp = None
last_clock_ns = -1

reader = rosbag2_py.SequentialReader()
reader.open(
    rosbag2_py.StorageOptions(uri=BAG, storage_id="mcap"),
    rosbag2_py.ConverterOptions("cdr", "cdr")
)
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))

def remaining():
    while reader.has_next():
        yield reader.read_next()

buffered = []
found_tf = False

for item in remaining():
    topic, data, _ = item
    if topic == "/tf_static":
        publishers[topic].publish(deserialize_message(data, TFMessage))
        found_tf = True
        break
    buffered.append(item)

if not found_tf:
    raise RuntimeError("Missing /tf_static")

print("Static transforms published.")
print("Launch FAST-LIO2 in another terminal.")
input("Press Enter here to begin ordered playback...")


def chronological_messages(items):
    import heapq

    heap = []
    sequence = 0
    newest_ns = -1
    last_emitted_ns = -1
    window_ns = 200_000_000  # 200 ms reorder buffer

    def emit(item):
        nonlocal last_emitted_ns
        stamp_ns, _, topic, msg = item

        if stamp_ns < last_emitted_ns:
            raise RuntimeError(
                "Timestamp disorder exceeds 200 ms buffer"
            )

        last_emitted_ns = stamp_ns
        return topic, msg

    for topic, data, _ in items:
        if topic == "/tf_static":
            continue

        msg = deserialize_message(data, types[topic])
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1000000000 + stamp.nanosec

        newest_ns = max(newest_ns, stamp_ns)

        heapq.heappush(
            heap, (stamp_ns, sequence, topic, msg)
        )
        sequence += 1

        while heap and heap[0][0] <= newest_ns - window_ns:
            yield emit(heapq.heappop(heap))

    while heap:
        yield emit(heapq.heappop(heap))

first_stamp = None
wall_start = None
counts = {topic: 0 for topic in types}

try:
    for topic, msg in chronological_messages(
        itertools.chain(buffered, remaining())
    ):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if first_stamp is None:
            first_stamp = stamp
            wall_start = time.monotonic()

        if stamp - first_stamp >= 20.0:
            print("20-second sorted white-noise test complete.")
            break

        target = wall_start + (stamp - first_stamp) / RATE
        delay = target - time.monotonic()

        if delay > 0:
            time.sleep(delay)

        if topic == "/point_cloud":
            noise.lidar_noise(msg, rng)

        elif topic == "/imu/data":
            noise.perturb_imu(
                msg, rng, IMU_RATE_HZ, accel_bias, gyro_bias
            )

        elif topic == "/rgb":
            noise.rgb_noise(msg, rng, 2.0)

        elif topic == "/joint_states":
            if last_joint_stamp is None or stamp <= last_joint_stamp:
                dt = 1.0 / IMU_RATE_HZ
            else:
                dt = stamp - last_joint_stamp
            last_joint_stamp = stamp
            noise.perturb_joints(msg, rng, dt)

        stamp_ns = int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)
        if stamp_ns > last_clock_ns:
            clock_msg = Clock()
            clock_msg.clock = msg.header.stamp
            clock_pub.publish(clock_msg)
            last_clock_ns = stamp_ns

        publishers[topic].publish(msg)
        counts[topic] += 1

except KeyboardInterrupt:
    print("\nPlayback stopped.")

print("Messages published:", counts)
node.destroy_node()
rclpy.shutdown()
