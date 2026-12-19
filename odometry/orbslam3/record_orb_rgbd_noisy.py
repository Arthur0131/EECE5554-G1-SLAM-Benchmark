import csv
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from orb_slam3_msgs.msg import SlamStatus

output = Path(os.environ.get("G1_RESULTS_DIR", "results")).expanduser() / "noisy_orbslam3/orbslam3_rgbd_full50m.csv"
output.parent.mkdir(parents=True, exist_ok=True)

f = open(output, "w", newline="", buffering=1)
writer = csv.writer(f)
writer.writerow([
    "timestamp", "tracking_state", "map_id",
    "x", "y", "z", "qx", "qy", "qz", "qw"
])

class Recorder(Node):
    def __init__(self):
        super().__init__("orb_rgbd_noisy_recorder")
        self.count = 0
        self.tracked = 0
        self.create_subscription(
            SlamStatus, "/slam_status", self.callback, 10
        )

    def callback(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.position
        q = msg.pose.orientation

        writer.writerow([
            t, msg.tracking_state, msg.map_id,
            p.x, p.y, p.z, q.x, q.y, q.z, q.w
        ])

        self.count += 1
        if msg.tracking_state == 2:
            self.tracked += 1

        if self.count % 100 == 0:
            print(
                f"Received: {self.count}, "
                f"Tracking OK: {self.tracked}",
                flush=True
            )

rclpy.init()
node = Recorder()

print("RGB-D trajectory recorder ready.")
print("Saving to:", output, flush=True)

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    print(f"Total messages: {node.count}")
    print(f"Tracking OK messages: {node.tracked}")
    f.close()
    node.destroy_node()
    rclpy.shutdown()
