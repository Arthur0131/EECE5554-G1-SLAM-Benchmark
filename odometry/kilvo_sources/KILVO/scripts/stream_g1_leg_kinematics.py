#!/usr/bin/env python3
"""Publish KILVO-format G1 foot observations from a live JointState stream.

The center sample of each three-message window gets a centered-difference
velocity. Output therefore trails the newest joint state by one sample.
"""

from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from kilvo_g1_leg_kinematics import convert_joint_samples


def stamp_ns(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class LegKinematicsBridge(Node):
    def __init__(self, config: Path, input_topic: str, output_topic: str) -> None:
        super().__init__("kilvo_g1_leg_kinematics_bridge")
        params = yaml.safe_load(config.read_text())["laserMapping"]["ros__parameters"]
        self._extrinsic_r = params["extrin_calib.extrinsic_R"]
        self._extrinsic_t = params["extrin_calib.extrinsic_T"]
        self._urdf_to_lidar = params["extrin_calib.extR_urdf2Lid"]
        self._tf_static: TFMessage | None = None
        self._samples: deque[tuple[int, JointState]] = deque(maxlen=3)
        self._published = 0

        tf_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._tf_sub = self.create_subscription(
            TFMessage, "/tf_static", self._on_tf_static, tf_qos
        )
        self._joint_sub = self.create_subscription(
            JointState, input_topic, self._on_joint_state, qos_profile_sensor_data
        )
        self._leg_pub = self.create_publisher(
            JointState, output_topic, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"Converting {input_topic} to {output_topic}; waiting for /tf_static"
        )

    def _on_tf_static(self, msg: TFMessage) -> None:
        self._tf_static = msg
        self.get_logger().info("Received static transforms for leg conversion")

    def _on_joint_state(self, msg: JointState) -> None:
        if self._tf_static is None:
            return
        stamp = stamp_ns(msg.header.stamp)
        if self._samples and stamp <= self._samples[-1][0]:
            self.get_logger().warning("Ignoring a non-increasing joint-state timestamp")
            return
        self._samples.append((stamp, msg))
        if len(self._samples) < 3:
            return

        try:
            converted = convert_joint_samples(
                list(self._samples),
                self._tf_static,
                self._extrinsic_r,
                self._extrinsic_t,
                self._urdf_to_lidar,
            )
        except (KeyError, ValueError, ZeroDivisionError) as exc:
            self.get_logger().error(f"Foot kinematics conversion failed: {exc}")
            return

        # Emit the middle point, whose velocity uses samples on both sides.
        self._leg_pub.publish(converted[1][1])
        self._published += 1
        if self._published % 2000 == 0:
            self.get_logger().info(f"Published {self._published} foot observations")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--input-topic", default="/joint_states")
    parser.add_argument("--output-topic", default="/kilvo/leg_kinematics")
    args = parser.parse_args()

    rclpy.init()
    node = LegKinematicsBridge(args.config, args.input_topic, args.output_topic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
