"""Independent ROS orientation witness for the world-to-IMU pose check."""
import csv
import sys
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Imu

rclpy.init()
node = rclpy.create_node('phase3_imu_orientation')
with open(sys.argv[1], 'x', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(['stamp_ns','qx','qy','qz','qw'])
    def receive(msg):
        s, q = msg.header.stamp, msg.orientation
        writer.writerow([s.sec*10**9+s.nanosec,q.x,q.y,q.z,q.w])
    node.create_subscription(Imu,'/imu/data',receive,10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
