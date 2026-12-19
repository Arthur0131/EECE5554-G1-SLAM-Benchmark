#!/usr/bin/env python3
"""Build a ROS 2 bag ordered by sensor header time and recorded RGB timestamps."""
import argparse
import csv
from decimal import Decimal
import json
from pathlib import Path
import sqlite3
import tempfile

import cv2
import numpy as np
import yaml
from cv_bridge import CvBridge
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage

from kilvo_g1_leg_kinematics import convert_joint_samples, torso_to_imu_from_tf


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('recording', type=Path)
    p.add_argument('output', type=Path, help='new output bag directory')
    p.add_argument('--image-stride', type=int, default=5, help='publish every Nth RGB frame (default 5, nominal 10 Hz)')
    p.add_argument('--no-images', action='store_true', help='omit RGB sidecar images and camera info')
    p.add_argument('--max-time', type=float, help='include header timestamps through this simulation time, in seconds')
    p.add_argument('--scratch-dir', type=Path, help='directory for temporary SQLite index; needs space comparable to input bag')
    p.add_argument('--with-leg-kinematics', action='store_true',
                   help='derive KILVO foot positions and velocities from the raw G1 joint states')
    p.add_argument('--leg-kinematics-config', type=Path,
                   default=Path(__file__).resolve().parents[1] / 'config' / 'course_run_01.yaml',
                   help='KILVO params file providing LiDAR/IMU extrinsics for the leg conversion')
    args = p.parse_args()
    if args.image_stride < 1:
        p.error('--image-stride must be positive')
    if args.output.exists():
        p.error('output already exists')
    max_ns = round(args.max_time * 1e9) if args.max_time is not None else None
    recording = args.recording.resolve()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(recording / 'rosbag')),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    topics = {item.name: item for item in reader.get_all_topics_and_types()}
    priorities = {'/tf_static': 0, '/imu/data': 1, '/joint_states': 2, '/odom': 3, '/point_cloud': 4}
    selected = [topic for topic in priorities if topic in topics]
    reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
    classes = {topic: get_message(topics[topic].type) for topic in selected}
    bridge = CvBridge()
    joint_samples = []
    tf_static_message = None
    calibration = json.loads((recording / 'camera_calibration.json').read_text())['rgb']
    if calibration['distortion_model'] != 'none':
        raise ValueError('Only undistorted RGB calibration is supported')
    info = CameraInfo()
    info.header.frame_id = calibration['frame_id']
    info.width, info.height = calibration['width'], calibration['height']
    info.distortion_model, info.d = 'plumb_bob', [0.0] * 5
    info.k = [float(value) for row in calibration['intrinsic_matrix'] for value in row]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    info.p = [info.k[0], info.k[1], info.k[2], 0., info.k[3], info.k[4], info.k[5], 0., info.k[6], info.k[7], info.k[8], 0.]
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='kilvo_sort_', dir=args.scratch_dir) as temp:
        db = sqlite3.connect(str(Path(temp) / 'messages.sqlite3'))
        db.execute('PRAGMA journal_mode=OFF')
        db.execute('CREATE TABLE messages (stamp INTEGER, priority INTEGER, seq INTEGER PRIMARY KEY, topic TEXT, data BLOB, image_path TEXT)')
        seq = 0
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            msg = deserialize_message(raw, classes[topic])
            stamp = 0 if topic == '/tf_static' else ns(msg.header.stamp)
            if max_ns is not None and stamp > max_ns:
                continue
            if args.with_leg_kinematics and topic == '/joint_states':
                joint_samples.append((stamp, msg))
            elif args.with_leg_kinematics and topic == '/tf_static':
                if tf_static_message is None:
                    tf_static_message = TFMessage()
                tf_static_message.transforms.extend(msg.transforms)
            db.execute('INSERT INTO messages VALUES (?, ?, ?, ?, ?, NULL)', (stamp, priorities[topic], seq, topic, raw))
            seq += 1
            if seq % 1000 == 0:
                db.commit()
        leg_count = 0
        if args.with_leg_kinematics:
            if tf_static_message is None:
                raise ValueError('Cannot derive leg kinematics without /tf_static')
            params = yaml.safe_load(args.leg_kinematics_config.read_text())['laserMapping']['ros__parameters']
            leg_messages = convert_joint_samples(
                joint_samples,
                tf_static_message,
                params['extrin_calib.extrinsic_R'],
                params['extrin_calib.extrinsic_T'],
                params['extrin_calib.extR_urdf2Lid'],
            )
            all_positions = np.asarray([msg.position for _, msg in leg_messages])
            all_velocities = np.asarray([msg.velocity for _, msg in leg_messages])
            print(
                'Derived KILVO feet from {} samples: position m range [{:.3f}, {:.3f}], '
                'speed m/s max {:.3f}'.format(
                    len(leg_messages), all_positions.min(), all_positions.max(),
                    np.linalg.norm(all_velocities.reshape(-1, 2, 3), axis=2).max(),
                ),
                flush=True,
            )
            for stamp, msg in leg_messages:
                db.execute(
                    'INSERT INTO messages VALUES (?, 2, ?, ?, ?, NULL)',
                    (stamp, seq, '/kilvo/leg_kinematics', serialize_message(msg)),
                )
                seq += 1
            leg_count = len(leg_messages)
        missing = 0
        if not args.no_images:
            with (recording / 'camera_frame_timestamps.csv').open(newline='') as stream:
                count = 0
                for row in csv.DictReader(stream):
                    if row['camera'] != 'rgb':
                        continue
                    index = count
                    count += 1
                    if index % args.image_stride:
                        continue
                    stamp = int(Decimal(row['simulation_time_s']) * 1_000_000_000)
                    if max_ns is not None and stamp > max_ns:
                        continue
                    path = recording / 'rgb' / f"rgb_{int(row['frame'])}_000000.png"
                    if not path.is_file():
                        missing += 1
                        continue
                    db.execute('INSERT INTO messages VALUES (?, 5, ?, ?, NULL, ?)', (stamp, seq, '/camera/color/image_raw', str(path)))
                    seq += 1
        db.commit()
        db.execute('CREATE INDEX time_order ON messages(stamp, priority, seq)')
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(output), storage_id='mcap'),
                    rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
        for topic in selected:
            writer.create_topic(topics[topic])
        if args.with_leg_kinematics:
            writer.create_topic(rosbag2_py.TopicMetadata(
                id=0, name='/kilvo/leg_kinematics', type='sensor_msgs/msg/JointState',
                serialization_format='cdr'))
        if not args.no_images:
            for topic, typ in [('/camera/color/image_raw', 'sensor_msgs/msg/Image'), ('/camera/color/camera_info', 'sensor_msgs/msg/CameraInfo')]:
                writer.create_topic(rosbag2_py.TopicMetadata(id=0, name=topic, type=typ, serialization_format='cdr'))
        images = 0
        for stamp, topic, raw, image_path in db.execute('SELECT stamp, topic, data, image_path FROM messages ORDER BY stamp, priority, seq'):
            if image_path:
                image = cv2.imread(image_path, cv2.IMREAD_COLOR)
                if image is None or image.shape[:2] != (info.height, info.width):
                    raise ValueError(f'Cannot decode correctly sized image: {image_path}')
                msg = bridge.cv2_to_imgmsg(image, encoding='bgr8')
                msg.header.frame_id = info.header.frame_id
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                info.header.stamp = msg.header.stamp
                writer.write(topic, serialize_message(msg), stamp)
                writer.write('/camera/color/camera_info', serialize_message(info), stamp)
                images += 1
            else:
                writer.write(topic, raw, stamp)
        del writer
        db.close()
    print(f'Wrote {seq} sensor messages including {images} images and {leg_count} derived leg samples to {output}; skipped {missing} missing selected images.')


if __name__ == '__main__':
    main()
