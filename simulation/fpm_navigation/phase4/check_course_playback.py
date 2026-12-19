"""Replay one smoke bag and independently count every recorded topic on local DDS."""
import signal
import subprocess
import time
from functools import partial
from collections import Counter
from pathlib import Path
import json

import rclpy
import yaml
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message


def main():
    metadata = yaml.safe_load((Path(__import__('os').environ.get('G1_SMOKE_BAG','bag'))/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    expected = {}
    counts = Counter()
    def count_message(topic_name, raw):
        counts[topic_name] += 1

    rclpy.init()
    node = rclpy.create_node('t9_course_playback_probe')
    for entry in metadata['topics_with_message_count']:
        topic = entry['topic_metadata']['name']
        expected[topic] = entry['message_count']
        qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.RELIABLE)
        if topic == '/tf_static':
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        # Raw delivery avoids decoding full-resolution images twice. The separate
        # verifier checks each decoded CDR payload and its simulation timestamp.
        node.create_subscription(get_message(entry['topic_metadata']['type']), topic,
                                 partial(count_message, topic), qos, raw=True)
    player = subprocess.Popen(['ros2','bag','play',__import__('os').environ.get('G1_SMOKE_BAG','bag'),'--rate','0.2','--delay','3',
                               '--disable-keyboard-controls','--wait-for-all-acked','8000',
                               '--qos-profile-overrides-path',str(Path(__file__).with_name('qos.yaml'))])
    try:
        end = time.monotonic() + 120
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
            if player.poll() is not None and counts == expected:
                break
        if player.poll() is None:
            raise TimeoutError('Playback did not finish')
        result = dict(rate=0.2, qos='reliable', expected=expected, received=dict(counts),
                      return_code=player.returncode)
        Path('reliable_playback.json').write_text(json.dumps(result,indent=2)+'\n')
        if player.returncode or counts != expected:
            raise RuntimeError(f'Playback counts differ: {result}')
        print('Verified every message over local DDS:', counts)
    finally:
        if player.poll() is None:
            player.send_signal(signal.SIGINT)
            try:
                player.wait(timeout=8)
            except subprocess.TimeoutExpired:
                player.kill()
                player.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
