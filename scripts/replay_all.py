import json, time, signal, subprocess, struct, rclpy
from collections import Counter
from functools import partial
from pathlib import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message
from rosbag2_interfaces.srv import Resume
import yaml
folder=Path('postflight/replay_matched')
meta=yaml.safe_load(Path('bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
expected={entry['topic_metadata']['name']:entry['message_count'] for entry in meta['topics_with_message_count']}
received=Counter();stamps={topic:set() for topic in expected}
def on_msg(topic,data):
    sec,ns=struct.unpack_from('<iI',data,8 if topic in ('/tf','/tf_static') else 4)
    received[topic]+=1
    stamps[topic].add(sec*10**9+ns)
rclpy.init();node=rclpy.create_node('full_course_replay_audit')
subs={};player=None
try:
    for entry in meta['topics_with_message_count']:
        t=entry['topic_metadata']['name'];typ=entry['topic_metadata']['type']
        qos=QoSProfile(history=HistoryPolicy.KEEP_ALL,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL if t=='/tf_static' else DurabilityPolicy.VOLATILE)
        subs[t]=node.create_subscription(get_message(typ),t,partial(on_msg,t),qos,raw=True)
    resume=node.create_client(Resume,'/rosbag2_player/resume')
    player=subprocess.Popen(['ros2','bag','play','bag','--rate','0.75','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','15000','--qos-profile-overrides-path',str(folder/'qos.yaml')])
    deadline=time.monotonic()+60
    while not (resume.service_is_ready() and all(sub.get_publisher_count()==1 for sub in subs.values())):
        if player.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Player failed or DDS endpoints did not match')
        rclpy.spin_once(node,timeout_sec=.1)
    print('All 12 DDS subscriptions matched before resume',flush=True)
    future=resume.call_async(Resume.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=10)
    assert future.done() and future.exception() is None
    deadline=time.monotonic()+meta['duration']['nanoseconds']/1e9/.75+100
    last_progress=time.monotonic();exit_at=None
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.02)
        if time.monotonic()-last_progress>45:
            print('Received',sum(received.values()),'of',sum(expected.values()),flush=True);last_progress=time.monotonic()
        if player.poll() is not None:
            if received==expected:break
            if exit_at is None:exit_at=time.monotonic()
            if time.monotonic()-exit_at>12:break
    n_unique={k:len(v) for k,v in stamps.items()}
    result=dict(rate=.75,matched_before_resume=True,history='keep_all',qos='reliable',expected=expected,received=dict(received),unique_header_stamps=n_unique,return_code=player.poll(),passed=player.poll()==0 and received==expected and n_unique==expected)
    (folder/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result,flush=True)
    if not result['passed']:raise RuntimeError('Playback delivery mismatch')
finally:
    if player and player.poll() is None:
        player.send_signal(signal.SIGINT);player.wait(timeout=25)
    node.destroy_node();rclpy.shutdown()
