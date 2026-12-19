"""Verify every native encoder interval and check each millisecond phase."""
import json
from collections import Counter
from pathlib import Path
import sys
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

run=Path(sys.argv[1]).resolve()
reader=rb.SequentialReader()
reader.open(rb.StorageOptions(uri=str(run/'bag'),storage_id='mcap'),rb.ConverterOptions('',''))
reader.set_filter(rb.StorageFilter(topics=['/joint_states']))
count=same_q=same_dq=0
phases=Counter()
previous=None
while reader.has_next():
    _,payload,_=reader.read_next()
    m=deserialize_message(payload,JointState)
    t=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
    if previous is not None:
        prev_t,q,dq=previous
        assert t-prev_t==1_000_000, (prev_t,t)
        same_q+=int(m.position==q)
        same_dq+=int(m.velocity==dq)
        phases[(t//1_000_000)%5]+=1
    previous=(t,m.position,m.velocity)
    count+=1
sensor=json.loads((run/'verification.json').read_text())
assert count==sensor['topics']['/joint_states']['count'] and len(phases)==5
assert same_q==same_dq==0
result=dict(samples=count,adjacent_intervals=count-1,all_intervals_ns=1000000,
            consecutive_duplicate_positions=same_q,consecutive_duplicate_velocities=same_dq,
            counts_by_millisecond_modulo_five=phases,independent_physics_telemetry_pairs=sensor['joint_telemetry_samples'])
(run/'postflight/joint_1khz.json').write_text(json.dumps(result,indent=2)+'\n')
print(result,flush=True)
