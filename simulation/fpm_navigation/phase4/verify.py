"""Read every recorded CDR message and compare it to independent run outputs."""
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
import rosbag2_py as bag
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

FRAMES = ('camera_frame','imu_frame','g1_lidar')


def ns(t):
    return t.sec * 10**9 + t.nanosec


def pose(p, q):
    m = np.eye(4)
    m[:3,:3] = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    m[:3,3] = [p.x,p.y,p.z]
    return m


def verify(out, course_mode=None):
    sim = out/'reference'
    if not sim.is_dir():
        sim = Path((out/'run_directory.txt').read_text().strip())
    run = json.loads((sim/'run.json').read_text())
    assert run['policy_executed']
    duration = run['steps'] * run['policy_dt']
    if course_mode:
        assert run['scenario'] == 'course'
        if course_mode == 'smoke':
            assert run['status'] == 'TIME_LIMIT_INCOMPLETE' and abs(duration - 8) < 1e-6
        else:
            assert run['status'] == 'ROUTE_AND_HOLD_COMPLETED_REQUIRES_REVIEW'
            assert run['last_route_state']['phase'] == 'complete'
            assert abs(run['last_route_state']['progress_m'] - 50.) < 1e-6
    else:
        assert run['status'] == 'WALK_AND_HOLD_WINDOW_COMPLETED_REQUIRES_REVIEW'
    with (sim/'tracking.csv').open() as f:
        track = list(csv.DictReader(f))
    assert all(row['done']=='False' for row in track)
    travel = float(track[-1]['x'])-float(track[0]['x'])
    if course_mode:
        assert float(track[-1]['progress_m']) > 0.1
    else:
        assert travel>1
    with np.load(sim/'telemetry.npz') as saved:
        positions = saved['joint_position']
        velocities = saved['joint_velocity']
    telemetry = {round(float(row['time_s'])*1e9):i for i,row in enumerate(track[::5])}
    gt = defaultdict(dict)
    with (sim/'sensor_ground_truth.csv').open() as f:
        for row in csv.DictReader(f):
            assert row['parent']=='world'
            m=np.eye(4)
            m[:3,3]=[float(row[k]) for k in ('x','y','z')]
            m[:3,:3]=Rotation.from_quat([float(row[k]) for k in ('qx','qy','qz','qw')]).as_matrix()
            gt[row['frame']][round(float(row['sim_time_s'])*1e9)] = m
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=__import__('os').environ.get('G1_SMOKE_BAG',str(out/'bag')),storage_id='mcap'),bag.ConverterOptions('',''))
    names={t.name:t.type for t in reader.get_all_topics_and_types()}
    classes={name:get_message(typ) for name,typ in names.items()}
    times, frames = defaultdict(list),defaultdict(set)
    static = {}
    tf_chain_error = gt_error = pos_error = vel_error = 0.
    paired = 0
    depth_fraction, ranges, cloud_sizes = [], [], []
    imu_attitudes = []
    previous_joint = None
    repeated_joint_vectors = 0
    intr = None
    tf_links = {}
    while reader.has_next():
        topic, raw, bagstamp = reader.read_next()
        msg = deserialize_message(raw,classes[topic])
        if topic in ('/tf','/tf_static'):
            t=ns(msg.transforms[0].header.stamp)
            edges={}
            for tr in msg.transforms:
                assert ns(tr.header.stamp)==t
                edges[tr.child_frame_id]=(tr.header.frame_id,pose(tr.transform.translation,tr.transform.rotation))
            if topic=='/tf_static':
                static.update(edges)
            else:
                assert len(edges)==30 and edges['pelvis'][0]=='world'
                tf_links={link:edge[0] for link,edge in edges.items()}
                link='torso_link'
                world=np.eye(4)
                for _ in range(len(edges)):
                    parent, relative=edges[link]
                    world=relative@world
                    if parent=='world': break
                    link=parent
                assert parent=='world'
                tf_chain_error=max(tf_chain_error,float(np.max(abs(world-gt['torso_link'][t]))))
        elif topic=='/clock':
            t=ns(msg.clock)
        else:
            t=ns(msg.header.stamp)
            frames[topic].add(msg.header.frame_id)
            if topic.startswith('/ground_truth/'):
                m=pose(msg.pose.position,msg.pose.orientation)
                gt_error=max(gt_error,float(np.max(abs(m-gt[topic.split('/')[-1]][t]))))
            elif topic=='/imu/data':
                q=msg.orientation
                imu_attitudes.append([q.x,q.y,q.z,q.w])
            elif topic=='/joint_states':
                assert list(msg.name)==run['joint_names'] and len(msg.position)==len(msg.velocity)==29
                assert np.all(np.isfinite(msg.position)) and np.all(np.isfinite(msg.velocity))
                vector=tuple(msg.position)+tuple(msg.velocity)
                repeated_joint_vectors += vector==previous_joint
                previous_joint=vector
                if t in telemetry:
                    i=telemetry[t]
                    pos_error=max(pos_error,float(np.max(abs(positions[i].ravel()-msg.position))))
                    vel_error=max(vel_error,float(np.max(abs(velocities[i].ravel()-msg.velocity))))
                    paired+=1
            elif topic in ('/rgb','/depth'):
                assert (msg.width,msg.height)==(1284,818)
                assert len(msg.data)==msg.step*msg.height
                if topic=='/depth':
                    assert msg.encoding=='32FC1' and not msg.is_bigendian and msg.step==1284*4
                    pixels=np.frombuffer(msg.data,dtype='<f4')[::67]
                    valid=pixels[np.isfinite(pixels)&(pixels>0)]
                    assert valid.size
                    depth_fraction.append(len(valid)/len(pixels))
                    ranges.append((float(valid.min()),float(valid.max())))
                else:
                    assert msg.encoding=='rgb8' and msg.step==1284*3
            elif topic=='/camera_info':
                assert (msg.width,msg.height)==(1284,818)
                cfg=dict(K=list(msg.k),P=list(msg.p),R=list(msg.r),D=list(msg.d),distortion=msg.distortion_model)
                if intr: assert cfg==intr
                intr=cfg
            elif topic=='/point_cloud':
                fields={f.name:f for f in msg.fields}
                assert set(('x','y','z','intensity','timestamp'))<=set(fields)
                f=fields['timestamp']
                assert (f.datatype,f.count,msg.is_bigendian)==(6,2,False)
                ticks=np.ndarray((msg.width*msg.height,),dtype='<u8',buffer=msg.data,offset=f.offset,strides=(msg.point_step,))
                assert ticks.size and ticks[0]>0 and np.all(ticks[1:]>=ticks[:-1])
                assert abs((t-int(ticks[-1]))-100000)<2000 and abs((t-int(ticks[0]))-100000000)<2000
                cloud_sizes.append(len(ticks))
        assert 0 <= bagstamp < (duration+1)*10**9
        times[topic].append(t)
    rates={'/clock':50,'/rgb':30,'/depth':30,'/camera_info':30,'/point_cloud':10,
           '/imu/data':200,'/joint_states':1000,'/tf':200,**{'/ground_truth/'+f:200 for f in FRAMES}}
    assert set(times)==set(rates)|{'/tf_static'}, list(times)
    # Isaac's IMU sensor time is quantized like float32 seconds. Bound its
    # roundoff at the actual timestamp; retain the same missing-sample checks.
    imu_ulp_ns = float(np.spacing(np.float32(duration))) * 1e9 if course_mode else 0.
    stats={}
    for topic,rate in rates.items():
        stamps=np.array(times[topic]);delta=np.diff(stamps)
        assert len(stamps)>1 and np.all(delta>0),topic
        mult=np.rint(delta*rate/1e9).astype(int)
        tolerance = max(2500, imu_ulp_ns + 2) if topic=='/imu/data' else 2500
        assert np.all(abs(delta-mult*1e9/rate)<tolerance) and np.all(mult>=1),topic
        stats[topic]=dict(type=names[topic],count=len(stamps),frames=sorted(frames[topic]),
                          first_ns=int(stamps[0]),last_ns=int(stamps[-1]),
                          hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),missing_inside=int((mult-1).sum()))
    stats['/tf_static']=dict(type=names['/tf_static'],count=len(times['/tf_static']),children=sorted(static))
    assert set(static)==set(FRAMES)
    for name in FRAMES:
        parent,m=static[name]
        assert parent=='torso_link'
        for t in gt[name]:
            gt_error=max(gt_error,float(np.max(abs(gt[parent][t]@m-gt[name][t]))))
    lidar=static['g1_lidar'][1]
    imu_local=np.linalg.inv(lidar)@static['imu_frame'][1]
    assert np.allclose(lidar[:3,3],[.0002835,.00003,.40618],atol=1e-7)
    assert np.allclose(imu_local[:3,3],[.011,.02329,-.04412],atol=1e-7)
    assert np.allclose(imu_local[:3,:3],np.eye(3),atol=1e-7)
    expected_frames={'/rgb':'camera_frame','/depth':'camera_frame','/camera_info':'camera_frame',
                     '/point_cloud':'g1_lidar','/imu/data':'imu_frame','/joint_states':'pelvis',
                     **{'/ground_truth/'+f:'world' for f in FRAMES}}
    assert all(frames[k]=={v} for k,v in expected_frames.items())
    synced=set(times['/rgb'])&set(times['/depth'])&set(times['/camera_info'])
    assert len(synced)==len(times['/rgb'])==len(times['/depth'])==len(times['/camera_info'])
    assert all(stats[k]['missing_inside']==0 for k in rates)
    assert all(times[k]==times['/tf'] for k in ['/ground_truth/'+f for f in FRAMES])
    assert intr and np.allclose(np.array(intr['K']).reshape(3,3),np.array(intr['P']).reshape(3,4)[:,:3])
    assert abs(intr['K'][0] - 1284*1.88/3.76)<1 and abs(intr['K'][4]-818*1.88/2.3953894081)<3
    assert np.allclose([intr['K'][2],intr['K'][5]],[642,409],atol=1)
    if course_mode:
        for topic in rates:
            assert stats[topic]['first_ns'] < 1e9 and stats[topic]['last_ns'] > (duration-.5)*1e9, topic
    assert paired >= (int(duration*9) if course_mode else 240)
    assert max(pos_error,vel_error,tf_chain_error,gt_error)<1e-5
    assert stats['/joint_states']['missing_inside']==0 and repeated_joint_vectors==0
    imu=np.array(times['/imu/data'])
    # Native IMU may start at any physics tick, then gate every five ticks.
    ticks=np.rint(imu/1_000_000).astype(np.int64)
    imu_grid_error=int(np.max(np.abs(imu-ticks*1_000_000)))
    assert imu_grid_error < max(2000, imu_ulp_ns/2 + 2)
    assert np.all(np.diff(ticks)==5)
    from scipy.spatial.transform import Slerp
    gt_times=np.array(sorted(gt['imu_frame']))
    inside=(imu>=gt_times[0]) & (imu<=gt_times[-1])
    assert np.count_nonzero(inside) > .95*len(imu)
    reference=Rotation.from_matrix(np.stack([gt['imu_frame'][t][:3,:3] for t in gt_times]))
    truth=Slerp(gt_times/1e9,reference)(imu[inside]/1e9)
    error=np.degrees((truth.inv()*Rotation.from_quat(imu_attitudes)[inside]).magnitude())
    attitude_error={'unshifted_max_deg':float(error.max()),'unshifted_median_deg':float(np.median(error))}
    summary=dict(repeated_joint_vectors=repeated_joint_vectors,imu_attitude_vs_interpolated_gt_deg=attitude_error,imu_phase_mod_5ms=int(ticks[0]%5),topics=stats, RGBD_common_stamps=len(synced),intrinsics=intr,depth_sampled_valid_min=min(depth_fraction),
                 depth_sampled_range_m=[min(pair[0] for pair in ranges),max(pair[1] for pair in ranges)],
                 lidar_points_min_max=[min(cloud_sizes),max(cloud_sizes)],imu_grid_error_ns=imu_grid_error,
                 gt_csv_rows_per_frame={k:len(v) for k,v in gt.items()}, dynamic_parents=tf_links,
                 gt_static_max_matrix_error=gt_error,tf_torso_max_matrix_error=tf_chain_error,
                 joint_telemetry_samples=paired,joint_position_max_rad=pos_error,joint_velocity_max_rad_s=vel_error,
                 travel_x_m=travel,physics_dt=run['physics_dt'],policy_dt=run['policy_dt'])
    (out/'verification.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('course_mode', nargs='?', choices=('smoke', 'full'))
    args = parser.parse_args()
    verify(args.output, args.course_mode)
