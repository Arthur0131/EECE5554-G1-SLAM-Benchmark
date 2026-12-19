"""Encoder-only ankle frame positions and velocities relative to the moving Mid-360 IMU."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rosbag2_py as bag
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
run=Path(sys.argv[1]).resolve()
src=next(run.glob('sim62_runs/*/joint_geometry.json')).parent
geom=json.loads((src/'joint_geometry.json').read_text())
imu=json.loads((src/'sensor_extrinsics.json').read_text())['frames']['imu_frame']
joints=json.loads((src/'run.json').read_text())['joint_names']
def stamp(t):return t.sec*10**9+t.nanosec
reader=bag.SequentialReader()
reader.open(bag.StorageOptions(uri=__import__('os').environ.get('G1_SMOKE_BAG',str(run/'bag')),storage_id='mcap'),bag.ConverterOptions('',''))
reader.set_filter(bag.StorageFilter(topics=['/joint_states','/tf']))
ts=[]; qs=[]; vs=[]; references={}
ankles=['left_ankle_roll_link','right_ankle_roll_link']
def tf_pose(edges,child):
 if child=='pelvis':return np.zeros(3),Rotation.identity()
 parent,p,q=edges[child]
 pp,pr=tf_pose(edges,parent)
 return pp+pr.apply(p),pr*q
while reader.has_next():
 topic,data,_=reader.read_next()
 if topic=='/joint_states':
  m=deserialize_message(data,JointState)
  assert list(m.name)==joints
  ts.append(stamp(m.header.stamp));qs.append(m.position);vs.append(m.velocity)
 else:
  m=deserialize_message(data,TFMessage);edges={}
  for tr in m.transforms:
   p=tr.transform.translation;q=tr.transform.rotation
   edges[tr.child_frame_id]=(tr.header.frame_id,[p.x,p.y,p.z],Rotation.from_quat([q.x,q.y,q.z,q.w]))
  pt,rt=tf_pose(edges,'torso_link');pi=pt+rt.apply(imu['xyz']);ri=rt*Rotation.from_quat(imu['xyzw'])
  references[stamp(m.transforms[0].header.stamp)]=np.hstack([ri.inv().apply(tf_pose(edges,n)[0]-pi) for n in ankles])
q=np.asarray(qs);v=np.asarray(vs);ts=np.asarray(ts); assert np.all(np.diff(ts)==1000000)
bychild={g['child']:(joints.index(n),g) for n,g in geom.items()}
zeros=np.zeros((len(q),3))
frames={'pelvis':(zeros,Rotation.identity(),zeros,zeros)}
def solve(link):
 if link not in frames:
  i,g=bychild[link];p,r,vel,omega=solve(g['parent'])
  joint=r*Rotation.from_quat(g['q0'])
  axis=np.eye(3)['XYZ'.index(g['axis'])]
  child=joint*Rotation.from_rotvec(q[:,i,None]*axis)*Rotation.from_quat(g['q1']).inv()
  w=omega+v[:,i,None]*joint.apply(axis)
  a,b=r.apply(g['p0']),child.apply(g['p1'])
  frames[link]=(p+a-b,child,vel+np.cross(omega,a)-np.cross(w,b),w)
 return frames[link]
p,r,v0,w=solve('torso_link')
off=r.apply(imu['xyz']);p=p+off;v0=v0+np.cross(w,off);inv=(r*Rotation.from_quat(imu['xyzw'])).inv()
values=[];positions=[];checks={}
for link in ankles:
 pf,rf,vf,wf=solve(link);d=pf-p;rel=inv.apply(d);speed=inv.apply(vf-v0-np.cross(w,d))
 positions.append(rel);values.extend((rel,speed))
 checks[link+'_velocity_vs_central_diff_rms_m_s']=float(np.sqrt(np.mean((speed[1:-1]-(rel[2:]-rel[:-2])/.002)**2)))
pos=np.hstack(positions);pairs=[(i,references[int(t)]) for i,t in enumerate(ts) if int(t) in references]
assert len(pairs)>len(q)*.18
errors=np.linalg.norm((pos[[i for i,_ in pairs]]-np.array([x for _,x in pairs])).reshape(-1,2,3),axis=2)
checks.update(samples=len(ts),paired_tf=len(pairs),max_tf_difference_m=float(errors.max()),rms_tf_difference_m=float(np.sqrt((errors**2).mean())),frame='imu_frame',point='ankle_roll_link origins',sample_period_s=.001)
dest=run/'foot_kinematics';dest.mkdir(exist_ok=True)
(dest/'verification.json').write_text(json.dumps(checks,indent=2))
assert checks['max_tf_difference_m']<.01,checks
with (dest/'encoder_fk_imu.csv').open('w') as f:
 writer=csv.writer(f);writer.writerow(['stamp_ns']+[f'{side}_{k}' for side in ('left','right') for k in ('x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s')])
 writer.writerows((int(t),*row) for t,row in zip(ts,np.hstack(values)))
print(checks)
