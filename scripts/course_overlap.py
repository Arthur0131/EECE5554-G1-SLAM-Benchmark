"""Compute the recorded camera/LiDAR overlap metric at 1 Hz along the route."""
import argparse
import csv
import json
import struct
from pathlib import Path

import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

types = {"depth": Image, "camera_info": CameraInfo, "point_cloud": PointCloud2}

def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def array(m,name,dtype):
    f=next(v for v in m.fields if v.name==name)
    assert not m.is_bigendian and m.row_step==m.point_step*m.width
    if name=='timestamp':assert (f.datatype,f.count)==(6,2)
    else:assert (f.datatype,f.count)==(7,1)
    return np.ndarray((m.width*m.height,),dtype=dtype,buffer=m.data,offset=f.offset,strides=(m.point_step,))

def project(xyz,K,depth):
    z=xyz[:,2]; good=np.isfinite(xyz).all(1)&(z>0.05)
    ix=np.flatnonzero(good)
    uv=xyz[ix,:2]/z[ix,None]*[K[0,0],K[1,1]]+[K[0,2],K[1,2]]
    h,w=depth.shape
    mask=(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
    ix=ix[mask];uv=uv[mask];px=uv.astype(int)
    dep=depth[px[:,1],px[:,0]]
    finite=np.isfinite(dep)&(dep>0)
    err=z[ix]-dep; tol=np.maximum(.10,.02*dep)
    matched=finite&(abs(err)<=tol)
    cells=len(set(zip((uv[matched,0]*8/w).astype(int),(uv[matched,1]*6/h).astype(int))))
    stats=dict(in_view=len(ix),comparable=int(finite.sum()),agree=int(matched.sum()),
         behind_visible_surface=int((finite&(err>tol)).sum()),in_front_of_surface=int((finite&(err< -tol)).sum()),
         median_abs_depth_m=float(np.median(abs(err[finite]))) if finite.any() else None,grid_cells_of_48=cells)
    return stats,(uv,matched,z[ix])


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('run', type=Path, help='Closed full-course recording directory')
parser.add_argument('output', type=Path, help='New directory for the CSV and summary')
args = parser.parse_args()
run = args.run.resolve()
dest = args.output.resolve()
dest.mkdir(parents=True, exist_ok=False)
src=next(run.glob('sim62_runs/*/sensor_extrinsics.json')).parent
ext=json.loads((src/'sensor_extrinsics.json').read_text())['frames']
c,l=ext['camera_frame'],ext['g1_lidar']
ci=Rotation.from_quat(c['xyzw']).inv();q=ci*Rotation.from_quat(l['xyzw'])
v=ci.apply(np.array(l['xyz'])-c['xyz'])
track=list(csv.DictReader((src/'tracking.csv').open()))
t=np.array([float(r['time_s']) for r in track])
start=next(float(r['time_s']) for r in track if r['segment'])
arrival=next(float(r['time_s']) for r in track if r['phase']=='complete')
reader=rb.SequentialReader();reader.open(rb.StorageOptions(uri=str(run/'bag'),storage_id='mcap'),rb.ConverterOptions('',''))
reader.set_filter(rb.StorageFilter(topics=['/depth','/camera_info','/point_cloud']))
rows=[]
for tick in range(int(np.ceil(start)),int(np.floor(arrival))+1):
    reader.seek(tick*10**9-150000000); msgs={}
    while reader.has_next() and len(msgs)<3:
        topic,data,bt=reader.read_next()
        if bt>(tick+.3)*1e9:break
        sec,ns=struct.unpack_from('<iI',data,4)
        if abs(sec*10**9+ns-tick*10**9)<=3000:
            k=topic[1:];msgs[k]=deserialize_message(data,types[k])
    dep,info,cloud=[msgs[k] for k in ['depth','camera_info','point_cloud']]
    assert stamp(dep)==stamp(info) and dep.encoding=='32FC1'
    xyz=np.column_stack([array(cloud,k,'<f4') for k in ('x','y','z')])
    xyz=xyz[np.isfinite(xyz).all(1)&(np.linalg.norm(xyz,axis=1)>0)]
    m,_=project(q.apply(xyz)+v,np.array(info.k).reshape(3,3),np.frombuffer(dep.data,dtype='<f4').reshape(dep.height,dep.width))
    seg=track[np.argmin(abs(t-tick))]['segment'] or 'arrival'
    rows.append(dict(time_s=tick,segment=seg,valid_returns=len(xyz),**m))
with (dest/'course_samples.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def summarize(rr):
    count=lambda k:sum(r[k] for r in rr)
    return dict(scans=len(rr),points=count('valid_returns'),in_view=count('in_view'),comparable=count('comparable'),agree=count('agree'),
                in_view_pct=100*count('in_view')/count('valid_returns'),agree_pct=100*count('agree')/max(1,count('comparable')),
                frames_with_30_agreements=sum(r['agree']>=30 for r in rr))
out={'overall':summarize(rows),'segments':{s:summarize([r for r in rows if r['segment']==s]) for s in dict.fromkeys(r['segment'] for r in rows)}}
(dest/'course_summary.json').write_text(json.dumps(out,indent=2));print(out['overall'])
