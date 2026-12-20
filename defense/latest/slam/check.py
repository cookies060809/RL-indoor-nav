"""Compare Nav2's live reloaded map against the saved trinary PGM and project one stationary scan."""
import json,os,math,time,hashlib
from pathlib import Path
import yaml,cv2,numpy as np,rclpy,tf2_ros
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rclpy.time import Time
root=Path(__file__).resolve().parent
yaml_path=root/'maps/rooms_slam.yaml'
meta=yaml.safe_load(yaml_path.read_text())
pic=yaml_path.parent/meta['image']
im=cv2.imread(str(pic),0)[::-1,:]
occ=(255.-im)/255.
expect=np.where(occ>meta['occupied_thresh'],100,np.where(occ<meta['free_thresh'],0,-1))
rclpy.init()
n=rclpy.create_node('map_check')
b=tf2_ros.Buffer()
tfl=tf2_ros.TransformListener(b,n)
cache={}
n.create_subscription(OccupancyGrid,'/map',lambda m:cache.update(grid=m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(LaserScan,'/scan',lambda m:cache.update(scan=m),qos_profile_sensor_data)
start=time.monotonic()
while time.monotonic()-start<12:
 rclpy.spin_once(n,timeout_sec=.1)
 if len(cache)==2 and b.can_transform('map',cache['scan'].header.frame_id,Time()) and b.can_transform('map','base_footprint',Time()):break
def pose(frame):
 t=b.lookup_transform('map',frame,Time()).transform
 q=t.rotation
 return (t.translation.x,t.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
g=cache['grid']
m=g.info
s=cache['scan']
array=np.array(g.data).reshape(m.height,m.width)
assert array.shape==im.shape and g.header.frame_id=='map'
assert np.allclose([m.origin.position.x,m.origin.position.y,0],meta['origin'],atol=1e-5) and np.isclose(m.resolution,meta['resolution']) and abs(m.origin.orientation.w-1)<1e-6 and not meta['negate']
diff=int(np.count_nonzero(array!=expect))
assert diff==0
assert int((array==-1).sum())==int((im==205).sum())>0
x,y,a=pose(s.header.frame_id)
r=np.array(s.ranges)
theta=a+s.angle_min+np.arange(len(r))*s.angle_increment
valid=np.isfinite(r)&(r>=s.range_min)&(r<s.range_max)
r,theta=r[valid],theta[valid]
u=np.floor((x+r*np.cos(theta)-m.origin.position.x)/m.resolution).astype(int)
v=np.floor((y+r*np.sin(theta)-m.origin.position.y)/m.resolution).astype(int)
inside=(u>=0)&(u<m.width)&(v>=0)&(v<m.height)
dt=cv2.distanceTransform((array!=100).astype(np.uint8),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)*m.resolution
d=dt[v[inside],u[inside]]
report=dict(pgm_sha256=hashlib.sha256(pic.read_bytes()).hexdigest(),width=m.width,height=m.height,resolution_m=meta['resolution'],origin=meta['origin'],cells=array.size,mismatched_cells=diff,free=int((array==0).sum()),unknown=int((array==-1).sum()),occupied=int((array==100).sum()),base_pose_map=pose('base_footprint'),scan_frame=s.header.frame_id,valid_beams=len(r),inside_map=len(d),within_0_09m=int((d<=.090001).sum()),median_nearest_occupied_cell_m=float(np.median(d)),p95_m=float(np.percentile(d,95)))
print(report)
(root/'reload.json').write_text(json.dumps(report,indent=2))
n.destroy_node()
rclpy.shutdown()
