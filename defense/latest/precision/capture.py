"""Sample live Gazebo images, RViz display and latest ROS telemetry. No velocity publisher."""
import os,csv,json,time,math,sys
from pathlib import Path
import rclpy,tf2_ros,cv2,numpy as np
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.time import Time
from sensor_msgs.msg import Image,LaserScan
from nav_msgs.msg import OccupancyGrid,Odometry
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped,Twist
from PIL import ImageGrab
out=Path(__file__).resolve().parent/'clips'/sys.argv[1]
out.mkdir(parents=True)
rclpy.init()
n=rclpy.create_node('live_capture')
b=tf2_ros.Buffer()
lis=tf2_ros.TransformListener(b,n)
cache={}
def sub(cls,topic,key,extract=lambda m:m):
 n.create_subscription(cls,topic,lambda m:cache.update({key:extract(m)}),qos)
sub(String,'/navigation/status','nav',lambda m:json.loads(m.data))
sub(String,'/safety/status','safe',lambda m:json.loads(m.data))
sub(OccupancyGrid,'/bev_grid','bev')
sub(LaserScan,'/scan','scan')
sub(PoseStamped,'/local_goal','local',lambda m:m.pose.position)
sub(Twist,'/cmd_vel','cmd')
sub(Odometry,'/odom','odom')
sub(Odometry,'/obstacle/odom','ob')
motion=open(out/'motion.csv','w',newline='')
log=csv.writer(motion)
log.writerow('odom_s x y obs_s obs_x obs_y separation safety count cmd_v cmd_w nav'.split())
def log_motion(msg):
 ob=cache.get('ob')
 pos=msg.pose.pose.position
 op=ob and ob.pose.pose.position
 safe=cache.get('safe',{})
 cmd=cache.get('cmd')
 log.writerow([stamp(msg),pos.x,pos.y,ob and stamp(ob),op and op.x,op and op.y,op and math.hypot(pos.x-op.x,pos.y-op.y),safe.get('reason'),safe.get('interventions'),cmd and cmd.linear.x,cmd and cmd.angular.z,cache.get('nav',{}).get('reason')])
 motion.flush()
n.create_subscription(Odometry,'/odom',log_motion,qos)
f=open(out/'samples.csv','w',newline='')
w=csv.writer(f)
w.writerow('frame sim_s map_x map_y local_x local_y status remaining_m lookahead_m v_rl w_rl v_cmd w_cmd safety count bev_sim_s'.split())
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1.e-9
i=0
def capture(m):
 global i
 a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,-1)
 if m.encoding=='rgb8':a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
 elif m.encoding!='bgr8':raise ValueError(m.encoding)
 rv=ImageGrab.grab(xdisplay=':84')
 cv2.imwrite(str(out/('cam%04d.jpg'%i)),a,[cv2.IMWRITE_JPEG_QUALITY,97])
 cv2.imwrite(str(out/('rv%04d.png'%i)),cv2.cvtColor(np.asarray(rv),cv2.COLOR_RGB2BGR),[cv2.IMWRITE_PNG_COMPRESSION,1])
 try:pos=b.lookup_transform('map','base_footprint',Time()).transform.translation
 except tf2_ros.TransformException:pos=None
 nav=cache.get('nav',{})
 safe=cache.get('safe',{})
 goal=cache.get('local')
 cmd=cache.get('cmd')
 g=cache.get('bev')
 w.writerow([i,round(stamp(m),4),pos and pos.x,pos and pos.y,goal and goal.x,goal and goal.y,nav.get('reason'),nav.get('final_distance'),nav.get('lookahead'),safe.get('v_target'),safe.get('w_target'),cmd and cmd.linear.x,cmd and cmd.angular.z,safe.get('reason'),safe.get('interventions'),g and stamp(g)])
 f.flush()
 if g and i%3==0:
  s=cache['scan']
  np.savez(out/('local%04d.npz'%i),grid=np.array(g.data).reshape(g.info.height,g.info.width),resolution=g.info.resolution,scan=s.ranges,scan_frame=s.header.frame_id,angle0=s.angle_min,da=s.angle_increment,scan_s=stamp(s),bev_s=stamp(g))
 if i%25==0:print(i,stamp(m),nav.get('reason'),nav.get('final_distance'),safe.get('reason'),bool(g),flush=True)
 i+=1
n.create_subscription(Image,os.environ.get('CAM','/camera/image_raw'),capture,qos)
start=time.monotonic()
try:
 while rclpy.ok() and time.monotonic()-start<140 and not (out/'stop').exists():rclpy.spin_once(n,timeout_sec=.3)
finally:f.close();motion.close()
