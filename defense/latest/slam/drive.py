"""Scripted exploration for the dedicated, isolated Gazebo rooms_narrow simulation only."""
import os,math,time,rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
assert os.getenv('ROS_LOCALHOST_ONLY')=='1' and os.getenv('ROS_DOMAIN_ID')=='64'
rclpy.init()
n=rclpy.create_node('survey_route')
p=n.create_publisher(Twist,'/cmd_vel',1)
state={}
def odom(m):
 a=m.pose.pose
 state.update(x=a.position.x,y=a.position.y,yaw=2*math.atan2(a.orientation.z,a.orientation.w),t=time.monotonic())
def scan(m):
 state.update(clear=min((d for d in m.ranges if math.isfinite(d)),default=0),ts=time.monotonic())
n.create_subscription(Odometry,'/odom',odom,qos)
n.create_subscription(LaserScan,'/scan',scan,qos)
route=[(-2.95,1.15),(-2.95,-3.3),(-2.95,1.15),(-.53,1.15),(-.53,2.),(1.8,2.),(3.85,2.14),(1.8,2.14),(1.8,-1.15),(-.25,-1.4),(1.8,-2.4),(3.12,-2.32),(3.35,-.72),(3.10,-2.32),(1.8,-2.4),(1.8,2.04),(-.53,2.04),(-.53,1.15),(-4,1.15)]
try:
 for i,(x,y) in enumerate(route):
  start=time.monotonic()
  while rclpy.ok():
   for _ in range(10): rclpy.spin_once(n,timeout_sec=.004)
   time.sleep(.025)
   if time.monotonic()-start>60: raise RuntimeError(state)
   if time.monotonic()-min(state.get('t',0),state.get('ts',0))>.8:
    p.publish(Twist());continue
   if state['clear']<.29: raise RuntimeError(state)
   dx,dy=x-state['x'],y-state['y']
   d=math.hypot(dx,dy)
   if d<.04: break
   a=math.atan2(dy,dx)-state['yaw']
   v=min(.28,d*1.7)
   cmd=Twist()
   cmd.linear.x=v*math.cos(a)
   cmd.linear.y=v*math.sin(a)
   p.publish(cmd)
  p.publish(Twist())
  print(i,x,y,state,flush=True)
  time.sleep(.3)
finally:
 if rclpy.ok():
  for _ in range(4): p.publish(Twist());time.sleep(.1)
  n.destroy_node();rclpy.shutdown()
