"""Lidar alignment check: rover square against a wall on one side; fits a line to that wall.
usage on the Pi: python3 wall_fit.py front|left|right|back   (uses /scan_raw, YAW/LX/LY = current URDF values)
Used 2026-12-15 to correct lidar yaw and y offset (PI_SETUP_LOG step 20)."""
import sys, math, rclpy, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
side=sys.argv[1]; centre={"front":0,"left":90,"back":180,"right":-90}[side]
YAW=-0.908; LX,LY=0.015,-0.030   # the values being checked (before the correction)
rclpy.init(); n=Node("wallfit"); S=[]
n.create_subscription(LaserScan,"/scan_raw",lambda m: S.append(m),qos_profile_sensor_data)
while len(S)<20: rclpy.spin_once(n,timeout_sec=0.5)
m=S[-1]; R=np.array([np.array(s.ranges) for s in S]); r=np.nanmedian(np.where(np.isfinite(R),R,np.nan),0)
a=m.angle_min+np.arange(len(r))*m.angle_increment
x=LX+r*np.cos(a+YAW); y=LY+r*np.sin(a+YAW); ang=np.degrees(np.arctan2(y,x))
d=((ang-centre+180)%360)-180; ok=np.isfinite(r)&(np.abs(d)<30)&(r<3.0)&(r>0.12)
P=np.c_[x[ok],y[ok]]
best=None
rng=np.random.default_rng(0)
for _ in range(300):
    i,j=rng.choice(len(P),2,replace=False); v=P[j]-P[i]; L=np.hypot(*v)
    if L<0.1: continue
    nrm=np.array([-v[1],v[0]])/L; dist=np.abs((P-P[i])@nrm); inl=dist<0.02
    if best is None or inl.sum()>best.sum(): best=inl
Q=P[best]; c=Q.mean(0); u,s,vt=np.linalg.svd(Q-c); dirv=vt[0]
wall=math.degrees(math.atan2(dirv[1],dirv[0]))
expect=centre+90
err=((wall-expect+90)%180)-90
normal=np.array([-dirv[1],dirv[0]]); dist=abs(c@normal)
print("side=%s  points %d inliers %d  wall direction %.1f deg (expected %.0f)  -> yaw error %+.1f deg  distance from base_link centre %.3f m"%(side,len(P),best.sum(),wall,expect,err,dist))
