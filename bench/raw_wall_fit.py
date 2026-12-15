"""Fit the nearest flat wall in the RAW lidar frame. Prints wall normal angle and distance from the lidar."""
import sys, math, rclpy, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
face=sys.argv[1]
rclpy.init(); n=Node("rawfit"); S=[]
n.create_subscription(LaserScan,"/scan_raw",lambda m: S.append(m),qos_profile_sensor_data)
while len(S)<20: rclpy.spin_once(n,timeout_sec=0.5)
m=S[-1]; R=np.array([np.array(s.ranges) for s in S]); r=np.nanmedian(np.where(np.isfinite(R),R,np.nan),0)
a=m.angle_min+np.arange(len(r))*m.angle_increment
best=None
for c in np.radians(np.arange(-180,180,2)):
    d=(a-c+math.pi)%(2*math.pi)-math.pi; ok=np.isfinite(r)&(np.abs(d)<math.radians(35))&(r<1.2)&(r>0.1)
    if ok.sum()<40: continue
    P=np.c_[r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok])]; ctr=P.mean(0); u,s,vt=np.linalg.svd(P-ctr)
    dv=vt[0]; nrm=np.array([-dv[1],dv[0]]); nrm=nrm if nrm@ctr>0 else -nrm
    rms=np.sqrt((((P-ctr)@nrm)**2).mean()); dist=abs(ctr@nrm)
    if rms<0.01 and (best is None or dist<best[0]): best=(dist,math.degrees(math.atan2(nrm[1],nrm[0])),rms,ok.sum())
dist,th,rms,k=best
print("%s: nearest flat wall: normal at %.1f deg in lidar frame, %.3f m from lidar, rms %.4f m, %d points"%(face,th,dist,rms,k))
