"""Map jumps in a run bag: map->odom corrections from slam_toolbox vs. smooth odometry (EKF)."""
import sys, math, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1]),rosbag2_py.ConverterOptions("",""))
types={t.name:t.type for t in r.get_all_topics_and_types()}
mo=[]; od=[]; imu=[]; cmd=[]
while r.has_next():
    topic,data,t=r.read_next()
    if topic=="/tf":
        m=deserialize_message(data,get_message(types[topic]))
        for tr in m.transforms:
            if tr.header.frame_id=="map" and tr.child_frame_id=="odom":
                T=tr.transform; mo.append((t/1e9,T.translation.x,T.translation.y,yaw(T.rotation)))
    elif topic=="/odometry/filtered":
        m=deserialize_message(data,get_message(types[topic])); p=m.pose.pose
        od.append((t/1e9,p.position.x,p.position.y,yaw(p.orientation)))
    elif topic=="/imu/data":
        m=deserialize_message(data,get_message(types[topic])); imu.append((t/1e9,m.angular_velocity.z))
    elif topic=="/cmd_vel":
        m=deserialize_message(data,get_message(types[topic])); cmd.append((t/1e9,m.linear.x,m.angular.z))
mo=np.array(mo); od=np.array(od)
T0=od[0,0] if len(od) else 0
print("== %s: %.0f s, odometry path %.2f m, odometry heading change total %.0f deg"%(sys.argv[1].split("/")[-1], od[-1,0]-od[0,0], np.hypot(*np.diff(od[:,1:3],axis=0).T).sum(), math.degrees(np.abs(np.diff(np.unwrap(od[:,3]))).sum())))
if len(mo)>1:
    d=np.diff(mo[:,1:],axis=0); dyaw=np.degrees(np.abs([wrap(v) for v in d[:,2]])); dxy=np.hypot(d[:,0],d[:,1])
    big=(dyaw>1.0)|(dxy>0.05)
    print("map->odom (slam corrections): %d messages; final offset x %.2f y %.2f yaw %.1f deg"%(len(mo),mo[-1,1],mo[-1,2],math.degrees(mo[-1,3])))
    print("  jumps (>1 deg or >5 cm between messages): %d; largest yaw jump %.1f deg, largest shift %.2f m"%(big.sum(),dyaw.max(),dxy.max()))
    for i in np.where(big)[0][:8]: print("    t=%5.1fs  yaw %+.1f deg  shift %.2f m"%(mo[i+1,0]-T0, math.degrees(wrap(d[i,2])), dxy[i]))
# odometry smoothness: compare EKF yaw step vs gyro
if len(od)>1:
    dy=np.degrees(np.abs([wrap(v) for v in np.diff(od[:,3])])); dt=np.diff(od[:,0])
    print("odometry yaw steps: max %.2f deg per message (%.0f deg/s peak)"%(dy.max(), (dy/np.maximum(dt,1e-3)).max()))
if cmd: c=np.array(cmd); print("cmd_vel: %d msgs, backward %d, max |w| %.2f rad/s"%(len(c),(c[:,1]<-1e-4).sum(),np.abs(c[:,2]).max()))
