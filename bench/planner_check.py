"""Where did the run spend its time: goals, replans, failures, recoveries, moving vs turning vs stopped."""
import sys, math, re, collections, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1]),rosbag2_py.ConverterOptions("",""))
types={t.name:t.type for t in r.get_all_topics_and_types()}
cmd=[]; plans=[]; logs=collections.Counter(); goals=[]; t0=None; od=[]
while r.has_next():
    topic,data,t=r.read_next(); t=t/1e9; t0=t if t0 is None else t0
    if topic=="/cmd_vel":
        m=deserialize_message(data,get_message(types[topic])); cmd.append((t,m.linear.x,m.angular.z))
    elif topic=="/plan":
        m=deserialize_message(data,get_message(types[topic])); P=np.array([(p.pose.position.x,p.pose.position.y) for p in m.poses]) if m.poses else np.zeros((0,2))
        plans.append((t,len(P),np.hypot(*np.diff(P,axis=0).T).sum() if len(P)>1 else 0, tuple(np.round(P[-1],1)) if len(P) else None))
    elif topic=="/odometry/filtered":
        m=deserialize_message(data,get_message(types[topic])); od.append((t,m.pose.pose.position.x,m.pose.pose.position.y))
    elif topic=="/rosout":
        m=deserialize_message(data,get_message(types[topic])); msg=m.msg
        for k in ["Begin navigating","Goal succeeded","no valid path","Failed to make progress","Received goal preemption","Spin","Wait","collision ahead","Collision Ahead","aborted","Goal was canceled","Robot to approach","timeout","Navigation failed","Exploration stopped","Goal failed","failed to plan","Clearing"]:
            if k.lower() in msg.lower(): logs[k]+=1
        if "Begin navigating" in msg: goals.append((t-t0,msg.split(" to ")[-1]))
dur=(cmd[-1][0]-cmd[0][0]) if cmd else 0
c=np.array(cmd) if cmd else np.zeros((0,3))
mv=(np.abs(c[:,1])>0.01).sum(); turn=((np.abs(c[:,1])<=0.01)&(np.abs(c[:,2])>0.05)).sum(); stop=len(c)-mv-turn
O=np.array(od); dist=np.hypot(*np.diff(O[:,1:],axis=0).T).sum() if len(O)>1 else 0
print("run %.0f s, odometry %.2f m travelled"%(O[-1,0]-O[0,0] if len(O) else 0, dist))
print("cmd_vel %d: moving %d%%, turning on the spot %d%%, zero %d%%"%(len(c),100*mv/max(len(c),1),100*turn/max(len(c),1),100*stop/max(len(c),1)))
print("plans published %d (%.1f per s); distinct goal ends %d"%(len(plans),len(plans)/max(dur,1),len(set(p[3] for p in plans))))
if plans: L=np.array([p[2] for p in plans]); print("plan length m: median %.2f, max %.2f"%(np.median(L),L.max()))
print("goals sent %d:"%len(goals)); [print("   t=%5.1fs -> %s"%g) for g in goals[:15]]
print("log events:",dict(logs))
