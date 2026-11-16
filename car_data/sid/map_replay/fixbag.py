import numpy as np, sys, os, rosbag2_py
from rclpy.serialization import serialize_message
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from builtin_interfaces.msg import Time
a,k,d0=[float(v) for v in sys.argv[2:5]]; out=sys.argv[1]; L=0.34
R=np.load('raw.npz'); o=R['odom']
recv=o[:,0]; st=o[:,1]; v_od=o[:,5]; w_od=o[:,6]
with np.errstate(all='ignore'): dcmd=np.where(np.abs(v_od)>0.01,np.arctan(w_od*L/v_od),0.0)
v=-a*v_od; w=v*np.tan(k*(dcmd-d0))/L; w[v_od==0]=0
dt=np.r_[0,np.diff(st)]
yaw=np.zeros_like(v);x=np.zeros_like(v);y=np.zeros_like(v)
for i in range(1,len(v)):
    yaw[i]=yaw[i-1]+w[i]*dt[i]; x[i]=x[i-1]+v[i]*np.cos(yaw[i-1])*dt[i]; y[i]=y[i-1]+v[i]*np.sin(yaw[i-1])*dt[i]
np.savez(out+'_path.npz',t=st,x=x,y=y,yaw=yaw)
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri='../bags/map_1351',storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
types={t.name:t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan','/tf_static']))
wr=rosbag2_py.SequentialWriter()
wr.open(rosbag2_py.StorageOptions(uri=out,storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
for i,(n,tp) in enumerate([('/scan','sensor_msgs/msg/LaserScan'),('/tf_static','tf2_msgs/msg/TFMessage'),('/odom','nav_msgs/msg/Odometry'),('/tf','tf2_msgs/msg/TFMessage')]):
    Q=rosbag2_py._storage.QoS(1 if n=='/tf_static' else 10); Q=Q.reliable(); Q=Q.transient_local() if n=='/tf_static' else Q.durability_volatile(); qos=[Q]
    wr.create_topic(rosbag2_py.TopicMetadata(id=i,name=n,type=tp,serialization_format='cdr',offered_qos_profiles=qos))
# merge: produce generated messages in receive-time order
gen=[]
for i in range(len(v)):
    s=int(st[i]); ns=int(round((st[i]-s)*1e9))
    if ns>=1000000000: s+=1; ns-=1000000000
    qz,qw=np.sin(yaw[i]/2),np.cos(yaw[i]/2)
    od=Odometry(); od.header.stamp=Time(sec=s,nanosec=ns); od.header.frame_id='odom'; od.child_frame_id='base_link'
    od.pose.pose.position.x=float(x[i]); od.pose.pose.position.y=float(y[i]); od.pose.pose.orientation.z=float(qz); od.pose.pose.orientation.w=float(qw)
    od.twist.twist.linear.x=float(v[i]); od.twist.twist.angular.z=float(w[i])
    od.pose.covariance[0]=0.2; od.pose.covariance[7]=0.2; od.pose.covariance[35]=0.4
    tf=TransformStamped(); tf.header=od.header; tf.child_frame_id='base_link'
    tf.transform.translation.x=float(x[i]); tf.transform.translation.y=float(y[i]); tf.transform.rotation.z=float(qz); tf.transform.rotation.w=float(qw)
    tr=int(recv[i]*1e9)
    gen.append((tr,'/odom',serialize_message(od))); gen.append((tr,'/tf',serialize_message(TFMessage(transforms=[tf]))))
gi=0; n=0
while r.has_next():
    tp,d,t=r.read_next()
    while gi<len(gen) and gen[gi][0]<=t: wr.write(gen[gi][1],gen[gi][2],gen[gi][0]); gi+=1
    wr.write(tp,d,t); n+=1
for g in gen[gi:]: wr.write(g[1],g[2],g[0])
del wr
print('wrote',out,'copied',n,'generated',len(gen))
