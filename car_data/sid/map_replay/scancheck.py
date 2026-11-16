import numpy as np, sys, rosbag2_py
from rosbags.typesys import Stores, get_typestore
ts_=get_typestore(Stores.ROS2_JAZZY)
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri='../bags/map_1351',storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan']))
T=[];F=[];B=[];L=[];Rr=[]
while r.has_next():
    tp,d,t=r.read_next(); m=ts_.deserialize_cdr(d,'sensor_msgs/msg/LaserScan')
    a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment; rg=np.array(m.ranges)
    def med(c,w=0.05):
        s=rg[np.abs(a-c)<w]; s=s[np.isfinite(s)&(s>0.05)]; return np.median(s) if len(s) else np.nan
    T.append(t*1e-9);F.append(med(0));L.append(med(np.pi/2));Rr.append(med(-np.pi/2));B.append(med(np.radians(130)))
print(m.angle_min,m.angle_max,m.range_max,len(m.ranges))
np.savez('scanfront.npz',t=np.array(T),f=np.array(F),l=np.array(L),r=np.array(Rr))
