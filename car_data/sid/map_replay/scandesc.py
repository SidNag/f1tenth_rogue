import numpy as np, rosbag2_py
from rosbags.typesys import Stores, get_typestore
ts_=get_typestore(Stores.ROS2_JAZZY)
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri='../bags/map_1351',storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan']))
T=[];D=[]
while r.has_next():
    tp,d,t=r.read_next(); m=ts_.deserialize_cdr(d,'sensor_msgs/msg/LaserScan')
    rg=np.array(m.ranges,dtype=float); rg[~np.isfinite(rg)|(rg>12)|(rg<0.05)]=12
    T.append(t*1e-9); D.append(np.median(rg[:1080].reshape(120,9),axis=1))
np.savez('scandesc.npz',t=np.array(T),d=np.array(D,dtype=np.float32))
