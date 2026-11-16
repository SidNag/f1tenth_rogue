import numpy as np, sys
from pathlib import Path
import rosbag2_py
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
ts_=get_typestore(Stores.ROS2_JAZZY)
mdir=Path.home()/'ece484/f1tenth_rogue/f1tenth_ws/src/f1tenth_system/vesc/vesc_msgs/msg'
add={}
for n in ['VescState','VescStateStamped']:
    add.update(get_types_from_msg((mdir/f'{n}.msg').read_text(),f'vesc_msgs/msg/{n}'))
ts_.register(add)
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
types={t.name:t.type for t in r.get_all_topics_and_types()}
odom=[];core=[];joy=[];scant=[]
while r.has_next():
    tp,d,t=r.read_next()
    if tp not in ('/odom','/sensors/core','/joy','/scan'): continue
    m=ts_.deserialize_cdr(d,types[tp])
    if tp=='/odom':
        p=m.pose.pose
        odom.append([t*1e-9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,2*np.arctan2(p.orientation.z,p.orientation.w),m.twist.twist.linear.x,m.twist.twist.angular.z])
    elif tp=='/sensors/core':
        s=m.state
        core.append([t*1e-9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9,s.speed,s.displacement,s.distance_traveled,s.duty_cycle])
    elif tp=='/joy':
        joy.append([t*1e-9]+list(m.axes[:6])+list(m.buttons[:8]))
    else:
        scant.append([t*1e-9,m.header.stamp.sec+m.header.stamp.nanosec*1e-9])
np.savez('raw.npz',odom=np.array(odom),core=np.array(core),joy=np.array(joy),scan=np.array(scant))
print(len(odom),len(core),len(joy),len(scant))
