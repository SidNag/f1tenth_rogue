import sys, numpy as np, rosbag2_py, math
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseWithCovarianceStamped
from ackermann_msgs.msg import AckermannDriveStamped
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=('mcap' if sys.argv[1].endswith('.mcap') else 'sqlite3')), rosbag2_py.ConverterOptions('cdr','cdr'))
A=[]; D=[]
while r.has_next():
    tp, data, _ = r.read_next()
    if tp=='/amcl_pose':
        m=deserialize_message(data,PoseWithCovarianceStamped); q=m.pose.pose.orientation
        A.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9, m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2*(q.w*q.z),1-2*q.z*q.z)))
    elif tp=='/drive':
        m=deserialize_message(data,AckermannDriveStamped); D.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9, m.drive.speed, m.drive.steering_angle))
A=np.array(A); D=np.array(D)
P=np.loadtxt(sys.argv[2],delimiter=',',skiprows=1)
print(f"amcl poses {len(A)}, drive msgs {len(D)}")
ex=[]
for t,x,y,th in A:
    i=np.searchsorted(P[:,0],t); i=min(i,len(P)-1); ex.append((t-P[0,0], math.hypot(x-P[i,1],y-P[i,2]), (th-P[i,3]+np.pi)%(2*np.pi)-np.pi))
ex=np.array(ex)
for row in ex[::max(1,len(ex)//12)]: print(f"t={row[0]:6.1f}s  pos err {row[1]:.2f} m  yaw err {math.degrees(row[2]):5.1f} deg")
print(f"pos err median {np.median(ex[:,1]):.2f} p90 {np.percentile(ex[:,1],90):.2f} max {ex[:,1].max():.2f}")
if len(D): print(f"drive speed: min {D[:,1].min():.2f} max {D[:,1].max():.2f}, frac nonzero {np.mean(D[:,1]>0):.2f}; steer range {D[:,2].min():.3f}..{D[:,2].max():.3f}")
# cross/along track decomposition w.r.t. SLAM heading
ct=[];at=[]
for t,x,y,th in A:
    i=min(np.searchsorted(P[:,0],t),len(P)-1); dx,dy=x-P[i,1],y-P[i,2]; h=P[i,3]
    at.append(math.cos(h)*dx+math.sin(h)*dy); ct.append(-math.sin(h)*dx+math.cos(h)*dy)
ct=np.abs(ct); at=np.array(at)
print(f"cross-track |err| median {np.median(ct):.2f} p90 {np.percentile(ct,90):.2f} max {ct.max():.2f}; along-track err median {np.median(at):.2f} min {at.min():.2f} max {at.max():.2f}")
