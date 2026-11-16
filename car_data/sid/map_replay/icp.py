import numpy as np, rosbag2_py
from scipy.spatial import cKDTree
from rosbags.typesys import Stores, get_typestore
ts_=get_typestore(Stores.ROS2_JAZZY)
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri='../bags/map_1351',storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan']))
T=[];P=[]
k=0
while r.has_next():
    tp,d,t=r.read_next(); k+=1
    if k%4: continue   # 10 Hz
    m=ts_.deserialize_cdr(d,'sensor_msgs/msg/LaserScan')
    rg=np.array(m.ranges,dtype=float); a=m.angle_min+np.arange(len(rg))*m.angle_increment
    ok=np.isfinite(rg)&(rg>0.1)&(rg<10)
    pts=np.c_[rg[ok]*np.cos(a[ok]),rg[ok]*np.sin(a[ok])][::2]
    T.append(t*1e-9);P.append(pts)
def icp(A,B,it=30):
    # find R,t s.t. R*A+t ~ B  (A=new scan, B=old scan) -> pose of new in old frame
    tree=cKDTree(B); R=np.eye(2); tr=np.zeros(2)
    for i in range(it):
        Ai=A@R.T+tr; dd,ii=tree.query(Ai); th=max(0.3 if i<10 else 0.1, 0); mk=dd<th
        if mk.sum()<30: return None
        a=Ai[mk]; b=B[ii[mk]]; ma=a.mean(0); mb=b.mean(0)
        H=(a-ma).T@(b-mb); U,S,Vt=np.linalg.svd(H); Ri=Vt.T@U.T
        if np.linalg.det(Ri)<0: Vt[1]*=-1; Ri=Vt.T@U.T
        ti=mb-Ri@ma; R=Ri@R; tr=Ri@tr+ti
    return np.arctan2(R[1,0],R[0,0]),tr[0],tr[1],mk.mean()
out=[]
for i in range(1,len(P)):
    res=icp(P[i],P[i-1])
    out.append([T[i-1],T[i]]+(list(res) if res else [np.nan]*4))
np.save('icp.npy',np.array(out)); print(len(out))
