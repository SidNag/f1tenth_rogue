import numpy as np, cv2, yaml, os, sys, json, rosbag2_py
from rosbags.typesys import Stores, get_typestore
ts_=get_typestore(Stores.ROS2_JAZZY)
def q2y(q): return 2*np.arctan2(q.z,q.w)
def read_traj(d):
    r=rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=(os.path.join(d,'slam_out') if os.path.exists(os.path.join(d,'slam_out','metadata.yaml')) else os.path.join(d,'slam_out','slam_out_0.mcap')),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
    types={t.name:t.type for t in r.get_all_topics_and_types()}
    pose=[];mo=[];ob=[]
    while r.has_next():
        tp,dd,t=r.read_next(); m=ts_.deserialize_cdr(dd,types[tp])
        if tp=='/pose':
            p=m.pose.pose; pose.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,q2y(p.orientation)])
        elif tp=='/tf':
            for x in m.transforms:
                st=x.header.stamp.sec+x.header.stamp.nanosec*1e-9; tr=x.transform
                row=[st,tr.translation.x,tr.translation.y,q2y(tr.rotation)]
                if x.header.frame_id=='map' and x.child_frame_id=='odom': mo.append(row)
                elif x.header.frame_id=='odom' and x.child_frame_id=='base_link': ob.append(row)
    ob=np.array(ob); mo=np.array(mo)
    # compose map->base_link at odom times using latest map->odom (zero-order hold)
    j=np.clip(np.searchsorted(mo[:,0],ob[:,0])-1,0,len(mo)-1); M=mo[j]
    c,s=np.cos(M[:,3]),np.sin(M[:,3])
    X=M[:,1]+c*ob[:,1]-s*ob[:,2]; Y=M[:,2]+s*ob[:,1]+c*ob[:,2]
    return np.c_[ob[:,0],X,Y], np.array(pose)
def corner_angles(pts,res=0.05,eps=0.5):
    c=np.round(pts/res).astype(np.int32).reshape(-1,1,2)
    hull=cv2.approxPolyDP(c,eps/res,True)[:,0,:].astype(float); A=[]
    for k in range(len(hull)):
        a=hull[k-1]-hull[k]; b=hull[(k+1)%len(hull)]-hull[k]
        A.append(round(float(np.degrees(np.arccos(np.clip(a@b/np.linalg.norm(a)/np.linalg.norm(b),-1,1)))),1))
    return A
def measure(d, laps=((50.3,100.3),(100.3,150.3))):
    out={'variant':os.path.basename(d)}
    tr,pose=read_traj(d); t0=tr[0,0]; t=tr[:,0]
    # bag starts at the same stamp for all variants: use first odom stamp 1794685889.25 approx
    T0=1794685889.25+0.0
    res={}
    for k,(a,b) in enumerate(laps):
        m=(t-T0>=a)&(t-T0<=b); P=tr[m,1:3]
        if len(P)<10: continue
        (cx,cy),(w,h),ang=cv2.minAreaRect(P.astype(np.float32))
        L=np.sum(np.hypot(*np.diff(P,axis=0).T)); gap=float(np.hypot(*(P[-1]-P[0])))
        res[f'lap{k+1}']=dict(rect=f'{max(w,h):.2f} x {min(w,h):.2f}',angle=round(ang,1),length=round(float(L),1),endgap=round(gap,2),corners=corner_angles(P))
    out['traj']=res
    # lap-to-lap consistency: mean distance of lap2 points to lap1 path
    P1=tr[(t-T0>=laps[0][0])&(t-T0<=laps[0][1]),1:3]; P2=tr[(t-T0>=laps[1][0])&(t-T0<=laps[1][1]),1:3]
    if len(P1) and len(P2):
        from scipy.spatial import cKDTree
        out['lap2_to_lap1_mean_dev_m']=round(float(cKDTree(P1).query(P2)[0].mean()),3)
    # all mapping laps + waypoint lap
    m=(t-T0>=43)&(t-T0<=350); P=tr[m,1:3]
    (cx,cy),(w,h),ang=cv2.minAreaRect(P.astype(np.float32)); out['traj_all']=f'{max(w,h):.2f} x {min(w,h):.2f}'
    # walls near trajectory
    Y=yaml.safe_load(open(os.path.join(d,'map.yaml'))); r_=Y['resolution']; ox,oy=Y['origin'][:2]
    im=cv2.imread(os.path.join(d,Y['image']),-1); H=im.shape[0]
    occ=np.argwhere(im<50); wx=ox+occ[:,1]*r_; wy=oy+(H-1-occ[:,0])*r_
    from scipy.spatial import cKDTree
    dd=cKDTree(P).query(np.c_[wx,wy])[0]
    near=(dd<1.3)
    W=np.c_[wx,wy][near].astype(np.float32)
    (cx,cy),(w,h),ang=cv2.minAreaRect(W); out['walls_rect']=f'{max(w,h):.2f} x {min(w,h):.2f}'
    # robust: 1-99 percentile extents in the rect frame
    th=np.radians(ang); R=np.array([[np.cos(th),np.sin(th)],[-np.sin(th),np.cos(th)]]); Q=(W-W.mean(0))@R.T
    e=np.percentile(Q,99.5,axis=0)-np.percentile(Q,0.5,axis=0); out['walls_rect_robust']=f'{max(e):.2f} x {min(e):.2f}'
    out['occ_px_total']=int(len(occ)); out['occ_px_far_from_path(>1.3m)']=int((~near).sum())
    return out, tr
if __name__=='__main__':
    for d in sys.argv[1:]:
        o,_=measure(d); print(json.dumps(o))
