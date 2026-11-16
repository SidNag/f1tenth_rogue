import numpy as np, cv2, yaml, sys, json
def island(d):
    Y=yaml.safe_load(open(f'{d}/map.yaml')); im=cv2.imread(f'{d}/'+Y['image'],-1); r=Y['resolution']
    notfree=(im<250).astype(np.uint8)
    n,lab,st,_=cv2.connectedComponentsWithStats(notfree,connectivity=4)
    H,W=im.shape; best=None
    for i in range(1,n):
        x,y,w,h,a=st[i]
        if x==0 or y==0 or x+w>=W or y+h>=H: continue
        if best is None or a>st[best,4]: best=i
    m=(lab==best).astype(np.uint8)
    c=max(cv2.findContours(m,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0],key=cv2.contourArea)
    (cx,cy),(w,h),ang=cv2.minAreaRect(c)
    poly=cv2.approxPolyDP(c,0.4/r,True)[:,0,:].astype(float); A=[]
    for k in range(len(poly)):
        a=poly[k-1]-poly[k]; b=poly[(k+1)%len(poly)]-poly[k]
        A.append(round(float(np.degrees(np.arccos(a@b/np.linalg.norm(a)/np.linalg.norm(b)))),1))
    # outer corridor boundary: free region (largest free comp) holes... use free pixels within 2.5 m of island
    dist=cv2.distanceTransform((1-m).astype(np.uint8),cv2.DIST_L2,5)*r
    free=(im>250)
    # corridor width estimate: for free pixels adjacent ring, take free region within 3m of island, compute its extent along rect axes
    th=np.radians(ang); pts=np.argwhere(free&(dist<3.0))[:,::-1].astype(float)
    R=np.array([[np.cos(th),np.sin(th)],[-np.sin(th),np.cos(th)]]); Q=(pts-[cx,cy])@R.T
    e=(np.percentile(Q,99.5,0)-np.percentile(Q,0.5,0))*r
    return dict(variant=d,island=f'{max(w,h)*r:.2f} x {min(w,h)*r:.2f}',island_fill=round(cv2.contourArea(c)/(w*h),3),island_corners=A,free_ring_extent=f'{max(e):.2f} x {min(e):.2f}')
for d in sys.argv[1:]: print(json.dumps(island(d)))
