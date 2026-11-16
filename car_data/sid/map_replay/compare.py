import numpy as np, cv2, yaml, json, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import sys; sys.path.insert(0,'.')
from island import island
V=[('orig_map','Original car map (maps/track)'),('orig_strict','Orig bag + strict params'),('fix_default','Fixed odom v1 (43 m/lap) + default'),('fix2_default','Fixed odom v2 (53 m/lap) + default  [BEST]')]
fig,ax=plt.subplots(1,4,figsize=(26,7.5))
for a,(d,title) in zip(ax,V):
    Y=yaml.safe_load(open(f'{d}/map.yaml')); im=cv2.imread(f'{d}/'+Y['image'],-1); r=Y['resolution']; ox,oy=Y['origin'][:2]; H=im.shape[0]
    a.imshow(im,cmap='gray',extent=[ox,ox+im.shape[1]*r,oy,oy+H*r])
    try:
        s=island(d)
        # overlay island rect
        notfree=(im<250).astype(np.uint8); n,lab,st,_=cv2.connectedComponentsWithStats(notfree,connectivity=4)
        W=im.shape[1]; best=max([i for i in range(1,n) if not(st[i,0]==0 or st[i,1]==0 or st[i,0]+st[i,2]>=W or st[i,1]+st[i,3]>=H)],key=lambda i:st[i,4])
        c=max(cv2.findContours((lab==best).astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0],key=cv2.contourArea)
        b=cv2.boxPoints(cv2.minAreaRect(c)); bx=ox+b[:,0]*r; by=oy+(H-b[:,1])*r
        a.fill(bx,by,fill=False,ec='lime',lw=1.5)
        txt=f"island rect {s['island']} m\nfill {s['island_fill']}  corners {s['island_corners'][:6]}"
    except Exception as e: txt=str(e)
    a.set_title(title+'\n'+txt,fontsize=10); a.set_xlabel('m')
fig.suptitle('map_1351 rebuilds vs reference: inner island 18.9 x 5.8 m (corridor ~1.6 m measured by lidar)',fontsize=13)
plt.tight_layout(); plt.savefig('comparison.png',dpi=90)
