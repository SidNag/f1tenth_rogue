import numpy as np, cv2, yaml, sys, os, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.path.insert(0,'.'); from measure2 import read_traj
ds=sys.argv[2:]; fig,ax=plt.subplots(1,len(ds),figsize=(7*len(ds),7))
ax=np.atleast_1d(ax)
for a,d in zip(ax,ds):
    Y=yaml.safe_load(open(f'{d}/map.yaml')); im=cv2.imread(f'{d}/'+Y['image'],-1); r=Y['resolution']; ox,oy=Y['origin'][:2]
    a.imshow(im,cmap='gray',extent=[ox,ox+im.shape[1]*r,oy,oy+im.shape[0]*r])
    try:
        tr,_=read_traj(d); T0=1794685889.25; m=(tr[:,0]-T0>43)&(tr[:,0]-T0<350); a.plot(tr[m,1],tr[m,2],'r-',lw=0.6)
    except Exception as e: print(e)
    a.set_title(d); a.grid(alpha=.3)
plt.tight_layout(); plt.savefig(sys.argv[1],dpi=90)
