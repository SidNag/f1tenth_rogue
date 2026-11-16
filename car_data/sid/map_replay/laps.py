import numpy as np
S=np.load('scandesc.npz'); R=np.load('raw.npz'); o=R['odom']; t0=o[0,0]
t=S['t']-t0; D=np.log(S['d'])
v=np.interp(t,o[:,0]-t0,o[:,5]); mv=np.abs(v)>0.5
idx=np.where(mv)[0]
for rt in [35,50,65]:
    i0=np.searchsorted(t,rt); dist=np.abs(D[idx]-D[i0]).mean(1)
    out=[]
    for k in range(5,len(idx)-5):
        if dist[k]==dist[k-5:k+6].min() and dist[k]<0.25 and abs(t[idx[k]]-rt)>5: out.append((round(t[idx[k]],1),round(dist[k],3)))
    print(rt, out)
