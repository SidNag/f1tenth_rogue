import numpy as np
R=np.load('raw.npz'); o=R['odom']; S=np.load('scanfront.npz')
t0=o[0,0]
for a,b in [(40,44),(60,63),(80,83),(100,103),(130,133)]:
    m=(S['t']-t0>a)&(S['t']-t0<b); tt=S['t'][m]-t0; f=S['f'][m]
    ok=np.isfinite(f); p=np.polyfit(tt[ok],f[ok],1)
    i=(o[:,0]-t0>a)&(o[:,0]-t0<b)
    print(a,b,'front range slope m/s',round(p[0],2),'front',np.round(f[ok][[0,-1]],2),'odom v',round(o[i,5].mean(),2),'steer cmd deg', round(np.degrees(np.arctan(o[i,6]*0.34/np.where(abs(o[i,5])>.05,o[i,5],np.nan))).mean(),1))
