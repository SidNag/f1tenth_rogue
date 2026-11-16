import numpy as np
S=np.load('scanfront.npz'); R=np.load('raw.npz'); o=R['odom']
t=S['t']; l=S['l']; r=S['r']
w=np.interp(t,o[:,0],o[:,6]); v=np.interp(t,o[:,0],o[:,5])
m=(np.abs(v)>0.8)&(l<10)&(r<10)
s=l+r
print('l+r percentiles (moving):',np.round(np.percentile(s[m],[5,10,25,50,75,90]),2))
print('r (right) pct',np.round(np.percentile(r[m],[5,25,50,75,95]),2),' l pct',np.round(np.percentile(l[m],[5,25,50,75,95]),2))
h,e=np.histogram(s[m],bins=np.arange(0,8,0.25)); 
for a,b in zip(e,h): print(f'{a:4.2f} {b}')
