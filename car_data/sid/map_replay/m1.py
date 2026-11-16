import numpy as np
R=np.load('raw.npz'); o=R['odom']; c=R['core']; j=R['joy']
t0=o[0,0]; t=o[:,0]-t0; x,y,yaw,v,w=o[:,2],o[:,3],o[:,4],o[:,5],o[:,6]
yu=np.unwrap(yaw); ds=np.hypot(np.diff(x),np.diff(y)); s=np.r_[0,np.cumsum(ds)]
print('duration',t[-1],'dist',s[-1],'net yaw deg',np.degrees(yu[-1]-yu[0]))
# moving periods
mv=np.abs(v)>0.05
print('frac moving',mv.mean(),'mean speed moving',v[mv].mean(),'max',v.max(),'min',v.min())
# yaw vs time at intervals
for tt in range(0,int(t[-1]),15):
    i=np.searchsorted(t,tt); print(f't={tt:4d} s={s[i]:6.1f} yaw={np.degrees(yu[i]-yu[0]):8.1f} x={x[i]:6.2f} y={y[i]:6.2f} v={v[i]:.2f}')
# steering implied
with np.errstate(all='ignore'): delta=np.arctan(w*0.34/v)
print('steer deg pct', np.nanpercentile(np.degrees(delta[mv]),[1,5,25,50,75,95,99]))
ct=c[:,0]-t0; erpm=c[:,2]
print('core speed (m/s) pct', np.percentile(-erpm/4614,[1,50,99]))
tach=c[:,4]; print('tach abs counts', tach[-1]-tach[0], 'disp', c[-1,3]-c[0,3])
print('joy axes stats', np.round(j[:,1:7].min(0),2),np.round(j[:,1:7].max(0),2))
