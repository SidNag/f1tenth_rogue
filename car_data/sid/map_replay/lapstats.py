import numpy as np
R=np.load('raw.npz'); o=R['odom']; c=R['core']; t0=o[0,0]; t=o[:,0]-t0
x,y=o[:,2],o[:,3]; yu=np.unwrap(o[:,4]); s=np.r_[0,np.cumsum(np.hypot(np.diff(x),np.diff(y)))]
ct=c[:,0]-t0; tach=c[:,4]
def at(a,tt): return np.interp(tt,t,a)
for a,b in [(35,93.3),(50.3,100.3),(100.3,150.3),(93.3,143.9),(50.3,150.3)]:
    m=(t>=a)&(t<=b); bx=np.ptp(x[m]); by=np.ptp(y[m])
    print(f'lap {a}-{b}: dt={b-a:.1f}s odom dist={at(s,b)-at(s,a):.2f} m  dyaw={np.degrees(at(yu,b)-at(yu,a)):.1f} deg  tach={np.interp(b,ct,tach)-np.interp(a,ct,tach):.0f}  bbox {bx:.1f}x{by:.1f} endgap {np.hypot(at(x,b)-at(x,a),at(y,b)-at(y,a)):.2f}')
