import numpy as np
from scipy.optimize import least_squares
C=np.load('calib.npz'); S=np.load('scanfront.npz'); R=np.load('raw.npz'); o=R['odom']; t0=o[0,0]
tm,w_icp,v_icp,v_od,dcmd,mv=[C[k] for k in ['tm','w_icp','v_icp','v_od','dcmd','mv']]
L=0.34
# speed from front wall approach
f=S['f'].copy(); f[(f>10)|(f<0.5)]=np.nan; st=S['t']
df=-np.diff(f)/np.diff(st); tt=(st[1:]+st[:-1])/2; vo=np.interp(tt,o[:,0],o[:,5]); wo=np.interp(tt,o[:,0],o[:,6])
ok=np.isfinite(df)&(np.abs(vo)>0.9)&(np.abs(df)<3)&(np.abs(wo)<0.15)
print('front-wall approach speed median',np.median(df[ok]),'n',ok.sum(),' odom |v| median',np.median(np.abs(vo[ok])),'ratio',np.median(df[ok])/np.median(np.abs(vo[ok])))
m=mv&(np.abs(w_icp)<3)
def res(p):
    k,d0=p; return w_icp[m]-v_icp[m]*np.tan(k*(dcmd[m]-d0))/L
sol=least_squares(res,[1,0],loss='soft_l1',f_scale=0.1); k,d0=sol.x
print('ICP fit: k=%.3f  delta0=%.2f deg'%(k,np.degrees(d0)))
np.save('fit_icp.npy',sol.x)
