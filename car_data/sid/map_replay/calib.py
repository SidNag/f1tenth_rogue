import numpy as np
I=np.load('icp.npy'); R=np.load('raw.npz'); o=R['odom']; t0=o[0,0]
ta,tb,dth,dx,dy,fit=I.T; dt=tb-ta; tm=(ta+tb)/2
w_icp=dth/dt; v_icp=dx/dt
v_od=np.interp(tm,o[:,0],o[:,5]); w_od=np.interp(tm,o[:,0],o[:,6])
with np.errstate(all='ignore'): dcmd=np.where(np.abs(v_od)>0.05,np.arctan(w_od*0.34/v_od),0)
mv=(np.abs(v_od)>0.7)&np.isfinite(dth)&(fit>0.6)
print('n',mv.sum(),'median v_icp',np.median(v_icp[mv]),'median v_odom',np.median(v_od[mv]),'ratio',np.median(v_icp[mv]/v_od[mv]))
print('median lateral',np.median(dy[mv]/dt[mv]))
# true curvature vs commanded steering
kap=w_icp/v_icp
for lo in np.arange(-0.36,0.06,0.04):
    m=mv&(dcmd>=lo)&(dcmd<lo+0.04)
    if m.sum()>5: print(f'cmd {np.degrees(lo+0.02):6.1f} deg n={m.sum():4d} true kappa={np.median(kap[m]):+.3f} 1/m -> eff steer {np.degrees(np.arctan(np.median(kap[m])*0.34)):+.1f} deg ; odom kappa {np.median(w_od[m]/v_od[m]):+.3f}')
# integrate true heading over a lap
for a,b in [(50.3,100.3),(100.3,150.3)]:
    m=(tm-t0>a)&(tm-t0<b)&np.isfinite(dth)
    print('lap',a,b,'icp dyaw deg',np.degrees(dth[m].sum()),'icp dist',np.abs(dx[m]).sum())
np.savez('calib.npz',tm=tm,w_icp=w_icp,v_icp=v_icp,v_od=v_od,dcmd=dcmd,mv=mv)
