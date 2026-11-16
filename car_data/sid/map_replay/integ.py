import numpy as np
from scipy.optimize import least_squares
R=np.load('raw.npz'); o=R['odom']; t0=o[0,0]; t=o[:,0]-t0; L=0.34
v_od=o[:,5]; w_od=o[:,6]
with np.errstate(all='ignore'): dcmd=np.where(np.abs(v_od)>0.01,np.arctan(w_od*L/v_od),0.0)
def integ(a,k,d0):
    v=-a*v_od; w=v*np.tan(k*(dcmd-d0))/L; w[v_od==0]=0
    dt=np.r_[0,np.diff(t)]; yaw=np.cumsum(w*dt)
    x=np.cumsum(v*np.cos(yaw)*dt); y=np.cumsum(v*np.sin(yaw)*dt); s=np.cumsum(np.abs(v)*dt)
    return x,y,yaw,s,v,w
laps=[(50.3,100.3),(100.3,150.3)]
def lapstat(a,k,d0):
    x,y,yaw,s,_,_=integ(a,k,d0); out=[]
    for A,B in laps:
        i,j=np.searchsorted(t,[A,B]); out.append((np.degrees(yaw[j]-yaw[i]),s[j]-s[i],np.hypot(x[j]-x[i],y[j]-y[i])))
    return out
a0=43.4/50.4
k,d0=np.load('fit_icp.npy'); print('ICP params',k,np.degrees(d0),lapstat(a0,k,d0))
# fit k with d0 fixed to close 360
sol=least_squares(lambda p:[st[0]+360 for st in lapstat(a0,p[0],d0)],[k]); k2=sol.x[0]
print('closure k=%.3f d0=%.2f'%(k2,np.degrees(d0)),lapstat(a0,k2,d0))
# alternatively fit d0 with k fixed
sol=least_squares(lambda p:[st[0]+360 for st in lapstat(a0,k,p[0])],[d0]); d02=sol.x[0]
print('closure k=%.3f d0=%.2f'%(k,np.degrees(d02)),lapstat(a0,k,d02))
np.save('params.npy',[a0,k,d02])
