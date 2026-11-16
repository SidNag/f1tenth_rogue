import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
R=np.load('raw.npz'); o=R['odom']; c=R['core']; t0=o[0,0]; t=o[:,0]-t0
fig,ax=plt.subplots(1,2,figsize=(14,7))
sc=ax[0].scatter(o[:,2],o[:,3],c=t,s=2,cmap='viridis'); ax[0].set_aspect('equal'); ax[0].set_title('Raw /odom (map_1351), colour = time [s]'); plt.colorbar(sc,ax=ax[0])
for a,b,col in [(50.3,100.3,'r'),(100.3,150.3,'m')]:
    m=(t>=a)&(t<=b); ax[0].plot(o[m,2],o[m,3],col,lw=1,label=f'lap {a}-{b}s')
ax[0].legend(); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
ax[1].plot(t,np.degrees(np.unwrap(o[:,4])),label='odom yaw [deg]'); ax[1].plot(c[:,0]-t0,c[:,2]/10,label='VESC erpm/10'); ax[1].legend(); ax[1].set_xlabel('t [s]'); ax[1].grid()
plt.tight_layout(); plt.savefig('odom_path.png',dpi=110)
mv=c[:,2]>3000; print('erpm moving median',np.median(c[mv,2]),'->',np.median(c[mv,2])/4614,'m/s')
