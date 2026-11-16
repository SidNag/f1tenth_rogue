import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
P=np.load('map_1351_fixodom_path.npz'); t=P['t']-P['t'][0]
fig,ax=plt.subplots(figsize=(13,7))
sc=ax.scatter(P['x'],P['y'],c=t,s=2); plt.colorbar(sc,label='t [s]')
# reference centerline rectangle aligned to first straight is unknown -> draw 17.4x4.3 box at path bbox centre of lap 2
m=(t>50.3)&(t<100.3); cx=(P['x'][m].max()+P['x'][m].min())/2; cy=(P['y'][m].max()+P['y'][m].min())/2
print('lap bbox',np.ptp(P['x'][m]),np.ptp(P['y'][m]))
ax.set_aspect('equal'); ax.grid(); ax.set_title('Corrected odometry (v=+0.861*erpm/4614, delta=1.03*(cmd+1.98deg), L=0.34)')
plt.tight_layout(); plt.savefig('odom_fixed_path.png',dpi=110)
