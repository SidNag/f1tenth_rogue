import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
S=np.load('scanfront.npz'); R=np.load('raw.npz'); o=R['odom']; t0=o[0,0]
t=S['t']-t0; f=S['f'].copy(); f[f>30]=np.nan
m=(t>50)&(t<151)
P=np.load('map_1351_fixodom_path.npz'); yaw=np.degrees(np.interp(S['t'],P['t'],P['yaw']))
fig,ax=plt.subplots(2,1,figsize=(14,7),sharex=True); ax[0].plot(t[m],f[m],'.',ms=2); ax[0].set_ylabel('front range m'); ax[0].grid()
ax[1].plot(t[m],yaw[m]); ax[1].grid(); plt.savefig('frontlap.png',dpi=80)
# print local maxima of front range per segment (smoothed)
from scipy.ndimage import median_filter
ff=median_filter(np.nan_to_num(f,nan=0),9)
for a in np.arange(50,151,2.5):
    k=(t>=a)&(t<a+2.5); print(f'{a:6.1f} front max {ff[k].max():5.2f} median {np.median(ff[k]):5.2f}')
