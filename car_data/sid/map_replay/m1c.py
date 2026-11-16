import numpy as np
S=np.load('scanfront.npz'); t=S['t']
for k in ['f','l','r']:
    f=S[k].copy(); f[(f>25)|(f<0.1)]=np.nan
    df=np.diff(f)/np.diff(t); ok=np.isfinite(df)&(np.abs(df)<3)
    print(k,'median d/dt',np.median(df[ok]),'mean',df[ok].mean(), 'n',ok.sum())
