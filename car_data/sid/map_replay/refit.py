import numpy as np
from scipy.optimize import least_squares
exec(open('integ.py').read().split("a0=43.4/50.4")[0])
a=1.058; k=1.0301; d0=np.radians(-2.25)
print('ICP params at a=1.058', lapstat(a,k,d0))
sol=least_squares(lambda p:[st[0]+360 for st in lapstat(a,k,p[0])],[d0]); d=sol.x[0]
print('d0=%.3f deg'%np.degrees(d), lapstat(a,k,d), 'rad',d)
