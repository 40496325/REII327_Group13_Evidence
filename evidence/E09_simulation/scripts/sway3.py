import numpy as np, math
exec(open('sway2.py').read().split("print('match")[0])
import collections
W=collections.defaultdict(lambda:[0,0])
for dist in np.arange(15,19.01,0.25):
    for tag,La in (('m',0.4),('x',0.6)):
        o=run(dist,0.4,La)
        for k,v in o.items():
            W[(k,tag)][0]=max(W[(k,tag)][0],v[0]); W[(k,tag)][1]=max(W[(k,tag)][1],v[1])
for k in ('trap','scurve','period','zv'): print(k, 'matched worst resid/peak', W[(k,'m')], 'L=0.6 worst', W[(k,'x')])
