import numpy as np, math
exec(open('sway.py').read().split('res={}')[0])
def run(dist, Ld, La):
    T=2*math.pi*math.sqrt(Ld/g)
    v1,t1=trap(1.0,dist); vs,ts=scurve(dist); n=math.ceil(1.0/T-1e-3); vp,tp=trap(n*T,dist); vz=zv(v1,Ld); tz=t1+T/2
    out={}
    for k,(v,t) in dict(trap=(v1,t1),scurve=(vs,ts),period=(vp,tp),zv=(vz,tz)).items():
        r,pk=resid(v,La,t); out[k]=(round(r,1),round(math.degrees(math.asin(pk/1000/La)),1),round(t,2))
    return out
print('match 18.8 m', run(18.8,0.4,0.4))
print('mismatch L=0.6', run(18.8,0.4,0.6))
print('5 m', run(5,0.4,0.4))
# period matched with n=2 peak angle
T=2*math.pi*math.sqrt(0.4/g); vp,tp=trap(2*T,18.8); r,pk=resid(vp,0.4,tp); print('n=2', round(r,1), round(math.degrees(math.asin(pk/400)),2), round(tp,2))
