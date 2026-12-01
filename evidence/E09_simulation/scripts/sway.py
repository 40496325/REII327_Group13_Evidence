import numpy as np, math
from ramp import SCurveRamp
g=9.81; dt=1e-3
def accel_from_v(v): return np.gradient(v,dt)
def sim(v,L):
    a=accel_from_v(v); th=0.0; w=0.0; xs=[]
    for ai in a:
        al=-(g/L)*math.sin(th)-ai/L*math.cos(th); w+=al*dt; th+=w*dt; xs.append(L*math.sin(th))
    return np.array(xs)
def resid(v,L,t_end):
    x=sim(v,L); n=int(t_end/dt); return np.max(np.abs(x[n:]))*1000, np.max(np.abs(x[:n]))*1000
def trap(tr,dist=5.0,vmax=1.0):
    tc=dist/vmax - tr; tot=2*tr+tc; t=np.arange(0,tot+6,dt)
    v=np.clip(np.minimum(t/tr,(tot-t)/tr),0,1)*vmax; return v,tot
def scurve(dist=5.0):
    r=SCurveRamp(); vs=[]; pos=0; t=0
    # ramp to 100 then hold until braking needed (simple: hold long enough)
    tgt=100; brake=False; out=[]
    while True:
        # estimated stopping distance
        if not brake and pos >= dist - 0.75: tgt=0; brake=True
        v=r.step(tgt,dt)/100; pos+=v*dt; out.append(v); t+=dt
        if brake and v==0 and len(out)>10: break
    tot=t; out+= [0]*int(6/dt); return np.array(out),tot
def zv(v,L):
    T=2*math.pi*math.sqrt(L/g); n=int(T/2/dt)
    vz=0.5*v+0.5*np.concatenate([np.zeros(n),v[:-n]]); return vz
res={}
for L in (0.4,1.0,1.6):
    T=2*math.pi*math.sqrt(L/g)
    v1,t1=trap(1.0); vs,ts=scurve(); vp,tp=trap(max(1.0,T)); vzv=zv(v1,L); tz=t1+T/2
    res[L]=dict(T=T, trap=resid(v1,L,t1), scurve=resid(vs,L,ts), period=resid(vp,L,tp), zv=resid(vzv,L,tz), times=(t1,ts,tp,tz))
    print(L, round(T,2), {k:(tuple(round(x,1) for x in res[L][k])) for k in ('trap','scurve','period','zv')}, [round(x,2) for x in res[L]['times']])
# sensitivity: designed for 0.4, actual 0.6
Lact=0.6; Td=2*math.pi*math.sqrt(0.4/g)
vp,tp=trap(Td); v1,t1=trap(1.0); vzv=zv(v1,0.4); vs,ts=scurve()
print('mismatch 0.4->0.6: period',round(resid(vp,Lact,tp)[0],1),'zv',round(resid(vzv,Lact,t1+Td/2)[0],1),'trap',round(resid(v1,Lact,t1)[0],1),'scurve',round(resid(vs,Lact,ts)[0],1))
for L in (0.4,1.0,1.6):
  r=res[L]; print('deg', L, {k: round(math.degrees(math.asin(r[k][1]/1000/L)),2) for k in ('trap','scurve','period','zv')}, 'resid deg',{k: round(math.degrees(math.asin(min(1,r[k][0]/1000/L))),2) for k in ('trap','scurve','period','zv')})
