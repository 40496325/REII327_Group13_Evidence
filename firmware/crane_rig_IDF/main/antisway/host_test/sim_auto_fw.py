import ctypes, math, sys
L=ctypes.CDLL('./libas.so')
class Cfg(ctypes.Structure):
    _fields_=[('enabled',ctypes.c_bool),('shaper',ctypes.c_int),('accel_max_mm_s2',ctypes.c_float),('sway_limit_deg',ctypes.c_float),
    ('rope_top_mm',ctypes.c_float),('max_height_mm',ctypes.c_float),('rope_min_mm',ctypes.c_float),('rope_max_mm',ctypes.c_float),
    ('track_hoist',ctypes.c_bool),('v_max_mm_s',ctypes.c_float),('tick_s',ctypes.c_float),('model_damping',ctypes.c_float)]
HOOK=ctypes.CFUNCTYPE(ctypes.c_bool,ctypes.POINTER(ctypes.c_float))
@HOOK
def hook(p): p[0]=1510.0; return True
for f in ('antisway_step','antisway_T_s','antisway_mean_delay_s','antisway_delay_s','antisway_auto_ramp_s','antisway_L_m'):
    getattr(L,f).restype=ctypes.c_float
L.antisway_step.argtypes=[ctypes.c_float]; L.antisway_auto_ramp_s.argtypes=[ctypes.c_float,ctypes.c_float,ctypes.POINTER(ctypes.c_int)]
def run(shaper,Lerr,dist=18800.0):
    c=Cfg(True,shaper,700,5,400,1600,200,2500,True,1000,0.01,0.0)
    L.antisway_init(ctypes.byref(c),hook)
    n=ctypes.c_int(); v=1000.0; ramp=L.antisway_auto_ramp_s(v,2.4,ctypes.byref(n)); md=L.antisway_mean_delay_s()
    if dist < v*(ramp+md): v=dist/(ramp+md)
    lead=v*md; brake=v*ramp/2+lead
    Lt=L.antisway_L_m()*Lerr
    x=0; vr=0; th=0; om=0; pk=0; tp='ACC'; tps=0; pct=0; t=0; dt=0.001; stopped=0; done=None
    for i in range(int(80/dt)):
        t=i*dt
        if i%50==0:  # 20 Hz frame: auto travel_step
            ts=t-tps; remain=dist-x; vv=0
            if tp=='ACC':
                vv=v*min(1,ts/ramp)
                if ts>=ramp: tp='DEC' if remain<=brake+v*0.05 else 'CRUISE'; tps=t
            elif tp=='CRUISE':
                vv=v
                if remain<=brake+v*0.05: tp='DEC'; tps=t
            elif tp=='DEC':
                vv=v*max(0,1-ts/ramp)
                if ts>=ramp: tp='TAIL'; tps=t
            elif tp=='TAIL':
                vv=0
                if ts>=L.antisway_delay_s()+0.2 and abs(vr)<20: tp='FINE'; tps=t; fine_x=x
            elif tp=='FINE':
                if abs(remain)>30: stopped=0; vv=50 if remain>0 else -50
                elif abs(vr)<20:
                    stopped+=1
                    if stopped>=3 and done is None: done=t
            pct=round(vv*100/1000)
        if i%10==0:
            y=L.antisway_step(float(pct)); tgt=y*10
        dv=max(-1000*dt,min(1000*dt,tgt-vr)); a=dv/dt; vr+=dv; x+=vr*dt
        om+=(-(9.81/Lt)*math.sin(th)-(a/1000/Lt)*math.cos(th))*dt; th+=om*dt; pk=max(pk,abs(th))
        if done and t>done+3: break
    return dict(n=n.value,ramp=round(ramp,2),lead=round(lead),peak=round(math.degrees(pk),2),resid=round(math.degrees(abs(th)),2),
                fine_err=round(fine_x-dist),final=round(x-dist),t_travel=round(done,1) if done else None)
for sh in (0,2):
  for e in (0.75,1.0,1.25):
    print('shaper',sh,'Lerr',e,run(sh,e))
print('short 3 m', run(2,1.0,3000.0))
