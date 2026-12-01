import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, numpy as np, csv
from PIL import Image
# composite code
ims=[Image.open(f'fig/code_{c}.png') for c in 'abcd']
W=max(i.width for i in ims); 
left=[ims[0],ims[1],ims[2]]; right=[ims[3]]
hL=sum(i.height for i in left); hR=sum(i.height for i in right); H=max(hL,hR)
comp=Image.new('RGB',(2*W+20,H),'white'); y=0
for i in left: comp.paste(i,(0,y)); y+=i.height
comp.paste(ims[3],(W+20,0)); comp.save('fig/fig12_code.png')
# utility plots
fig,ax=plt.subplots(2,3,figsize=(10,5.2)); ax=ax.ravel()
def pl(a,x,y,t,xl,step=False):
    (a.step if step else a.plot)(x,y,'-o' if step else '-',color='#1f4e79',where='mid') if step else a.plot(x,y,color='#1f4e79',lw=2)
    a.set_title(t,fontsize=9); a.set_xlabel(xl,fontsize=8); a.set_ylabel('u',fontsize=8); a.set_ylim(-0.05,1.05); a.grid(alpha=.3); a.tick_params(labelsize=7)
pl(ax[0],[0,300,500,700],[1,0.5,0,0],'Cost','R')
ax[1].plot([1,2,3,4,5],[1,.75,.5,.25,0],'o-',color='#1f4e79'); ax[1].set_title('Risk (L×I class 1–5)',fontsize=9); ax[1].set_xlabel('risk class',fontsize=8); ax[1].set_ylim(-.05,1.05); ax[1].grid(alpha=.3); ax[1].tick_params(labelsize=7)
pl(ax[2],[0,1,4,6],[1,0.6,0,0],'Lead time','weeks')
pl(ax[3],[0,1,4.15,5],[1,1,0,0],'Round-trip time (limit 4.15 ms)','ms'); ax[3].axvline(4.15,color='r',ls='--',lw=1)
pl(ax[4],[0,100,150],[1,0,0],'Residual sway after a move','mm')
pl(ax[5],[0,150,500,700],[0,0,1,1],'3.3 V supply capability (PA bursts ≈115 mA)','mA')
fig.tight_layout(); fig.savefig('fig/fig7_utility.png',dpi=200)
# sequence diagram
rows=list(csv.DictReader(open('/mnt/user-data/uploads/Design-Material/Increment 4/results/i4_bench/20261028_230328/smoke.csv')))
rtt=np.array([float(r['rtt_ms']) for r in rows if r['ack']=='1'])
fig,a=plt.subplots(figsize=(9,5.6)); X={'Dashboard\n(link.py)':0,'Ground station\n(NodeMCU-32S, PTX)':1,'Crane radio\n(nRF24, PRX)':2,'Crane MCU\n(rf_link.c)':3}
for k,x in X.items():
    a.text(x,0.3,k,ha='center',va='bottom',fontsize=9,fontweight='bold',bbox=dict(fc='#e8eef6',ec='#1f4e79'))
    a.plot([x,x],[0,-10.5],color='grey',lw=1,ls='--')
def arr(x0,x1,y,t,c='k',ls='-'):
    a.annotate('',xy=(x1,y),xytext=(x0,y),arrowprops=dict(arrowstyle='->',color=c,ls=ls,lw=1.4)); a.text((x0+x1)/2,y+0.12,t,ha='center',fontsize=7.5,color=c,bbox=dict(fc='white',ec='none',pad=0.5))
arr(0,1,-0.8,'CMD <64 hex>  (USB-CDC 115 200 bit/s), t = 0')
arr(1,2,-1.8,'Table 33 frame 0xA5, 32 B, 164.5 µs on air (attempt 1)')
a.text(2.05,-2.25,'lost (interference) — no ACK',fontsize=7,color='#b00000')
a.text(1.05,-2.75,'ARD 500 µs + 130 µs settling → retry',fontsize=7,color='#b00000')
arr(1,2,-3.4,'retry (ARC = 1): same frame', c='#b00000')
arr(2,3,-4.1,'IRQ/poll: handle_frame() → drive/trolley/magnet')
arr(2,1,-4.9,'hardware ACK + pre-loaded Table 34 (0x81), 32 B',c='#1f7a1f')
arr(3,2,-5.8,'load_ack_payload(): next telemetry pre-loaded (→ 1-frame lag)',c='#1f7a1f',ls='--')
arr(1,0,-6.7,'ACK,1,payload=<hex>,us=<RTT>,arc=<n>',c='#1f7a1f')
a.text(-0.35,-7.6,f'Measured, run 20261028_230328 (200 frames, ch 77, 2 Mbps, PA LOW): RTT mean {rtt.mean():.2f} ms, max {rtt.max():.3f} ms, ARC 0 on all frames.\n'
       'Calculated: command + ACK on air ≈ 0.33 ms; + 2 × 130 µs settling ≈ 0.59 ms; worst case with 5 retries ≈ 4.14 ms (ICD limit 4.15 ms).\n'
       'Next command 50 ms later (20 Hz). No application retry: a missed command is superseded by the next one, never replayed.',fontsize=7.5,va='top')
a.set_xlim(-0.4,3.5); a.set_ylim(-9,1); a.axis('off'); fig.tight_layout(); fig.savefig('fig/fig10_sequence.png',dpi=200)
print(rtt.mean(),rtt.max(),len(rtt))
