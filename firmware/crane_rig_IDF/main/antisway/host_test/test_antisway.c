// Host test: antisway.c (real source) + trolley speed ramp (1 m/s2) + true pendulum.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "antisway.h"
static float g_hook = 1600; static int g_known = 1;
static bool hook(float *h){ if(!g_known) return false; *h=g_hook; return true; }
static void run(as_shaper_t k, float Lscale, float tend, float t_off, float pct, float *peak, float *res)
{
    antisway_cfg_t c = {.enabled=1,.shaper=k,.accel_max_mm_s2=700,.sway_limit_deg=5,.rope_top_mm=400,.max_height_mm=1600,
        .rope_min_mm=200,.rope_max_mm=2500,.track_hoist=1,.v_max_mm_s=1000,.tick_s=0.01f,.model_damping=0};
    antisway_init(&c, hook);
    antisway_command("SHAPER", k==AS_SHAPER_ZVD?"ZVD":(k==AS_SHAPER_ZV?"ZV":"OFF"), NULL);
    float Lt = antisway_L_m()*Lscale, vr=0, th=0, om=0; *peak=0; *res=0;
    double dt=0.001; int sub=10; float y=0; float mpk=0;
    for (int i=0;i<(int)(tend/dt);i++){
        double t=i*dt;
        if(i%sub==0){ y = antisway_step(t<t_off?pct:0); antisway_model(vr); }
        float tgt=y*10.0f; // mm/s
        float dv=fmaxf(-1000*dt,fminf(1000*dt,tgt-vr)); float a=dv/dt; vr+=dv;
        float al=-(9.81f/Lt)*sinf(th)-(a/1000.0f/Lt)*cosf(th); om+=al*dt; th+=om*dt;
        float d=fabsf(th)*57.2958f; if(d>*peak)*peak=d; if(t>t_off+antisway_delay_s()+2) if(d>*res)*res=d;
    }
    antisway_status_t st; antisway_get_status(&st); mpk=st.angle_peak_deg;
    printf("  shaper=%d Lerr=%+.0f%% peak=%.2f res=%.2f model_peak=%.2f T=%.3f\n",k,(Lscale-1)*100,*peak,*res,mpk,st.T_s);
}
int main(void){
    float p,r;
    for(int k=0;k<3;k++) for(float s=0.5f;s<1.51f;s+=0.25f) run((as_shaper_t)k,s,25,12,100,&p,&r);
    int n; float R=antisway_auto_ramp_s(1000,2.4f,&n); printf("auto ramp %.3f s n=%d T=%.3f\n",R,n,antisway_T_s());
    g_known=0; R=antisway_auto_ramp_s(1000,1.0f,&n); printf("unzeroed auto ramp %.3f n=%d L=%.2f\n",R,n,antisway_L_m());
    g_known=1; g_hook=0; antisway_step(0); printf("hook at ground: L=%.2f T=%.2f\n",antisway_L_m(),antisway_T_s());
    antisway_command("T","2.0","800"); antisway_command("STATUS",NULL,NULL); antisway_command("CLEAR",NULL,NULL);
    return 0;
}
