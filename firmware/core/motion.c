#include "motion.h"
#include <math.h>

static bool feasible(const Settings *s, int i, double d, uint32_t ms)
{
    const AttAxisConfig *a=&s->control.axis[i];
    double t=ms*.001;
    if (ms<10 || ms>60000 || ms%10) return false;
    double v=1.5*d/t, acc=6*d/(t*t);
    /* Allow for 0.1 degree quantization of consecutive commands. */
    return v<=a->speed_dps && v+.1/.01<=s->rpm[i]*6. &&
           acc<=a->accel_dps2 && v*.01+.1<=a->step_deg;
}

bool motion_allowed(const Settings *s, Mode mode)
{
    if (s->start_side!=1 && s->start_side!=-1) return false;
    for (int i=0;i<2;++i) {
        const AttAxisConfig *a=&s->control.axis[i];
        if ((s->sign[i]!=1 && s->sign[i]!=-1) || !s->rpm[i] || s->rpm[i]>1000 ||
            a->speed_dps>s->rpm[i]*6. || a->following_deg<=0 ||
            a->step_deg<.1 || a->min_deg>-.1 || a->max_deg<.1 ||
            a->min_deg < -1800000 || a->max_deg>1800000) return false;
        if (mode==HOLD || mode==TRACK) {
            if (!(a->kp>0) || !(a->motor_per_imu>0)) return false;
            continue;
        }
        double d=(mode==SCAN ? (i ? 25 : 120) : mode==ENDURANCE ? (i ? 10 : 30) : 360);
        if (a->min_deg>-d-.5 || a->max_deg<d+.5) return false;
        if (mode==ROTATE) {
            if (!feasible(s,i,d,8000)) return false;
        } else if (!feasible(s,i,d,2000)) return false;
        if (mode==ENDURANCE && !feasible(s,i,2*d,1500)) return false;
    }
    return mode!=SCAN || (feasible(s,0,240,s->segment_ms[0]) &&
           feasible(s,1,50,s->segment_ms[1]) && feasible(s,0,240,s->segment_ms[2]));
}

static void corner(Mode mode, int side, int index, double dst[2])
{
    static const int x[]={-1,1,1,-1}, y[]={1,1,-1,-1};
    if (mode==ROTATE) {
        dst[0]=360*side;
        dst[1]=360;
        return;
    }
    dst[0]=side*x[index%4]*(mode==SCAN ? 120 : 30);
    dst[1]=y[index%4]*(mode==SCAN ? 25 : -10);
}

bool motion_tick(Motion *m, Mode mode, const Settings *s, const AttFeedback *f,
                 uint32_t ms, uint32_t period_us, double out[2])
{
    if (!m->point) {
        m->point=1;
        m->leg_ms=ms;
    }
    double from[2]={0};
    if (m->point>1) corner(mode,s->start_side,m->point-2,from);
    corner(mode,s->start_side,m->point-1,m->goal);
    if (m->phase==4) {
        for (int i=0;i<2;++i) out[i]=m->goal[i];
        return true;
    }
    uint32_t duration=mode==ROTATE ? 8000 : m->point==1 ? 2000 :
                      mode==SCAN ? s->segment_ms[m->point-2] : 1500;
    uint32_t age=ms-m->leg_ms;
    /* A delayed control update cannot spend two command increments at
       once. Bound progress along the same cubic for both axes. Keep 0.1
       degree for rounding and keep the independent wall-clock deadline. */
    const uint32_t span=duration*1000u;
    if (!span || m->profile_us>span) return false;
    uint32_t advance=age ? period_us : 0;
    /* The steepest part of this particular interval is closest to 1/2.
       Using the global peak for every interval needlessly delays the ends. */
    const double lo=(double)m->profile_us/span;
    const double hi=fmin(1.,lo+(double)advance/span);
    const double peak=fmax(lo,fmin(hi,.5));
    const double slope=6.*peak*(1.-peak);
    for (int i=0; i<2; ++i) {
        const double travel=fabs(m->goal[i]-from[i]);
        if (travel>0 && slope>0) {
            const double room=s->control.axis[i].step_deg-.1;
            const double max_us=room*span/(slope*travel);
            if (max_us<advance) advance=(uint32_t)fmax(0.,max_us);
        }
    }
    m->profile_us+=advance<span-m->profile_us ? advance : span-m->profile_us;
    double u=(double)m->profile_us/span;
    bool there=true;
    for (int i=0;i<2;++i) {
        out[i]=from[i]+(m->goal[i]-from[i])*u*u*(3-2*u);
        if (fabs(m->goal[i]-f->encoder_deg[i])>.5) there=false;
    }
    if (age<duration) return true;
    uint32_t due=duration;
    if (mode==ENDURANCE && m->point>1) {
        /* Fallback clock, 416 arrivals including t=0. All points wait for feedback. */
        uint32_t end=((m->point-1)*120000u+414u)/415u*10u;
        due=end-(m->leg_ms-m->started_ms);
    }
    if (age>due+1000u) {
        m->phase=6;
        return false;
    }
    if (m->profile_us<span || !there) m->dwelling=false;
    else if (!m->dwelling) {
        m->dwelling=true;
        m->dwell_ms=ms;
    }
    if (age<due || !m->dwelling || ms-m->dwell_ms<100) return true;
    m->dwelling=false;
    if (m->point==1) m->started_ms=ms;
    if (mode==ROTATE || (mode==ENDURANCE ? m->point==416 : m->point==4)) {
        m->phase=4;
        return true;
    }
    m->leg_ms=ms;
    m->profile_us=0;
    m->phase=mode==ENDURANCE ? 5 : (uint8_t)m->point;
    ++m->point;
    return true;
}
