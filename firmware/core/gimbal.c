#include "gimbal.h"
#include <math.h>
#include <string.h>

static bool active(const Gimbal *g) { return g->bus.enabled; }

void gimbal_init(Gimbal *g, const Settings *cfg, uint32_t us, uint32_t reset_flags)
{
    memset(g,0,sizeof *g);
    g->cfg=*cfg;
    g->bus.boot_us=g->us=g->scheduled_us=g->last_control=us;
    g->pi.commands_only=true;
    g->reset_flags=reset_flags;
    g->token=us;
}

void gimbal_clock(Gimbal *g, uint32_t us)
{
    uint32_t delta=us-g->us;
    g->us=us;
    g->remainder_us+=delta;
    g->ms+=g->remainder_us/1000;
    g->remainder_us%=1000;
}

static void remember_pose(Gimbal *g)
{
    g->history[g->next_pose]=(CapturePose){g->imu.us, g->imu.yaw, g->imu.pitch};
    g->next_pose=(g->next_pose+1u)%HISTORY_LEN;
    if (g->pose_count<HISTORY_LEN) ++g->pose_count;
}

static bool pose_at_capture(const Gimbal *g, uint32_t age_us, double angles[2])
{
    if (!g->pose_count || !g->imu.ready || g->imu.singular) return false;
    unsigned n=(g->next_pose+HISTORY_LEN-1u)%HISTORY_LEN;
    const CapturePose *newer=&g->history[n];
    uint32_t near_age=g->us-newer->us;
    if (near_age>16000u) return false;
    if (age_us<=near_age) {
        /* Use the latest observation for sub-sample delays. Never predict. */
        angles[0]=newer->yaw;
        angles[1]=newer->pitch;
        return true;
    }
    for (unsigned i=1; i<g->pose_count; ++i) {
        n=(n+HISTORY_LEN-1u)%HISTORY_LEN;
        const CapturePose *older=&g->history[n];
        uint32_t far_age=g->us-older->us;
        if (far_age<=near_age || far_age-near_age>16000u) return false;
        if (age_us<=far_age) {
            const double u=(double)(age_us-near_age)/(far_age-near_age);
            angles[0]=newer->yaw+u*(older->yaw-newer->yaw);
            angles[1]=newer->pitch+u*(older->pitch-newer->pitch);
            return true;
        }
        newer=older;
        near_age=far_age;
    }
    return false;
}

static void stop(Gimbal *g)
{
    bus_stop(&g->bus);
    att_disarm(&g->outer);
    g->has_frame=g->valid=g->tracking=g->ticket=false;
    g->pose_count=g->next_pose=0;
    g->mode=g->fault ? FAULT : DISARMED;
}

void gimbal_fault(Gimbal *g, Failure why)
{
    if (!g->fault) g->fault=why;
    stop(g);
}

void gimbal_sensor(Gimbal *g, const float acc[3], const float gyro[3],
                   uint32_t gyro_us, uint32_t acc_us)
{
    uint32_t a=g->us-acc_us, b=g->us-gyro_us;
    g->skew_us=a>b ? a-b : b-a;
    if (g->skew_us>3000 || a>16000 || b>16000 ||
        !fusion_update(&g->imu,g->cfg.mount,acc,gyro,gyro_us)) {
        /* The arming interlock must see the reject even before the next
           100 Hz tick. Require a new uninterrupted stationary interval. */
        g->imu.ready=false;
        g->imu.steady=0;
        ++g->sensor_errors;
        if (active(g)) gimbal_fault(g,SENSOR);
        return;
    }
    g->oldest_us=a>b ? acc_us : gyro_us;
    if (g->mode==TRACK && g->imu.ready && !g->imu.singular) remember_pose(g);
}

static double joint(const Gimbal *g, int i)
{
    int sign=g->cfg.sign[i]==-1 ? -1 : 1;
    return ((double)g->bus.feedback[i]-g->home[i])*.1*sign;
}

static uint32_t oldest_feedback(const Gimbal *g)
{
    uint32_t a=g->us-g->bus.stamp[0], b=g->us-g->bus.stamp[1];
    return a>b ? a : b;
}

static AttFeedback feedback(const Gimbal *g)
{
    AttFeedback f={
        .imu_ok=g->imu.ready, .encoder_ok=g->bus.seen[0] && g->bus.seen[1],
        .imu_age_s=(g->us-g->oldest_us)*1e-6, .encoder_age_s=oldest_feedback(g)*1e-6,
        .imu_deg={g->imu.yaw-g->datum[0],g->imu.pitch-g->datum[1]},
        .gyro_dps={g->imu.rate[0],g->imu.rate[1]},
        .encoder_deg={joint(g,0),joint(g,1)}
    };
    return f;
}

static bool local_mode(Mode m) { return m==HOLD || m==TRACK; }

static bool arm(Gimbal *g, Mode m)
{
    if (g->mode!=DISARMED || g->fault || g->bus.stopping ||
        m==DISARMED || m==FAULT || m>ROTATE) return false;
    if (m==DRY_RUN) {
        g->outer=(AttController){0};
        g->goal=(AttTarget){0};
        memcpy(g->home,g->bus.feedback,sizeof g->home);
        g->datum[0]=g->imu.yaw; g->datum[1]=g->imu.pitch;
        g->mode=m;
        g->plan=(Motion){0};
        return true;
    }
    if (!g->cfg.commissioned || g->cfg.control.encoder_timeout_s>.04 ||
        g->cfg.control.imu_timeout_s>.016 || g->cfg.control.max_dt_s>.015 ||
        !mount_valid(g->cfg.mount) ||
        !motion_allowed(&g->cfg,m) || (local_mode(m) && g->imu.singular)) return false;
    AttFeedback f=feedback(g);
    for (int i=0;i<2;++i) {
        const AttAxisConfig *a=&g->cfg.control.axis[i];
        if (fabs((double)g->bus.feedback[i])*.1 +
            fmax(fabs(a->min_deg),fabs(a->max_deg)) > 1877385.) return false;
        f.encoder_deg[i]=f.imu_deg[i]=0;
    }
    if (!att_arm(&g->outer,&g->cfg.control,&f)) return false;
    memcpy(g->home,g->bus.feedback,sizeof g->home);
    g->datum[0]=g->imu.yaw; g->datum[1]=g->imu.pitch;
    g->goal=(AttTarget){0};
    g->plan=(Motion){0};
    g->mode=m;
    g->last_pair=g->bus.pairs;
    g->pair_us=g->us;
    g->last_valid=g->ms;
    if (m==TRACK) remember_pose(g);
    bus_start(&g->bus,g->cfg.rpm);
    return true;
}

static void lose_target(Gimbal *g)
{
    g->valid=g->tracking=false;
    memset(g->outer.integral_dps,0,sizeof g->outer.integral_dps);
    memset(g->outer.rate_dps,0,sizeof g->outer.rate_dps);
}

static unsigned target(Gimbal *g, const uint8_t *p, uint32_t delay)
{
    if (g->mode!=TRACK && g->mode!=DRY_RUN) return 3;
    uint32_t frame=get32(p);
    if (g->has_frame && (frame==g->frame_id || frame-g->frame_id>=0x80000000u)) return 2;
    g->frame_id=frame; g->has_frame=true;
    float y=getf(p+4), t=getf(p+8);
    if (p[12]>1 || !isfinite(y) || !isfinite(t) || fabs(y)>60 || fabs(t)>60) {
        if (active(g)) gimbal_fault(g,BAD_TARGET);
        return 1;
    }
    uint32_t age=get16(p+13)+delay;
    if (!p[12] || age>120) {
        lose_target(g);
        return p[12] ? 2 : 0;
    }
    double pose[2]={g->imu.yaw,g->imu.pitch};
    /* A new sequence number does not guarantee a newer exposure. Never
       interpolate across a stop, a sensor gap or a previous session. */
    if (g->mode==TRACK && (age>g->ms-g->last_valid ||
                           !pose_at_capture(g,age*1000u,pose))) {
        lose_target(g);
        return 2;
    }
    g->valid=true;
    g->last_valid=g->ms-age;
    g->goal.target_deg[0]=pose[0]-g->datum[0]+y;
    g->goal.target_deg[1]=pose[1]-g->datum[1]+t;
    return 0;
}

static Failure session_timeout(const Gimbal *g)
{
    if ((active(g) || g->mode == DRY_RUN) && g->ms - g->last_beat > 300)
        return LINK_TIMEOUT;
    if (g->mode == TRACK && g->ms - g->last_valid > 600)
        return LOSS;
    return OK;
}

static unsigned dispatch(Gimbal *g, const Packet *p)
{
    if (p->kind==STOP) {
        stop(g); /* Also honor out-of-sequence STOP. A fault remains latched. */
        g->session=g->ticket=true;
        g->token_ms=g->ms;
        g->token+=g->us+1;
        g->remote_ms=p->ms;
        g->local_ms=g->drift_epoch_ms=g->ms;
        g->rx_seq=p->seq;
        return 0;
    }
    /* RX runs before the next 100 Hz tick. A late packet must not move
       the deadline forward in the interval between two ticks. */
    Failure timeout = session_timeout(g);
    if (timeout != OK) {
        gimbal_fault(g, timeout);
        return 2;
    }
    uint16_t advance=(uint16_t)(p->seq-g->rx_seq);
    uint32_t remote=p->ms-g->remote_ms, local=g->ms-g->local_ms;
    if (!g->session || !advance || advance>=32768 || remote>=0x80000000u) return 2;
    /* Compare intervals only. The lower envelope tracks transit time.
       Limit drift correction by elapsed time (100 ppm), never packet count.
       Do not bank unused credit or apply it to this packet's age. */
    uint32_t delay=local>remote ? local-remote : 0;
    if (delay>120) return 2;
    uint32_t credit=0;
    if (g->ms-g->drift_epoch_ms>=10000u) {
        g->drift_epoch_ms=g->ms;
        if (remote && delay) credit=1;
    }
    g->remote_ms=p->ms;
    g->local_ms=g->ms-(delay-credit);
    g->rx_seq=p->seq;
    switch (p->kind) {
    case HEARTBEAT: g->last_beat=g->ms; return 0;
    case CLEAR:
        if (g->mode!=FAULT || g->bus.stopping) return 3;
        g->fault=OK;
        stop(g);
        return 0;
    case MODE:
        if (!g->ticket || g->ms-g->token_ms>500 || get32(p->payload+1)!=g->token) return 3;
        g->ticket=false;
        if (!arm(g,(Mode)p->payload[0])) return 3;
        g->last_beat=g->ms;
        return 0;
    case TARGET: return target(g,p->payload,delay);
    default: return 1;
    }
}

bool gimbal_receive(Gimbal *g, uint8_t v, Packet *ack)
{
    Packet p;
    if (!wire_read(&g->pi,v,&p) || p.kind>=ACK) return false;
    unsigned status=dispatch(g,&p);
    *ack=(Packet){.kind=ACK,.seq=++g->tx_seq,.ms=g->ms};
    put16(ack->payload,p.seq);
    ack->payload[2]=p.kind;
    ack->payload[3]=(uint8_t)status;
    put32(ack->payload+4,g->token);
    return true;
}

static bool submit(Gimbal *g, const double pos[2], const AttFeedback *f)
{
    int32_t pair[2];
    for (int i=0;i<2;++i) {
        const AttAxisConfig *a=&g->cfg.control.axis[i];
        if (!isfinite(pos[i]) || pos[i]<a->min_deg || pos[i]>a->max_deg ||
            fabs(pos[i]-f->encoder_deg[i])>a->following_deg) return false;
        long tenth=lround(pos[i]*10);
        if (tenth*.1<a->min_deg || tenth*.1>a->max_deg ||
            fabs(tenth*.1-f->encoder_deg[i])>a->following_deg+1e-9) return false;
        pair[i]=g->home[i]+g->cfg.sign[i]*(int32_t)tenth;
        /* The UART may still be waiting on a query. A coalesced target must
           respect the step relative to the last pair actually put on the bus. */
        double jump=fabs((double)pair[i]-g->bus.snapshot[i])*.1;
        if (jump>a->step_deg+1e-9) return false;
    }
    memcpy(g->outer.position_deg,pos,sizeof g->outer.position_deg);
    bus_command(&g->bus,pair);
    return true;
}

void gimbal_tick(Gimbal *g)
{
    uint32_t elapsed=g->us-g->scheduled_us;
    if (elapsed<10000) return;
    g->scheduled_us+=elapsed>=20000 ? elapsed : 10000;
    uint32_t dt=g->us-g->last_control;
    g->last_control=g->us;
    ++g->controls;
    if (g->ticket && g->ms-g->token_ms>500) g->ticket=false;
    if (g->imu.ready && g->us-g->oldest_us>16000) {
        g->imu.ready=false;
        g->imu.steady=0;
    }
    for (int i=0;i<2;++i)
        if (g->us-g->bus.stamp[i]>100000) g->bus.seen[i]=false;
    Failure timeout = session_timeout(g);
    if (timeout != OK) { gimbal_fault(g, timeout); return; }
    if (!active(g)) return;
    if (dt*1e-6>g->cfg.control.max_dt_s) { gimbal_fault(g,PERIOD); return; }
    AttFeedback f=feedback(g);
    if (!f.imu_ok || f.imu_age_s>g->cfg.control.imu_timeout_s) { gimbal_fault(g,SENSOR); return; }
    if (!f.encoder_ok || f.encoder_age_s>g->cfg.control.encoder_timeout_s)
        { gimbal_fault(g,ENCODER); return; }
    if (g->bus.pairs!=g->last_pair) {
        g->last_pair=g->bus.pairs;
        g->pair_us=g->us;
    }
    if (g->us-g->pair_us>60000) { gimbal_fault(g,BUS_STALL); return; }
    for (int i=0;i<2;++i) {
        const AttAxisConfig *a=&g->cfg.control.axis[i];
        if (f.encoder_deg[i]<a->min_deg || f.encoder_deg[i]>a->max_deg ||
            fabs(f.encoder_deg[i]-g->outer.position_deg[i])>a->following_deg)
            { gimbal_fault(g,OUT_OF_RANGE); return; }
    }
    if (!g->bus.ready) return;
    double pair[2];
    if (local_mode(g->mode)) {
        if (g->imu.singular) { gimbal_fault(g,SINGULARITY); return; }
        if (g->mode==TRACK && g->ms-g->last_valid>120) lose_target(g);
        if (g->mode==HOLD || g->valid) {
            if (!att_step(&g->outer,&g->goal,&f,dt*1e-6)) { gimbal_fault(g,CONTROL); return; }
            g->tracking=g->mode==TRACK;
        }
        memcpy(pair,g->outer.position_deg,sizeof pair);
    } else {
        if (!motion_tick(&g->plan,g->mode,&g->cfg,&f,g->ms,dt,pair))
            { gimbal_fault(g,ARRIVAL_TIMEOUT); return; }
        for (int i=0;i<2;++i) {
            const AttAxisConfig *a=&g->cfg.control.axis[i];
            const double change=fabs(pair[i]-g->outer.position_deg[i]);
            if (change>a->step_deg || change>a->speed_dps*dt*1e-6+1e-9)
                { gimbal_fault(g,OUT_OF_RANGE); return; }
        }
    }
    if (!submit(g,pair,&f)) gimbal_fault(g,OUT_OF_RANGE);
}

static uint16_t age_ms(bool ok, uint32_t us)
{
    return !ok || us>=65535000 ? UINT16_MAX : (uint16_t)(us/1000);
}

void gimbal_telemetry(Gimbal *g, Packet *p)
{
    *p=(Packet){.kind=TELEMETRY,.seq=++g->tx_seq,.ms=g->ms};
    uint8_t *d=p->payload;
    d[0]=g->mode; d[1]=g->fault;
    put32(d+2,g->token);
    for (int i=0;i<2;++i) {
        putf(d+6+4*i,(float)joint(g,i));
        putf(d+14+4*i,(float)g->outer.position_deg[i]);
    }
    putf(d+22,(float)remainder(g->imu.yaw-g->datum[0],360.));
    putf(d+26,(float)(g->imu.pitch-g->datum[1]));
    put16(d+30,age_ms(g->imu.ready,g->us-g->oldest_us));
    put16(d+32,age_ms(g->bus.seen[0] && g->bus.seen[1],oldest_feedback(g)));
    put16(d+34,g->plan.point);
    d[36]=g->plan.phase;
    uint32_t stats[]={g->imu.count,g->controls,g->bus.pairs,g->bus.count[0],g->bus.count[1],
        g->bus.timeouts,g->jitter_us,g->missed,g->reset_flags,g->io_errors+g->pi.errors,
        g->skew_us,g->sensor_errors};
    for (size_t i=0;i<sizeof stats/sizeof stats[0];++i) put32(d+37+4*i,stats[i]);
    for (int i=0;i<4;++i) putf(d+85+4*i,(float)g->imu.q[i]);
    d[101]=(uint8_t)((g->imu.ready ? 1 : 0) | (g->imu.singular ? 2 : 0) |
                     (g->cfg.commissioned ? 4 : 0) | (g->tracking ? 8 : 0));
    put32(d+102,(uint32_t)g->bus.feedback[0]);
    put32(d+106,(uint32_t)g->bus.feedback[1]);
}
