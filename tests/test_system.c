#include "gimbal.h"
#include "../config/hardware.h"
#include "../config/simulation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void sensor_tests(void)
{
    Fusion f={0};
    const float *m=simulation.mount;
    const float g[]={0,0,-1}, bias[]={.1f,-.2f,.3f};
    const float reversed[]={1,0,0, 0,1,0, 0,0,-1};
    assert(mount_valid(m) && !mount_valid(reversed));
    uint32_t t=UINT32_MAX-1000000u;
    for (int n=0;n<399;++n)
        assert(fusion_update(&f,m,g,bias,t+=5000));
    assert(!f.ready);
    assert(fusion_update(&f,m,g,bias,t+=5000) && f.ready);
    assert(fabs(f.bias[1]+.2)<1e-6 && !fusion_update(&f,m,g,bias,t));
    /* Jittered intervals, three turns through the discontinuity. */
    const float spin[]={.1f,-.2f,90.3f};
    for (int n=0;n<2400;++n) {
        t+=n%2 ? 5500 : 4500;
        assert(fusion_update(&f,m,g,spin,t));
    }
    assert(fabs(f.yaw-1080)<.02);
    double q=0;
    for (int i=0;i<4;++i) q+=f.q[i]*f.q[i];
    assert(fabs(q-1)<1e-9);
    const float bad[]={NAN,0,1};
    assert(!fusion_update(&f,m,bad,bias,t+=5000) && !f.ready);
    f=(Fusion){0};
    for (int n=0;n<500;++n) assert(fusion_update(&f,m,g,spin,t+=5000));
    assert(!f.ready); /* moving on boot */
    for (int n=0;n<400;++n) assert(fusion_update(&f,m,g,bias,t+=5000));
    const float tilted[]={.5f,0,-.8660254f};
    for (int n=0;n<1200;++n) assert(fusion_update(&f,m,tilted,bias,t+=5000));
    assert(fabs(f.pitch-30)<.02);
    assert(!fusion_update(&f,m,g,bias,t+20000));
}

static unsigned request(Gimbal *g, Packet *p)
{
    uint8_t bytes[FRAME_MAX];
    size_t n=wire_write(p,bytes);
    Packet ack;
    for (size_t i=0;i<n;++i) assert(gimbal_receive(g,bytes[i],&ack)==(i==n-1));
    assert(ack.kind==ACK && get16(ack.payload)==p->seq);
    return ack.payload[3];
}

static void synced(Gimbal *g, const Settings *cfg)
{
    gimbal_init(g,cfg,0,0);
    g->imu.ready=true;
    g->bus.seen[0]=g->bus.seen[1]=true;
    g->bus.feedback[0]=8910;
    g->bus.feedback[1]=-13000;
    Packet p={.kind=STOP,.seq=65535,.ms=UINT32_MAX-2};
    assert(!request(g,&p));
}

static int attempt(Gimbal *g, Mode mode)
{
    Packet p={.kind=MODE,.seq=0,.ms=1,.payload={(uint8_t)mode}};
    put32(p.payload+1,g->token);
    return (int)request(g,&p);
}

static void limits(void)
{
    Gimbal g;
    Settings cfg=simulation;
    const Mode motion_modes[]={HOLD,TRACK,SCAN,ENDURANCE,ROTATE};
    assert(!hardware.commissioned);
    for (unsigned i=0;i<sizeof motion_modes/sizeof motion_modes[0];++i) {
        synced(&g,&hardware);
        assert(attempt(&g,motion_modes[i])==3);
        assert(g.mode==DISARMED && !g.bus.enabled && !g.bus.dirty && !g.bus.stopping);
    }
    Packet tel;
    gimbal_telemetry(&g,&tel);
    assert(getf(tel.payload+6)==891.f);
    synced(&g,&hardware);
    assert(attempt(&g,DRY_RUN)==0 && g.mode==DRY_RUN && !g.bus.enabled);
    cfg.sign[1]=0;
    synced(&g,&cfg);
    assert(attempt(&g,TRACK)==3);
    cfg=simulation;
    cfg.rpm[0]=10;
    synced(&g,&cfg);
    assert(attempt(&g,SCAN)==3);
    cfg=simulation;
    cfg.segment_ms[1]=700;
    synced(&g,&cfg);
    assert(attempt(&g,SCAN)==3);
    cfg=simulation;
    cfg.control.axis[1].step_deg=.5;
    assert(!motion_allowed(&cfg,SCAN));
    cfg=simulation;
    cfg.control.axis[1].max_deg=24.9;
    assert(!motion_allowed(&cfg,SCAN));
    cfg=simulation;
    cfg.control.axis[1].kd=NAN;
    synced(&g,&cfg);
    assert(attempt(&g,HOLD)==3);
    synced(&g,&simulation);
    g.imu.singular=true;
    assert(attempt(&g,TRACK)==3);
    synced(&g,&simulation);
    g.bus.seen[1]=false;
    assert(attempt(&g,SCAN)==3);
    synced(&g,&simulation);
    assert(attempt(&g,HOLD)==0 && g.bus.enabled && g.home[0]==8910 && g.home[1]==-13000);
    gimbal_clock(&g,17000);
    gimbal_tick(&g);
    assert(g.fault==PERIOD && !g.bus.enabled && g.bus.stopping==2);
    synced(&g,&simulation);
    assert(attempt(&g,TRACK)==0);
    Packet target={.kind=TARGET,.seq=1,.ms=2};
    putf(target.payload+4,1);
    putf(target.payload+8,NAN);
    target.payload[12]=1;
    assert(request(&g,&target)==1 && g.fault==BAD_TARGET && !g.bus.enabled);
}

static void trajectory(void)
{
    Settings c=simulation;
    Motion m={0};
    AttFeedback f={0};
    double pair[2];
    assert(motion_allowed(&c,ROTATE));
    assert(motion_tick(&m,SCAN,&c,&f,100,10000,pair));
    for (uint32_t t=110;t<2100;t+=10)
        assert(motion_tick(&m,SCAN,&c,&f,t,10000,pair));
    assert(motion_tick(&m,SCAN,&c,&f,2100,10000,pair));
    assert(pair[0]==-120 && pair[1]==25);
    assert(!motion_tick(&m,SCAN,&c,&f,3110,10000,pair) && m.phase==6);
    c.start_side=-1;
    m=(Motion){0};
    assert(motion_tick(&m,SCAN,&c,&f,0,10000,pair));
    for (uint32_t t=10;t<2000;t+=10)
        assert(motion_tick(&m,SCAN,&c,&f,t,10000,pair));
    assert(motion_tick(&m,SCAN,&c,&f,2000,10000,pair) && pair[0]==120);
}

static bool spy_tx(void *context, const uint8_t *p, size_t n)
{
    unsigned *count = context;
    assert(n == 6 && p[2] == 0x0e);
    ++*count;
    return true;
}

static void bus_quiet_time(void)
{
    unsigned count = 0;
    MotorBus b = {.online = true, .idle_us = 1000u};
    bus_byte(&b, 0x7a, 4000u);
    bus_service(&b, 4005u, true, spy_tx, &count);
    assert(!count);
    bus_byte(&b, 0x12, 4980u);
    bus_service(&b, 5979u, true, spy_tx, &count);
    assert(!count);
    bus_service(&b, 5980u, true, spy_tx, &count);
    assert(count == 1 && b.awaiting == 1);
    bus_service(&b, 6600u, true, spy_tx, &count);
    bus_service(&b, 11500u, true, spy_tx, &count);
    assert(b.timeouts == 1 && count == 1);
    const uint8_t late[] = {0x7a, 1, 1, 0, 0, 6, 0xfe, 0x82, 0x7b};
    for (unsigned i = 0; i < sizeof late; ++i)
        bus_byte(&b, late[i], 11600u + 90u*i);
    bus_service(&b, 13000u, true, spy_tx, &count);
    assert(!b.seen[0] && b.unexpected == 1 && count == 1);
    bus_service(&b, 13320u, true, spy_tx, &count);
    assert(count == 2 && b.awaiting == 2);
}

static bool capture_position(void *context, const uint8_t *p, size_t n)
{
    int *attempts=context;
    assert(n==9 && p[2]==2);
    if (++*attempts==1) return false; /* full TX queue */
    if (*attempts==2) assert(p[1]==1 && p[6]==12);
    if (*attempts==3) assert(p[1]==2 && p[6]==22);
    return true;
}

static void queue_backpressure(void)
{
    MotorBus b={.enabled=true, .online=true, .ready=true, .snapshot={10,20}};
    int calls=0;
    bus_command(&b,(int32_t[2]){11,21});
    bus_service(&b,2000,true,capture_position,&calls);
    assert(b.snapshot[0]==10 && b.snapshot[1]==20 && b.dirty && b.slot==0);
    bus_command(&b,(int32_t[2]){12,22});
    bus_service(&b,2500,true,capture_position,&calls);
    assert(b.slot==1 && !b.dirty);
    bus_command(&b,(int32_t[2]){13,23});
    bus_service(&b,3500,true,capture_position,&calls);
    bus_service(&b,4500,true,capture_position,&calls);
    assert(calls==3 && b.pairs==1 && b.dirty && b.pending[1]==23);
}

static void sensor_interlock(void)
{
    const float acc[]={0,0,-1}, gyro[]={0,0,0};
    Gimbal g;
    synced(&g,&simulation);
    gimbal_clock(&g,5000);
    gimbal_sensor(&g,acc,gyro,5000,1999);
    assert(!g.imu.ready && g.sensor_errors==1 && attempt(&g,HOLD)==3);
    for (unsigned i=1;i<=399;i++) {
        gimbal_clock(&g,5000+5000*i);
        gimbal_sensor(&g,acc,gyro,g.us,g.us);
    }
    assert(!g.imu.ready && g.imu.steady==399);
    gimbal_sensor(&g,acc,gyro,g.us,g.us);
    assert(g.imu.steady==0 && g.sensor_errors==2);
    for (unsigned i=0;i<400;i++) {
        gimbal_clock(&g,g.us+5000);
        gimbal_sensor(&g,acc,gyro,g.us,g.us);
        assert(g.imu.ready==(i==399));
    }
    synced(&g,&simulation);
    assert(attempt(&g,HOLD)==0);
    gimbal_clock(&g,5000);
    gimbal_sensor(&g,acc,gyro,0,5000);
    assert(!g.imu.ready && g.fault==SENSOR && !g.bus.enabled);
}

static void queued_heartbeats(void)
{
    Gimbal g;
    synced(&g,&simulation);
    assert(attempt(&g,DRY_RUN)==0);
    Packet hb={.kind=HEARTBEAT,.ms=1};
    for (unsigned i=1;i<=121;i++) {
        /* A slow consumer accumulates 1 ms of latency per packet. */
        gimbal_clock(&g,i*21000);
        hb.ms+=20;
        hb.seq++;
        assert(request(&g,&hb)==(i>120 ? 2u : 0u));
    }
    assert(g.last_beat==2520);
    gimbal_clock(&g,2821000);
    gimbal_tick(&g);
    assert(g.fault==LINK_TIMEOUT);

    /* A 100 ppm clock offset stays bounded over 21 virtual minutes. */
    synced(&g,&simulation);
    assert(attempt(&g,DRY_RUN)==0);
    hb=(Packet){.kind=HEARTBEAT,.ms=1};
    for (unsigned i=1;i<=12600;i++) {
        gimbal_clock(&g,i*100000);
        hb.ms+=i%100==0 ? 99 : 100;
        ++hb.seq;
        assert(!request(&g,&hb));
    }
    assert(g.ms-g.local_ms<=1);
}

int main(void)
{
    queue_backpressure();
    sensor_interlock();
    queued_heartbeats();
    bus_quiet_time();
    sensor_tests();
    limits();
    trajectory();
    puts("fusion, clock rollover, interlocks, fault handling and trajectory passed");
    return 0;
}
