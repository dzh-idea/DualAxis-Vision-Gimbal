/* Scheduler and recovery tests with a synchronous, quantized encoder model. */
#include "gimbal.h"
#include "../config/simulation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned send_packet(Gimbal *g, Packet p)
{
    uint8_t bytes[FRAME_MAX];
    size_t n=wire_write(&p,bytes);
    Packet reply;
    assert(n>0);
    for (size_t i=0; i<n; ++i)
        assert(gimbal_receive(g,bytes[i],&reply)==(i+1==n));
    return reply.payload[3];
}

static void begin(Gimbal *g, Mode mode, int side, uint32_t start)
{
    Settings cfg=simulation;
    cfg.start_side=side;
    gimbal_init(g,&cfg,start,0);
    for (int i=0; i<2; ++i) {
        g->bus.seen[i]=true;
        g->bus.stamp[i]=start;
    }
    g->oldest_us=g->imu.us=start;
    g->imu.count=400;
    g->imu.q[0]=1;
    g->imu.ready=true;
    assert(!send_packet(g,(Packet){.kind=STOP,.seq=1}));
    Packet arm={.kind=MODE,.seq=2,.payload={(uint8_t)mode}};
    put32(arm.payload+1,g->token);
    assert(!send_packet(g,arm));
    g->bus.ready=true;
}

static void scan_with_jitter(int side, unsigned lag)
{
    Gimbal g;
    begin(&g,SCAN,side,UINT32_MAX-1234567u);
    int32_t previous[2]={0};
    double largest[2]={0};
    for (unsigned tick=0; tick<1050 && g.plan.phase!=4; ++tick) {
        const unsigned dt=tick%2 ? 10000u-lag : 10000u+lag;
        gimbal_clock(&g,g.us+dt);
        g.last_beat=g.ms;
        g.oldest_us=g.us;
        g.bus.stamp[0]=g.bus.stamp[1]=g.us;
        gimbal_tick(&g);
        if (g.fault || !g.bus.dirty)
            fprintf(stderr,"jitter=%u tick=%u dt=%u point=%u fault=%u yaw=%.2f pitch=%.2f\n",
                    lag,tick,dt,g.plan.point,g.fault,g.outer.position_deg[0],g.outer.position_deg[1]);
        assert(!g.fault && g.bus.dirty);
        for (int i=0; i<2; ++i) {
            double step=fabs((double)g.bus.pending[i]-previous[i])*.1;
            const AttAxisConfig *axis=&g.cfg.control.axis[i];
            assert(step<=axis->step_deg+1e-9);
            assert(step<=axis->speed_dps*dt*1e-6+.100001);
            assert(fabs(g.outer.position_deg[i])<=(i ? 25. : 120.)+1e-9);
            largest[i]=fmax(largest[i],step);
            previous[i]=g.bus.feedback[i]=g.bus.snapshot[i]=g.bus.pending[i];
        }
        ++g.bus.pairs;
        g.bus.dirty=false;
    }
    assert(g.plan.phase==4 && g.plan.point==4);
    assert(fabs(g.outer.position_deg[0]+side*120.)<.05);
    assert(fabs(g.outer.position_deg[1]+25.)<.05);
    printf("side=%d jitter_us=%u done_ms=%lu max_step_deg=%.1f/%.1f\n",
           side,lag,(unsigned long)g.ms,largest[0],largest[1]);
}

static void stop_and_restart(void)
{
    Gimbal g;
    begin(&g,HOLD,1,0);
    g.bus.awaiting=1;
    g.bus.request_us=0;
    assert(!send_packet(&g,(Packet){.kind=STOP,.seq=3}));
    assert(!g.bus.enabled && g.bus.stopping==2);
    /* A reply to the last query is correctly framed but predates disable. */
    uint8_t bytes[]={0x7a,1,1,0,0,0,1,0x7b,0x7b};
    for (unsigned i=0; i<sizeof bytes; ++i) bus_byte(&g.bus,bytes[i],1000);
    assert(!g.bus.seen[0] && !g.bus.seen[1] && !g.bus.awaiting);
    g.bus.stopping=0;
    Packet restart={.kind=MODE,.seq=4,.payload={HOLD}};
    put32(restart.payload+1,g.token);
    assert(send_packet(&g,restart)==3 && !g.bus.enabled);
}

static void capture_wrap(void)
{
    Gimbal g;
    begin(&g,TRACK,1,UINT32_MAX-35000u);
    const float accel[]={0,0,-1}, turn[]={0,0,40};
    for (unsigned i=0; i<20; ++i) {
        gimbal_clock(&g,g.us+5000u);
        gimbal_sensor(&g,accel,turn,g.us,g.us);
    }
    Packet target={.kind=TARGET,.seq=3,.ms=100};
    put32(target.payload,1);
    putf(target.payload+4,2);
    target.payload[12]=1;
    put16(target.payload+13,73);  /* between two samples, before timer wrap */
    assert(send_packet(&g,target)==0);
    assert(fabs(g.goal.target_deg[0]-(2+.027*40))<.001);
    gimbal_clock(&g,g.us+16001);
    ++target.seq;
    target.ms+=16;
    put32(target.payload,2);
    put16(target.payload+13,2);
    assert(send_packet(&g,target)==2 && !g.valid);
}

int main(int argc, char **argv)
{
    if (argc>2 || (argc==2 && strcmp(argv[1],"stop") &&
                   strcmp(argv[1],"history") && strcmp(argv[1],"scan"))) return 2;
    if (argc==1 || !strcmp(argv[1],"stop")) stop_and_restart();
    if (argc==1 || !strcmp(argv[1],"history")) capture_wrap();
    if (argc==1 || !strcmp(argv[1],"scan")) {
        for (unsigned lag=0; lag<=5000; lag+=1000)
            for (int side=-1; side<=1; side+=2) scan_with_jitter(side,lag);
    }
    return 0;
}
