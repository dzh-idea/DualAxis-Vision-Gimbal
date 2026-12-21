/* In-process hardware double. No board symbols and no access to OS devices. */
#include "gimbal.h"
#include "../config/simulation.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    Gimbal g;
    double motor[2], desired[2], last_yaw, last_pitch, base;
    int rpm[2], stage[2];
    uint32_t us, tc, reply_us, last_end, next_sample;
    int reply, errors, flags;
} Rig;

static bool send_frame(void *context, const uint8_t *p, size_t n)
{
    Rig *r=context;
    int i=p[1]-1;
    uint8_t x=0;
    for (size_t j=0;j+1<n;++j) x^=p[j];
    if (r->us-r->last_end<1000 || r->reply || x || p[0]!=0x7a || p[n-1]!=0x7b ||
        i<0 || i>1) {
        ++r->errors;
        return false;
    }
    r->last_end=r->tc=r->us+(uint32_t)((n*10000000+115199)/115200);
    switch (p[2]) {
    case 14:
        if (n!=6 || p[3]!=1) ++r->errors;
        if (!(r->flags & (1<<i))) {
            r->reply=i+1;
            r->reply_us=r->tc+1000; /* turnaround + 9 byte response */
        }
        break;
    case 6:
        if (n!=5 || r->stage[i]!=0) ++r->errors;
        r->stage[i]=1;
        break;
    case 0:
        if (r->stage[i]!=1 || n!=7 || p[3]!=0 || p[4]!=3) ++r->errors;
        r->stage[i]=2;
        break;
    case 1:
        r->rpm[i]=256*p[3]+p[4];
        if (r->stage[i]!=2 || n!=7 || !r->rpm[i]) ++r->errors;
        r->stage[i]=3;
        break;
    case 2: {
        if (r->stage[i]!=3 || n!=9) ++r->errors;
        double v=p[3]>=128 ? (int)p[3]-256 : p[3];
        for (int j=4;j<7;++j) v=v*256+p[j];
        r->desired[i]=v*.1;
        break;
    }
    case 5:
        if (n!=5) ++r->errors;
        r->stage[i]=0;
        r->desired[i]=r->motor[i];
        break;
    default: ++r->errors;
    }
    return true;
}

static void reply(Rig *r)
{
    int id=r->reply;
    uint32_t u=(uint32_t)(int32_t)lround(r->motor[id-1]*10);
    uint8_t b[]={0x7a,(uint8_t)id,1,(uint8_t)(u>>24),(uint8_t)(u>>16),
                 (uint8_t)(u>>8),(uint8_t)u,0,0x7b};
    for (int i=0;i<7;++i) b[7]^=b[i];
    if (r->flags & 8) b[7]^=1;
    for (int i=0;i<9;++i) bus_byte(&r->g.bus,b[i],r->us);
    r->last_end=r->us;
    r->reply=0;
}

static void sample(Rig *r)
{
    const double k=.017453292519943295;
    double yaw=r->base+r->motor[0], pitch=-r->motor[1];
    double yd=(yaw-r->last_yaw)*200, pd=(pitch-r->last_pitch)*200;
    r->last_yaw=yaw; r->last_pitch=pitch;
    const double s=sin(k*pitch), c=cos(k*pitch);
    float acc[3]={(float)s,0,(float)-c};
    float gyro[3]={(float)(.1-s*yd),(float)(pd-.2),(float)(c*yd+.3)};
    if (r->flags & 16) gyro[0]=NAN;
    if (!(r->flags & 4)) gimbal_sensor(&r->g,acc,gyro,r->us,r->us-50);
}

void rig_advance(Rig *r, unsigned ms, double base)
{
    r->base=base;
    for (unsigned n=0;n<ms;++n) {
        for (int i=0;i<2;++i) {
            double cap=r->rpm[i]*.006;
            double x=.09*(r->desired[i]-r->motor[i]);
            if (!(r->flags & 32)) r->motor[i]+=fmax(-cap,fmin(cap,x));
        }
        for (int sub=0;sub<10;++sub) {
            r->us+=100;
            gimbal_clock(&r->g,r->us);
            if (r->reply && r->us>=r->reply_us) reply(r);
            if (r->us==r->next_sample) {
                sample(r);
                r->next_sample+=5000;
            }
            gimbal_tick(&r->g);
            bus_service(&r->g.bus,r->us,r->us>=r->tc,send_frame,r);
        }
    }
}

/* Start before the first sample. No virtual motor, UART or ticks are
   advanced in this path. The input is specific force and angular rate in
   the body frame, after conversion from the BMI088 register units. */
Rig *rig_sensor_create(uint32_t start_us)
{
    Rig *r=calloc(1,sizeof *r);
    if (!r) return NULL;
    gimbal_init(&r->g,&simulation,start_us,0);
    r->g.cfg.commissioned=false;
    return r;
}

int rig_sensor_step(Rig *r, uint32_t now_us, uint32_t gyro_us, uint32_t accel_us,
                    const float values[6], double observation[9])
{
    Gimbal *g=&r->g;
    uint32_t errors=g->sensor_errors;
    gimbal_clock(g,now_us);
    gimbal_sensor(g,values,values+3,gyro_us,accel_us);
    const Fusion *f=&g->imu;
    observation[0]=f->yaw;
    observation[1]=f->pitch;
    memcpy(observation+2,f->bias,sizeof f->bias);
    memcpy(observation+5,f->q,sizeof f->q);
    if (g->sensor_errors!=errors) return -1;
    return f->ready ? (f->singular ? 2 : 1) : 0;
}

Rig *rig_create(void)
{
    Rig *r=calloc(1,sizeof *r);
    if (!r) return NULL;
    r->next_sample=5000;
    gimbal_init(&r->g,&simulation,0,0);
    rig_advance(r,2200,0);
    return r;
}

void rig_free(Rig *r) { free(r); }
void rig_faults(Rig *r, int flags) { r->flags=flags; }

/* A packed telemetry fixture with distinct values in consecutive fields.
 * The board serializer supplies the offsets, signs, flag bits and CRC. */
size_t rig_fixture(uint8_t *out)
{
    Gimbal g;
    gimbal_init(&g,&simulation,1000000u,0x80000001u);
    g.mode=FAULT;
    g.fault=BAD_TARGET;
    g.token=0x87654321u;
    g.ms=123456;
    g.bus.seen[0]=g.bus.seen[1]=g.imu.ready=true;
    g.bus.feedback[0]=-1275; g.bus.feedback[1]=4925;
    g.outer.position_deg[0]=-122.125; g.outer.position_deg[1]=-487.75;
    g.imu.yaw=390; g.imu.pitch=-6.5;
    g.oldest_us=993000; g.bus.stamp[0]=988000; g.bus.stamp[1]=981000;
    g.plan.point=416; g.plan.phase=6;
    g.imu.count=11; g.controls=12; g.bus.pairs=13;
    g.bus.count[0]=14; g.bus.count[1]=15;
    g.bus.timeouts=16; g.jitter_us=17; g.missed=18;
    g.io_errors=5; g.pi.errors=15; g.skew_us=21; g.sensor_errors=22;
    g.imu.q[0]=.75; g.imu.q[1]=-.5; g.imu.q[2]=.25; g.imu.q[3]=-.125;
    Packet t;
    gimbal_telemetry(&g,&t);
    return wire_write(&t,out);
}

size_t rig_rx(Rig *r, const uint8_t *data, size_t n, uint8_t *out)
{
    size_t used=0;
    Packet ack;
    for (size_t i=0;i<n;++i)
        if (gimbal_receive(&r->g,data[i],&ack)) used+=wire_write(&ack,out+used);
    return used;
}

size_t rig_read(Rig *r, uint8_t *out, double extra[5])
{
    Packet t;
    gimbal_telemetry(&r->g,&t);
    extra[0]=r->base+r->motor[0]; extra[1]=-r->motor[1];
    extra[2]=r->g.outer.integral_dps[0]; extra[3]=r->g.outer.integral_dps[1];
    extra[4]=r->errors;
    return wire_write(&t,out);
}
