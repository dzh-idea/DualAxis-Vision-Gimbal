#include "bus.h"
#include <string.h>

enum { BOOT_US=1500000, GAP_US=1000, REPLY_US=5500 };

static size_t setup(uint8_t *p, uint8_t id, uint8_t code, uint16_t param)
{
    p[0]=0x7a; p[1]=id; p[2]=code;
    size_t n=3;
    if (code==0 || code==1) {
        p[n++]=(uint8_t)(param>>8);
        p[n++]=(uint8_t)param;
    }
    uint8_t bcc=0;
    for (size_t i=0;i<n;++i) bcc^=p[i];
    p[n++]=bcc; p[n++]=0x7b;
    return n;
}

void bus_start(MotorBus *b, const uint16_t rpm[2])
{
    b->enabled=true;
    b->stage=b->slot=0;
    b->dirty=b->ready=false;
    for (int i=0;i<2;++i) {
        b->rpm[i]=rpm[i];
        b->snapshot[i]=b->feedback[i];
    }
}

void bus_stop(MotorBus *b)
{
    b->candidate.id=0;
    if (b->enabled) {
        /* A restart must use two fresh encoder readings after both disables. */
        b->stopping=2;
        b->seen[0]=b->seen[1]=false;
    }
    b->dirty=b->ready=b->enabled=false;
    b->slot=b->stage=0;
}

void bus_command(MotorBus *b, const int32_t pair[2])
{
    if (!b->ready) return;
    memcpy(b->pending,pair,sizeof b->pending);
    b->dirty=true;
}

void bus_byte(MotorBus *b, uint8_t v, uint32_t us)
{
    /* A bad or late reply still occupied the line. Start the silent
       interval after its last byte, even when no frame was decoded. */
    b->idle_us = us;
    if (b->candidate.id) {
        /* More bytes in the same reply window invalidate its apparent
           first nine bytes, even when their checksum happened to match. */
        b->candidate.id=0;
        ++b->unexpected;
    }
    if (b->awaiting && b->reply_bytes<=F32C_FEEDBACK_LEN) ++b->reply_bytes;
    f32c_angle_t a;
    if (!f32c_feed(&b->parser,v,&a)) return;
    if (a.id!=b->awaiting || us-b->request_us>=REPLY_US) {
        ++b->unexpected;
        return;
    }
    if (b->stopping || b->reply_bytes!=F32C_FEEDBACK_LEN) {
        b->awaiting=0;  /* pre-STOP or non-canonical transaction */
        ++b->unexpected;
        return;
    }
    b->candidate=a;
    b->received_us=us;
    b->awaiting=0;
}

void bus_service(MotorBus *b, uint32_t us, bool idle, BusSend send, void *ctx)
{
    if (!b->online) {
        if (us-b->boot_us<BOOT_US) return;
        b->online=true;
    }
    if (b->candidate.id) {
        if (us-b->received_us<GAP_US) return;
        int i=b->candidate.id-1;
        b->feedback[i]=b->candidate.tenths_deg;
        b->stamp[i]=b->received_us;
        ++b->count[i];
        b->seen[i]=true;
        b->candidate.id=0;
    }
    if (!idle) return;
    if (b->busy) {
        b->busy=false;
        b->idle_us=us; /* TC, not TXE or enqueue time */
    }
    if (b->awaiting) {
        if (us-b->request_us<REPLY_US) return;
        ++b->timeouts;
        b->awaiting=0;
        b->idle_us=us;
    }
    if (us-b->idle_us<GAP_US) return;
    uint8_t p[9];
    size_t n;
    if (b->stopping) {
        n=setup(p,3-b->stopping,5,0);
        if (!send(ctx,p,n)) return;
        --b->stopping;
    } else if (b->enabled && !b->ready) {
        uint8_t i=b->stage%2, op=b->stage/2;
        if (op==3) n=f32c_position(i+1,b->snapshot[i],p,sizeof p);
        else n=setup(p,i+1,op==0 ? 6 : op==1 ? 0 : 1, op==1 ? 3 : b->rpm[i]);
        if (!send(ctx,p,n)) return;
        if (++b->stage==8) b->ready=true;
    } else if (b->ready && (b->slot==1 || (b->slot==0 && b->dirty))) {
        /* A full TX queue must not advance the slew reference. Once yaw
           is accepted, latch its matching pitch through any retries. */
        int32_t position=b->slot==0 ? b->pending[0] : b->snapshot[1];
        n=f32c_position(b->slot+1,position,p,sizeof p);
        if (!send(ctx,p,n)) return;
        if (b->slot==0) {
            memcpy(b->snapshot,b->pending,sizeof b->snapshot);
            b->dirty=false;
        }
        if (++b->slot==2) ++b->pairs;
    } else {
        uint8_t id=b->query+1;
        n=f32c_query_total(id,p,sizeof p);
        if (!send(ctx,p,n)) return;
        b->parser.used=0;
        b->reply_bytes=0;
        b->query^=1;
        b->request_us=us;
        b->awaiting=id;
        if (b->slot>=2 && ++b->slot==4) b->slot=0;
    }
    b->busy=true;
}
