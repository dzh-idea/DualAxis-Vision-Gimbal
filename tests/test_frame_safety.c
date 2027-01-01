/* Byte-stream regressions. No UART driver or hardware dependency. */
#include "bus.h"
#include "wire.h"
#include <stdio.h>

static int failures;
#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "frame safety line %d: %s\n", __LINE__, #expr); ++failures; \
} } while (0)

static bool tx(void *ctx, const uint8_t *bytes, size_t len)
{
    (void)ctx;
    (void)bytes;
    (void)len;
    return false; /* keep the test limited to a single request/reply */
}

static void reply_window(void)
{
    /* Both the first nine bytes and the final nine pass the driver's BCC.
       The first word is within the configured multi-turn domain. Neither
       value is admissible because the transaction contains thirteen bytes. */
    const uint8_t overlap[]={0x7a,1,1,0,0x7a,1,1,0,0x7b,0,0,1,0x7b};
    const uint8_t normal[]={0x7a,1,1,0,0,6,0xfe,0x82,0x7b};
    uint32_t t=0xfffffc00u;
    MotorBus b={.online=true,.awaiting=1,.request_us=t};
    for (size_t i=0;i<sizeof overlap;++i) {
        bus_byte(&b,overlap[i],t+600+90*i);
        CHECK(!b.seen[0]);
    }
    bus_service(&b,t+3000,true,tx,NULL);
    CHECK(!b.seen[0] && b.count[0]==0 && !b.awaiting && b.unexpected);
    b=(MotorBus){.online=true,.awaiting=1,.request_us=t};
    for (size_t i=0;i<sizeof normal;++i) bus_byte(&b,normal[i],t+600+90*i);
    bus_service(&b,t+2319,true,tx,NULL);
    CHECK(!b.seen[0]);
    bus_service(&b,t+2320,true,tx,NULL);
    CHECK(b.seen[0] && b.count[0]==1 && b.feedback[0]==1790);
    CHECK(b.stamp[0]==t+1320); /* age from RX, not the later commit */
    b=(MotorBus){.online=true,.enabled=true,.awaiting=1,.request_us=t};
    for (size_t i=0;i<sizeof normal;++i) bus_byte(&b,normal[i],t+600+90*i);
    bus_stop(&b);
    bus_service(&b,t+3000,true,tx,NULL);
    CHECK(!b.seen[0] && b.count[0]==0);
}

static void stop_overlap(void)
{
    Packet target={.kind=TARGET,.seq=123,.ms=250};
    Packet stop={.kind=STOP,.seq=124,.ms=251}, out={0};
    put32(target.payload,123);
    putf(target.payload+4,1.f);
    putf(target.payload+8,.5f);
    target.payload[12]=1;
    put16(target.payload+13,10);
    uint8_t a[FRAME_MAX], b[FRAME_MAX];
    size_t n=wire_write(&target,a), m=wire_write(&stop,b);
    CHECK(n==29 && m==14 && a[n-1]==b[0]);
    for (size_t cut=0;cut<=n;++cut) {
        Decoder d={.commands_only=true};
        unsigned stops=0;
        for (size_t i=0;i<cut;++i)
            if (wire_read(&d,a[i],&out) && out.kind==STOP) ++stops;
        for (size_t i=0;i<m;++i)
            if (wire_read(&d,b[i],&out) && out.kind==STOP) ++stops;
        CHECK(stops==1 && out.kind==STOP && out.seq==stop.seq);
    }
}

int main(void)
{
    stop_overlap();
    reply_window();
    if (failures) return 1;
    puts("Overlapping STOP, motor transaction boundaries and timer rollover passed");
    return 0;
}
