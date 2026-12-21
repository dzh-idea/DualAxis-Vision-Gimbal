/* Cross-language vectors: rebuild fields explicitly, then round-trip the C parser. */
#include "wire.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    for (uint8_t kind=1;kind<=TELEMETRY;++kind) {
        Packet p={.kind=kind,.seq=65535,.ms=0x78563412};
        uint8_t *d=p.payload;
        if (kind==TARGET) {
            put32(d,0xa55a0001); putf(d+4,-1.25f); putf(d+8,3.5f);
            d[12]=1; put16(d+13,17);
        } else if (kind==MODE) {
            d[0]=3; put32(d+1,0x12345678);
        } else if (kind==ACK) {
            put16(d,65535); d[2]=3; put32(d+4,0x12345678);
        }
        uint8_t bytes[FRAME_MAX];
        size_t len=wire_write(&p,bytes);
        assert(len>0);
        Decoder decoder={0};
        Packet out={0};
        for (size_t i=0;i<len;++i) {
            assert(wire_read(&decoder,bytes[i],&out)==(i+1==len));
            printf("%02x",bytes[i]);
        }
        assert(out.kind==p.kind && out.seq==p.seq && out.ms==p.ms);
        assert(!memcmp(d,out.payload,sizeof p.payload));
        puts("");
    }
    return 0;
}
