#include "wire.h"
#include <string.h>

typedef char check_float_size[sizeof(float) == 4 ? 1 : -1];

uint16_t get16(const uint8_t *p) { return p[0] | ((uint16_t)p[1] << 8); }
uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p+2) << 16); }
void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
void put32(uint8_t *p, uint32_t v) { put16(p,(uint16_t)v); put16(p+2,(uint16_t)(v >> 16)); }

float getf(const uint8_t *p)
{
    uint32_t u = get32(p);
    float v;
    memcpy(&v, &u, 4);
    return v;
}

void putf(uint8_t *p, float v)
{
    uint32_t u;
    memcpy(&u, &v, 4);
    put32(p, u);
}

static uint16_t crc(const uint8_t *p, size_t n)
{
    uint16_t v = 0xffff;
    while (n--) {
        v ^= (uint16_t)*p++ << 8;
        for (int j=0; j<8; ++j)
            v = (uint16_t)((v << 1) ^ ((v & 0x8000) ? 0x1021 : 0));
    }
    return v;
}

static const uint8_t sizes[] = {0,0,15,5,0,0,8,TEL_BYTES};

size_t wire_write(const Packet *p, uint8_t out[FRAME_MAX])
{
    if (p->kind == 0 || p->kind > TELEMETRY) return 0;
    size_t n = sizes[p->kind];
    out[0] = 0xa5; out[1] = 0x5a; out[2] = 1; out[3] = p->kind;
    put16(out+4, (uint16_t)n);
    put16(out+6, p->seq);
    put32(out+8, p->ms);
    memcpy(out+12, p->payload, n);
    put16(out+12+n, crc(out+2,n+10));
    return n+14;
}

bool wire_read(Decoder *d, uint8_t byte, Packet *out)
{
    uint8_t *b = d->buf;
    /* Observe STOP independently of normal frame consumption. A truncated
       command may end in an otherwise correct CRC with the STOP's 0xa5
       completing that CRC. Never lose a STOP at such an overlap. */
    if (d->commands_only) {
        uint8_t *t=d->stop_window;
        memmove(t,t+1,13);
        t[13]=byte;
        if (t[0]==0xa5 && t[1]==0x5a && t[2]==1 && t[3]==STOP &&
            !get16(t+4) && crc(t+2,10)==get16(t+12)) {
            if (d->n!=13) ++d->errors;
            d->n=0;
            *out=(Packet){.kind=STOP,.seq=get16(t+6),.ms=get32(t+8)};
            return true;
        }
    }
    d->buf[d->n++] = byte;
    while (d->n) {
        if (b[0] == 0xa5 && (d->n < 2 || b[1] == 0x5a)) {
            if (d->n < 6) break;
            size_t n = get16(b+4);
            if (b[2] == 1 && b[3] && b[3] <= (d->commands_only ? CLEAR : TELEMETRY)
                && n == sizes[b[3]]) {
                if (d->n < n+14) break;
                if (crc(b+2, n+10) == get16(b+12+n)) {
                    out->kind = b[3]; out->seq = get16(b+6); out->ms = get32(b+8);
                    memcpy(out->payload, b+12, n);
                    d->n -= n+14;
                    memmove(b, b+n+14, d->n);
                    return true;
                }
            }
            ++d->errors;
        }
        --d->n;
        memmove(b,b+1,d->n);
    }
    return false;
}
