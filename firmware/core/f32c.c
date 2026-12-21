#include "f32c.h"
#include <string.h>

enum {
    HEAD = 0x7A, TAIL = 0x7B, QUERY = 0x0E, TOTAL = 0x01, POSITION = 0x02
};

static bool valid_id(uint8_t id)
{
    return id == F32C_YAW || id == F32C_PITCH;
}

static uint8_t bcc(const uint8_t *data, size_t count)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < count; ++i)
        sum ^= data[i];
    return sum;
}

size_t f32c_query_total(uint8_t id, uint8_t *dst, size_t capacity)
{
    if (!dst || capacity < F32C_QUERY_LEN || !valid_id(id))
        return 0;
    dst[0] = HEAD;
    dst[1] = id;
    dst[2] = QUERY;
    dst[3] = TOTAL;
    dst[4] = bcc(dst, 4);
    dst[5] = TAIL;
    return F32C_QUERY_LEN;
}

size_t f32c_position(uint8_t id, int32_t tenths_deg, uint8_t *dst, size_t capacity)
{
    if (!dst || capacity < F32C_POSITION_LEN || !valid_id(id))
        return 0;
    const uint32_t u = (uint32_t)tenths_deg;
    dst[0] = HEAD;
    dst[1] = id;
    dst[2] = POSITION;
    dst[3] = (uint8_t)(u >> 24);
    dst[4] = (uint8_t)(u >> 16);
    dst[5] = (uint8_t)(u >> 8);
    dst[6] = (uint8_t)u;
    dst[7] = bcc(dst, 7);
    dst[8] = TAIL;
    return F32C_POSITION_LEN;
}

bool f32c_feed(f32c_parser_t *p, uint8_t byte, f32c_angle_t *out)
{
    if (!p || !out)
        return false;
    uint8_t *b = p->bytes;
    if (p->used >= sizeof p->bytes)
        p->used = 0;
    if (p->used == 0 && byte != HEAD)
        return false;
    b[p->used++] = byte;
    if (p->used < sizeof p->bytes)
        return false;

    if (!valid_id(b[1]) || b[2] != TOTAL || b[8] != TAIL || b[7] != bcc(b, 7)) {
        /* A new frame may have started inside a truncated one. Only seek
         * another header after rejecting the complete fixed-length window. */
        size_t next = 1;
        while (next < p->used && b[next] != HEAD)
            ++next;
        p->used -= next;
        if (p->used)
            memmove(b, b + next, p->used);
        return false;
    }

    const uint32_t u = ((uint32_t)b[3] << 24) | ((uint32_t)b[4] << 16)
                     | ((uint32_t)b[5] << 8) | b[6];
    /* Avoid implementation-defined unsigned-to-signed narrowing. */
    out->tenths_deg = u <= INT32_MAX ? (int32_t)u : -1 - (int32_t)(UINT32_MAX - u);
    out->id = b[1];
    p->used = 0;
    return true;
}
