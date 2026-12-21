#include "f32c.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d failed: %s\n", __FILE__, __LINE__, #expr); \
    exit(EXIT_FAILURE); \
} } while (0)

static const uint8_t yaw[] = {0x7A,1,1,0,0,6,0xFE,0x82,0x7B};
static const uint8_t pitch[] = {0x7A,2,1,0xFF,0xFF,0xFF,0x85,3,0x7B};
static const uint8_t markers[] = {0x7A,1,1,0,0,0x7A,0x7B,0x7B,0x7B};

static void encoder_vectors(void)
{
    const uint8_t q1[] = {0x7A,1,0x0E,1,0x74,0x7B};
    const uint8_t q2[] = {0x7A,2,0x0E,1,0x77,0x7B};
    const uint8_t pos[] = {0x7A,1,2,0,0,0x0E,0x10,0x67,0x7B};
    const uint8_t neg[] = {0x7A,2,2,0xFF,0xFF,0xF1,0xF0,0x7B,0x7B};
    uint8_t buf[9];
    CHECK(f32c_query_total(1, buf, 6) == 6 && !memcmp(buf, q1, 6));
    CHECK(f32c_query_total(2, buf, 6) == 6 && !memcmp(buf, q2, 6));
    CHECK(f32c_position(1, 3600, buf, 9) == 9 && !memcmp(buf, pos, 9));
    CHECK(f32c_position(2, -3600, buf, 9) == 9 && !memcmp(buf, neg, 9));
    CHECK(!f32c_position(0, 0, buf, 9) && !f32c_query_total(3, buf, 6));
    CHECK(!f32c_position(1, 0, buf, 8) && !f32c_query_total(2, buf, 5));
    CHECK(!f32c_position(1, 0, NULL, 9) && !f32c_query_total(1, NULL, 6));
    CHECK(!memcmp(buf, neg, 9));
}

static void expect(f32c_parser_t *s, const uint8_t *bytes, uint8_t id, int32_t angle)
{
    f32c_angle_t out = {0, 77};
    for (int i = 0; i < 8; ++i) {
        CHECK(!f32c_feed(s, bytes[i], &out));
        CHECK(out.id == 0 && out.tenths_deg == 77);
    }
    CHECK(f32c_feed(s, bytes[8], &out));
    CHECK(out.id == id && out.tenths_deg == angle);
}

int main(void)
{
    const uint8_t min[] = {0x7A,1,1,0x80,0,0,0,0xFA,0x7B};
    const uint8_t max[] = {0x7A,2,1,0x7F,0xFF,0xFF,0xFF,0xF9,0x7B};
    const uint8_t bad[][9] = {
        {0x7A,3,1,0,0,0,0,0x78,0x7B}, /* bad ID, valid BCC */
        {0x7A,1,2,0,0,0,0,0x79,0x7B}, /* wrong type, valid BCC */
        {0x7A,1,1,0,0,6,0xFE,0x83,0x7B},
        {0x7A,1,1,0,0,6,0xFE,0x82,0}
    };
    f32c_parser_t s = {0};
    f32c_angle_t out = {0, 77};
    encoder_vectors();
    CHECK(!f32c_feed(NULL, 0, &out) && !f32c_feed(&s, 0, NULL));
    CHECK(!f32c_feed(&s, 0xFF, &out));
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i)
        for (size_t j = 0; j < sizeof bad[0]; ++j)
            CHECK(!f32c_feed(&s, bad[i][j], &out));
    CHECK(!out.id && out.tenths_deg == 77);
    expect(&s, yaw, 1, 1790);
    expect(&s, pitch, 2, -123);
    expect(&s, markers, 1, 31355);
    expect(&s, min, 1, INT32_MIN);
    expect(&s, max, 2, INT32_MAX);
    for (size_t n = 1; n < 9; ++n) {
        for (size_t j = 0; j < n; ++j)
            CHECK(!f32c_feed(&s, markers[j], &out));
        expect(&s, pitch, 2, -123);
    }
    puts("F32C codec host tests passed");
    return 0;
}
