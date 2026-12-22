#include "imu_bus.h"
#include "board_config.h"

/* BST-BMI088-DS000-19 §§4.7, 4.9.4, 5.3 and 5.5. Poll gyro FIFO depth
 * instead of sampling a 280..400 us DRDY pulse once per control period. */
enum { A = BMI_ACC_ADDR, G = BMI_GYR_ADDR, PERIOD_US = 5000, POLL_US = 200 };
typedef struct {
    uint8_t addr, reg, value, mask, delay_ms; /* zero delay = read-only */
} Setting;
static const Setting settings[] = {
    {A,0x00,0x1E,0xFF, 0}, {G,0x00,0x0F,0xFF, 0},  /* identities */
    {A,0x7D,0x04,0xFF,10}, {A,0x7C,0x00,0xFF,30},
    {A,0x40,0xA9,0xFF, 2}, {A,0x41,0x01,0x03, 2},  /* normal 200 Hz, ±6 g */
    {G,0x11,0x00,0xFF,40}, {G,0x0F,0x03,0x07, 2},  /* normal, ±250 dps */
    {G,0x10,0x04,0x07, 2},                         /* 200 Hz, BW 23 Hz, bit7 RO */
    {A,0x02,0x00,0x1D, 0},                         /* fatal/configuration errors */
    {G,0x34,0x00,0x30, 2}, {G,0x3D,0x00,0xFF, 2},  /* no external sync/tag */
    {G,0x3E,0x40,0xC3, 2}                          /* FIFO, XYZ only */
};
enum { N_SETTINGS = sizeof settings / sizeof settings[0] };
enum State { IDLE, ACC_STATUS, ACC_DATA, GYR_DEPTH, GYR_DATA, FLUSH, AUDIT };
static struct {
    enum State state;
    bool ready, have_a, have_g, poll_g, previous;
    uint8_t buf[6], check;
    uint32_t last_poll, last_check, observed, prev_a, prev_g;
    ImuSample sample;
} imu;

uint32_t platform_imu_errors(void) { return imu.sample.errors; }

static void delay_ms(unsigned ms)
{
    uint32_t then = platform_us();
    while (platform_us() - then < ms * 1000u) {}
}

static bool transfer(uint8_t addr, uint8_t reg, uint8_t *data, unsigned n, bool read)
{
    imu_begin(addr, reg, data, (uint8_t)n, read);
    int result;
    do { result = imu_progress(); } while (!result);
    return result > 0;
}

bool bmi088_init(void)
{
    imu.ready = false;
    delay_ms(40); /* gyro POR */
    for (unsigned i = 0; i < N_SETTINGS; ++i) {
        const Setting *s = &settings[i];
        uint8_t v = s->value;
        if (s->delay_ms) {
            if (!transfer(s->addr,s->reg,&v,1,false)) return false;
            delay_ms(s->delay_ms);
        }
        if (!transfer(s->addr,s->reg,&v,1,true) || (v & s->mask) != s->value)
            return false;
    }
    /* Discard any stale acceleration converted while configuring the gyro. */
    if (!transfer(A,0x12,imu.buf,6,true)) return false;
    imu.ready = true;
    imu.state = IDLE;
    imu.have_a = imu.have_g = imu.previous = imu.poll_g = false;
    imu.sample = (ImuSample){0};
    imu.check = 0;
    imu.last_poll = imu.last_check = platform_us();
    return true;
}

static void start(enum State state, unsigned addr, unsigned reg, unsigned n)
{
    imu.state = state;
    imu_begin((uint8_t)addr,(uint8_t)reg,imu.buf,(uint8_t)n,state != FLUSH);
}

static bool unpack(float out[3], float full_scale)
{
    for (unsigned i = 0; i < 3; ++i) {
        int32_t v = imu.buf[2*i] | ((int32_t)imu.buf[2*i+1] << 8);
        if (v >= 32768) v -= 65536;
        if (v >= 32767 || v <= -32768) return false; /* saturated */
        out[i] = (float)v * (full_scale / 32768.0f);
    }
    return true;
}

static uint32_t diff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

static bool pair(ImuSample *out, uint32_t now)
{
    ImuSample *s = &imu.sample;
    if (!imu.have_a || !imu.have_g) return false;
    uint32_t age_a = now - s->accel_us, age_g = now - s->gyro_us;
    s->skew_us = diff(age_a, age_g);
    if (s->skew_us > BMI_MAX_SKEW_US || age_a > BMI_MAX_AGE_US || age_g > BMI_MAX_AGE_US) {
        if (age_a >= age_g) imu.have_a = false;
        if (age_g >= age_a) imu.have_g = false;
        ++s->errors;
        return false;
    }
    imu.have_a = imu.have_g = false;
    if (imu.previous) {
        uint32_t da = s->accel_us - imu.prev_a, dg = s->gyro_us - imu.prev_g;
        if (da < PERIOD_US / 2u || dg < PERIOD_US / 2u) {
            ++s->errors;
            return false;
        }
        uint32_t ja = diff(da, PERIOD_US), jg = diff(dg, PERIOD_US);
        s->jitter_us = ja > jg ? ja : jg;
        /* Count missing pairs once even when both channels skipped a cycle. */
        uint32_t interval = da > dg ? da : dg;
        s->missed += (interval - PERIOD_US / 2u) / PERIOD_US;
    }
    imu.prev_a = s->accel_us;
    imu.prev_g = s->gyro_us;
    imu.previous = true;
    *out = *s;
    return true;
}

bool platform_imu(ImuSample *out)
{
    if (!out || !imu.ready) return false;
    uint32_t now = platform_us();
    ImuSample *s = &imu.sample;
    const Setting *cfg = &settings[imu.check];
    if (imu.state == IDLE) {
        if (now - imu.last_check >= 50000u) {
            imu.last_check = now;
            start(AUDIT,cfg->addr,cfg->reg,1);
        } else if (now - imu.last_poll >= POLL_US) {
            imu.last_poll = now;
            imu.poll_g = !imu.poll_g;
            if (imu.poll_g) start(GYR_DEPTH,G,0x0E,1);
            else start(ACC_STATUS,A,0x03,1);
        }
        return false;
    }
    int result = imu_progress();
    if (!result) return false;
    enum State done = imu.state;
    imu.state = IDLE;
    if (result < 0) {
        ++s->errors;
        imu.have_a = imu.have_g = false;
        return false;
    }
    switch (done) {
    case ACC_STATUS:
        if (imu.buf[0] & 0x80u) {
            imu.observed = now;
            start(ACC_DATA,A,0x12,6);
        }
        break;
    case GYR_DEPTH:
        if (imu.buf[0] == 1u) {
            /* Untagged XYZ FIFO frame, burst LSB first (§5.5.17). */
            imu.observed = now;
            start(GYR_DATA,G,0x3F,6);
        } else if (imu.buf[0]) {  /* queue backlog or overrun is stale */
            ++s->errors;
            imu.have_a = imu.have_g = false;
            imu.buf[0] = 0x40;
            start(FLUSH,G,0x3E,1);
        }
        break;
    case ACC_DATA:
        s->accel_us = imu.observed;
        imu.have_a = unpack(s->accel_g,6.0f);
        if (!imu.have_a) ++s->errors;
        return pair(out,now);
    case GYR_DATA:
        s->gyro_us = imu.observed;
        imu.have_g = unpack(s->gyro_dps,250.0f);
        if (!imu.have_g) ++s->errors;
        return pair(out,now);
    case AUDIT:
        if ((imu.buf[0] & cfg->mask) != cfg->value) {
            ++s->errors;
            imu.ready = false; /* require reinitialization after reset/config loss */
        }
        imu.check = (uint8_t)((imu.check + 1u) % N_SETTINGS);
        break;
    case FLUSH: case IDLE:
        break;
    }
    return false;
}
