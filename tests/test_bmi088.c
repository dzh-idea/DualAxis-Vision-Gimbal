/* Host-only I2C stand-in. Run the board's real BMI088 configuration, polling,
 * conversion and pairing code. No STM32 headers or physical interfaces. */
#include "imu_bus.h"
#include "board_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t acc[256], gyro[256];
static uint32_t clock_us, flushes;
static bool booting, fail_next, wrong_odr;
static ImuSample sample;
static struct {
    uint8_t *regs, reg, *data, n;
    uint32_t start;
    bool read;
} io;

uint32_t platform_us(void)
{
    if (booting) clock_us += 10; /* allow POR delays during boot */
    return clock_us;
}

void imu_begin(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t n, bool read)
{
    assert(addr == BMI_ACC_ADDR || addr == BMI_GYR_ADDR);
    io.regs = addr == BMI_ACC_ADDR ? acc : gyro;
    io.reg = reg;
    io.data = data;
    io.n = n;
    io.read = read;
    io.start = clock_us;
}

int imu_progress(void)
{
    if (booting) clock_us += 10;
    if (clock_us - io.start < (io.n == 6 ? 260u : 110u)) return 0;
    if (fail_next) { fail_next = false; return -1; }
    if (!io.read) {
        assert(io.n == 1);
        io.regs[io.reg] = *io.data;
        if (io.regs == gyro && io.reg == 0x3E) {
            gyro[0x0E] = 0;
            ++flushes;
        }
        return 1;
    }
    memcpy(io.data, &io.regs[io.reg], io.n);
    if (io.regs == acc && io.reg == 0x12) {
        assert(io.n == 6);
        acc[3] = 0; /* DRDY clears on burst */
    } else if (io.regs == gyro && io.reg == 0x3F) {
        assert(gyro[0x0E] == 1 && io.n == 6);
        gyro[0x0E] = 0;
    } else if (io.regs == gyro && io.reg == 0x10) {
        *io.data |= 0x80; /* read-only bit */
        if (wrong_odr) *io.data ^= 1;
    }
    return 1;
}

static bool boot(void)
{
    booting = true;
    bool ok = bmi088_init();
    booting = false;
    return ok;
}

static unsigned poll_for(uint32_t us)
{
    unsigned pairs = 0;
    while (us) {
        assert(us >= 10);
        us -= 10;
        clock_us += 10;
        if (platform_imu(&sample)) ++pairs;
    }
    return pairs;
}

static unsigned tick(void)
{
    acc[3] = 0x80;
    gyro[0x0E] = 1;
    return poll_for(5000);
}

/* One channel misses its middle conversion. Place the other channel
 * between conversions so both resulting pairs still pass the skew gate.
 * Poll the actual state machine instead of injecting paired timestamps. */
static void missed_conversion(bool missing_accel)
{
    assert(boot());
    ImuSample first = {0};
    unsigned count = 0;
    for (unsigned t = 0; t < 12000; t += 10) {
        if (t == 0 || t == 10000) {
            if (missing_accel) acc[3] = 0x80;
            else gyro[0x0E] = 1;
        }
        if (t == 2400 || t == 7400) {
            if (missing_accel) gyro[0x0E] = 1;
            else acc[3] = 0x80;
        }
        if (poll_for(10)) {
            ++count;
            if (count == 1) first = sample;
        }
    }
    assert(count == 2 && first.missed == 0 && sample.errors == 0);
    uint32_t da = sample.accel_us - first.accel_us;
    uint32_t dg = sample.gyro_us - first.gyro_us;
    uint32_t slow = missing_accel ? da : dg, regular = missing_accel ? dg : da;
    assert(slow >= 9000u && slow <= 11000u);
    assert(regular >= 4000u && regular <= 6000u);
    assert(sample.missed == 1);
}

int main(void)
{
    assert(!boot());
    acc[0] = 0x1E;
    assert(!boot());
    gyro[0] = 0x0F;
    wrong_odr = true;
    assert(!boot());
    wrong_odr = false;
    fail_next = true;
    assert(!boot());

    clock_us = UINT32_MAX - 500000u;
    assert(boot());
    assert(acc[0x40] == 0xA9 && gyro[0x10] == 0x04 && gyro[0x3E] == 0x40);
    acc[0x13] = 0x40;     /* +3 g */
    gyro[0x42] = 0xC0;    /* -125 dps */
    assert(tick() == 1);
    uint32_t first = sample.gyro_us;
    for (unsigned i = 0; i < 200; ++i) {
        assert(tick() == 1);
        assert(fabsf(sample.accel_g[0] - 3.0f) < 1e-6f);
        assert(fabsf(sample.gyro_dps[1] + 125.0f) < 1e-6f);
        assert(sample.skew_us <= BMI_MAX_SKEW_US && sample.jitter_us < 1000u);
    }
    assert(sample.gyro_us < first); /* TIM2 wrap */
    uint32_t elapsed = sample.gyro_us - first;
    assert(elapsed >= 999000u && elapsed <= 1001000u);
    assert(sample.errors == 0 && sample.missed == 0);
    /* Neither repeated reads nor a single refreshed channel are pairs. */
    assert(poll_for(5000) == 0);
    acc[3] = 0x80;
    assert(poll_for(4300) == 0);
    gyro[0x0E] = 1;
    assert(poll_for(1500) == 0); /* excessively skewed */
    assert(platform_imu_errors() > 0);
    assert(tick() == 1 && sample.missed > 0);

    uint32_t before = flushes;
    gyro[0x0E] = 0x82;         /* FIFO overrun */
    assert(poll_for(5000) == 0 && flushes == before + 1);
    gyro[0x0E] = 2;            /* backlog */
    assert(poll_for(5000) == 0 && flushes == before + 2);
    assert(tick() == 1);
    before = platform_imu_errors();
    fail_next = true;
    assert(poll_for(5000) == 0 && platform_imu_errors() > before);
    gyro[0x42] = 0x80;         /* saturated sample */
    assert(tick() == 0);
    gyro[0x42] = 0;
    assert(tick() == 1);
    acc[0x40] = 0xA8;          /* unexpected return to 100 Hz */
    assert(poll_for(730000) == 0);
    assert(tick() == 0);       /* configuration loss latched */
    assert(boot() && tick() == 1);
    missed_conversion(true);
    missed_conversion(false);
    puts("BMI088 mock: asymmetric gaps, identity/readback, 200 Hz, scale, wrap, skew, FIFO, I2C, clipping and audit passed");
    return 0;
}
