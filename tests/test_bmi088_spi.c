/* Host-only full-duplex port. Run against both the SPI transport and the
 * production BMI088 acquisition code, with no STM32 or device interfaces. */
#include "spi/imu_bus_spi.h"
#include "board_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t clock_us;
static bool booting;
static struct {
    uint8_t acc[128], gyro[128], fifo[6];
    ImuSpiSelect part;
    const uint8_t *tx;
    uint8_t *rx, count;
    unsigned starts, primes, bursts, frames, flushes;
    bool spi, pending, fail_select, fail_release, short_read, fail_io, late;
} chip;

uint32_t platform_us(void)
{
    if (booting) clock_us += 5;
    return clock_us;
}

static bool select_part(void *ctx, ImuSpiSelect part)
{
    assert(ctx == &chip);
    if (part == IMU_SPI_IDLE) {
        if (chip.part == IMU_SPI_ACCEL) chip.spi = true; /* rising CSB1 */
        chip.part = IMU_SPI_IDLE;
        chip.pending = false;
        return !chip.fail_release;
    }
    assert(chip.part == IMU_SPI_IDLE && !chip.pending);
    assert(part == IMU_SPI_ACCEL || part == IMU_SPI_GYRO);
    chip.part = part;
    ++chip.starts;
    return !chip.fail_select;
}

static int exchange(void *ctx, const uint8_t *tx, uint8_t *rx, uint8_t n)
{
    assert(ctx == &chip && chip.part != IMU_SPI_IDLE);
    if (!chip.pending) {
        chip.pending = true;
        chip.tx = tx;
        chip.rx = rx;
        chip.count = n;
        return 0; /* force a second poll under the same chip select */
    }
    assert(tx == chip.tx && rx == chip.rx && n == chip.count && n >= 2 && n <= 8);
    chip.pending = false;
    memset(rx, 0xD5, n); /* poison command and dummy positions */
    if (chip.fail_io) return -1;
    if (chip.short_read) return n - 1;
    if (chip.late) clock_us += 1201;
    bool acc = chip.part == IMU_SPI_ACCEL;
    uint8_t *regs = acc ? chip.acc : chip.gyro;
    uint8_t reg = tx[0] & 0x7Fu;
    if (!chip.spi) {
        assert(acc && tx[0] == 0x80 && n == 3);
        ++chip.primes;
        return n; /* all data invalid until CSB1 rises */
    }
    if (!(tx[0] & 0x80u)) {
        assert(n == 2);
        regs[reg] = tx[1];
        if (!acc && reg == 0x3E) {
            chip.gyro[0x0E] = 0;
            ++chip.flushes;
        }
        return n;
    }

    const unsigned offset = acc ? 2u : 1u;
    for (unsigned i = 1; i < n; ++i) assert(tx[i] == 0);
    if (!acc && reg == 0x3F) {
        /* FIFO data is a fixed register, not a run of seven addresses. */
        assert(n == 7 && chip.gyro[0x0E] == 1);
        memcpy(rx + 1, chip.fifo, 6);
        chip.gyro[0x0E] = 0;
        ++chip.frames;
    } else {
        assert(n > offset && reg + n - offset <= 128);
        memcpy(rx + offset, regs + reg, n - offset);
        if (acc && reg == 0x12) {
            assert(n == 8);
            chip.acc[3] = 0;
            ++chip.bursts;
        }
        if (!acc && reg == 0x10) rx[1] |= 0x80;
    }
    return n;
}

static const ImuSpiPort port = { &chip, select_part, exchange };

static int run(uint8_t device, uint8_t reg, uint8_t *data, uint8_t len, bool read)
{
    imu_begin(device, reg, data, len, read);
    for (unsigned i = 0; i < 8; ++i) {
        int done = imu_progress();
        if (done) {
            assert(!chip.pending && chip.part == IMU_SPI_IDLE);
            return done;
        }
    }
    assert(0 && "request did not terminate");
    return -1;
}

static void transactions(void)
{
    uint8_t v = 0xAE;
    ImuSpiPort incomplete = { &chip, select_part, NULL };
    assert(!imu_spi_bind(NULL) && !imu_spi_bind(&incomplete));
    assert(run(BMI_ACC_ADDR, 0, &v, 1, true) < 0 && v == 0xAE);
    assert(imu_spi_bind(&port));
    chip.acc[0] = 0x1E;
    chip.gyro[0] = 0x0F;
    assert(run(BMI_ACC_ADDR, 0, &v, 1, true) == 1 && v == 0x1E);
    assert(chip.starts == 2 && chip.primes == 1);
    assert(run(BMI_GYR_ADDR, 0, &v, 1, true) == 1 && v == 0x0F);
    assert(chip.starts == 3 && chip.count == 2);
    uint8_t temp[] = {0, 0};
    chip.acc[0x22] = 0xFF;
    chip.acc[0x23] = 0xE0;
    assert(run(BMI_ACC_ADDR, 0x22, temp, 2, true) == 1);
    assert(chip.count == 4 && temp[0] == 0xFF && temp[1] == 0xE0);

    unsigned starts = chip.starts;
    assert(run(0, 0, &v, 1, true) < 0);
    assert(run(BMI_ACC_ADDR, 0x80, &v, 1, true) < 0);
    assert(run(BMI_ACC_ADDR, 0x7F, temp, 2, true) < 0);
    assert(run(BMI_GYR_ADDR, 0, NULL, 1, true) < 0);
    assert(run(BMI_ACC_ADDR, 0, &v, 0, true) < 0);
    assert(run(BMI_ACC_ADDR, 0, &v, 7, true) < 0);
    assert(run(BMI_ACC_ADDR, 0, temp, 2, false) < 0);
    assert(run(BMI_GYR_ADDR, 0x3F, &v, 1, true) < 0);
    assert(chip.starts == starts);

    /* The first read after an accelerometer reset needs a new CSB1 edge. */
    v = 0xB6;
    assert(run(BMI_ACC_ADDR, 0x7E, &v, 1, false) == 1);
    chip.spi = false;
    clock_us += 2000;
    assert(run(BMI_ACC_ADDR, 0, &v, 1, true) == 1 && v == 0x1E);
    assert(chip.primes == 2);

    /* No partial receive bytes may escape, even after the clock wraps. */
    v = 0xAA;
    clock_us = UINT32_MAX - 22u;
    imu_begin(BMI_GYR_ADDR, 0, &v, 1, true);
    assert(imu_progress() == 0 && !imu_spi_bind(&port));
    clock_us += 1200;
    assert(imu_progress() < 0 && !chip.pending && chip.part == IMU_SPI_IDLE);
    imu_begin(BMI_ACC_ADDR, 0, &v, 1, true);
    assert(imu_progress() == 0);
    imu_begin(BMI_GYR_ADDR, 0, &v, 1, true);
    assert(imu_progress() < 0 && chip.part == IMU_SPI_IDLE);
    bool *failures[] = { &chip.fail_select, &chip.fail_io, &chip.short_read,
                         &chip.late, &chip.fail_release };
    for (unsigned i = 0; i < sizeof failures / sizeof failures[0]; ++i) {
        uint8_t id;
        assert(run(BMI_GYR_ADDR, 0, &id, 1, true) == 1 && id == 0x0F);
        *failures[i] = true;
        assert(run(BMI_ACC_ADDR, 0, &v, 1, true) < 0 && v == 0xAA);
        *failures[i] = false;
    }
    starts = chip.starts;
    assert(run(BMI_GYR_ADDR, 0, &v, 1, true) < 0 && chip.starts == starts);
    assert(imu_spi_bind(&port));
    assert(run(BMI_GYR_ADDR, 0, &v, 1, true) == 1 && v == 0x0F);
}

static bool boot(void)
{
    booting = true;
    bool ok = bmi088_init();
    booting = false;
    return ok;
}

static ImuSample s;
static unsigned poll(unsigned steps)
{
    unsigned pairs = 0;
    while (steps--) {
        clock_us += 10;
        if (platform_imu(&s)) ++pairs;
    }
    return pairs;
}

static unsigned tick(void)
{
    chip.acc[3] = 0x80;
    chip.gyro[0x0E] = 1;
    return poll(500);
}

static void acquisition(void)
{
    memset(&chip, 0, sizeof chip);
    assert(imu_spi_bind(&port));
    assert(!boot());
    chip.acc[0] = 0x1E;
    assert(!boot());
    chip.gyro[0] = 0x0F;
    clock_us = UINT32_MAX - 440000u;
    assert(boot());
    assert(chip.primes == 1 && chip.bursts == 1);
    assert(chip.acc[0x7D] == 4 && chip.acc[0x7C] == 0);
    assert(chip.acc[0x40] == 0xA9 && chip.acc[0x41] == 1);
    assert(chip.gyro[0x10] == 4 && chip.gyro[0x0F] == 3 && chip.gyro[0x3E] == 0x40);

    /* Asymmetric bytes and signs catch dummy-byte, endian and axis errors. */
    const uint8_t a[] = {0x34, 0x12, 0, 0xE0, 0, 0x20};
    const uint8_t g[] = {0, 0xC0, 0, 0x20, 0xFF, 0xFF};
    memcpy(chip.acc + 0x12, a, 6);
    memcpy(chip.fifo, g, 6);
    assert(tick() == 1);
    uint32_t first = s.gyro_us;
    for (unsigned i = 0; i < 200; ++i) {
        assert(tick() == 1);
        assert(s.accel_g[0] == 4660 * 6.0f / 32768);
        assert(s.accel_g[1] == -1.5f && s.accel_g[2] == 1.5f);
        assert(s.gyro_dps[0] == -125 && s.gyro_dps[1] == 62.5f);
        assert(s.gyro_dps[2] == -250.0f / 32768);
        assert(s.skew_us <= BMI_MAX_SKEW_US && s.jitter_us < 1000);
    }
    assert(s.gyro_us < first && s.errors == 0 && s.missed == 0);
    uint32_t elapsed = s.gyro_us - first;
    assert(elapsed >= 999000 && elapsed <= 1001000);
    assert(chip.frames == 201 && chip.bursts == 202);
    assert(poll(500) == 0);
    unsigned before = chip.flushes;
    chip.gyro[0x0E] = 0x82;
    assert(poll(500) == 0 && chip.flushes == before + 1);
    chip.fifo[1] = 0x80;
    assert(tick() == 0);
    chip.fifo[1] = 0xC0;
    assert(tick() == 1);
    chip.gyro[0x10] = 0x05;
    assert(poll(75000) == 0 && tick() == 0);
    assert(boot() && tick() == 1);
    printf("SPI fixture: 200 intervals in %lu simulated us, FIFO and range checks passed\n",
           (unsigned long)elapsed);
}

int main(void)
{
    transactions();
    acquisition();
    puts("BMI088 SPI host checks passed (no device access)");
    return 0;
}
