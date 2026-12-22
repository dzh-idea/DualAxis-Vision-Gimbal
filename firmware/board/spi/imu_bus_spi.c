#include "imu_bus_spi.h"
#include "board_config.h"
#include <string.h>

/* Bosch BST-BMI088-DS000-19, sections 3 and 6.1. The accelerometer
 * requires both a discarded startup transaction and a dummy byte per read. */
enum { XYZ_BYTES = 6, TIMEOUT_US = 1200 };
static const uint8_t prime_id[] = {0x80, 0, 0};
static struct {
    ImuSpiPort port;
    ImuSpiSelect target;
    uint32_t started;
    uint8_t tx[2 + XYZ_BYTES], rx[2 + XYZ_BYTES], count, offset;
    uint8_t *destination;
    bool selected, primed;
} bus;

bool imu_spi_bind(const ImuSpiPort *port)
{
    if (bus.target != IMU_SPI_IDLE) return false;
    bus.primed = false;
    bus.port = (ImuSpiPort){0};
    if (!port || !port->select || !port->exchange ||
        !port->select(port->context, IMU_SPI_IDLE)) return false;
    bus.port = *port;
    return true;
}

static bool expired(void)
{
    return platform_us() - bus.started >= TIMEOUT_US;
}

static int end_burst(bool complete)
{
    /* Deassert CS before exposing data. A failed release needs a new binding. */
    bool idle = bus.port.select(bus.port.context, IMU_SPI_IDLE);
    bus.selected = false;
    if (!idle) bus.port = (ImuSpiPort){0};
    if (!idle || !complete || expired()) {
        bus.target = IMU_SPI_IDLE;
        bus.primed = false;
        return -1;
    }
    if (!bus.primed) {
        bus.primed = true;
        return 0; /* CSB1 rose. The queued request starts on the next poll. */
    }
    if (bus.destination)
        memcpy(bus.destination, bus.rx + bus.offset, bus.count - bus.offset);
    if (bus.target == IMU_SPI_ACCEL && bus.tx[0] == 0x7E && bus.tx[1] == 0xB6)
        bus.primed = false; /* accelerometer soft reset */
    bus.target = IMU_SPI_IDLE;
    return 1;
}

void imu_begin(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len, bool read)
{
    if (bus.target != IMU_SPI_IDLE) {
        (void)end_burst(false); /* overlapping requests invalidate both */
        return;
    }
    if (!bus.port.exchange || !data || !len || len > XYZ_BYTES ||
        (!read && len != 1) || reg + len > 0x80 ||
        (addr != BMI_ACC_ADDR && addr != BMI_GYR_ADDR)) return;
    /* A partial FIFO burst discards the rest of the XYZ frame (§5.5.17). */
    if (addr == BMI_GYR_ADDR && reg == 0x3F && (!read || len != XYZ_BYTES)) return;

    /* The old bus addresses are logical selectors only, never MOSI bytes. */
    bus.target = addr == BMI_ACC_ADDR ? IMU_SPI_ACCEL : IMU_SPI_GYRO;
    bus.started = platform_us();
    bus.offset = read && bus.target == IMU_SPI_ACCEL ? 2 : 1;
    bus.count = bus.offset + len;
    bus.destination = read ? data : NULL;
    bus.tx[0] = read ? (uint8_t)(reg | 0x80u) : reg;
    if (read) memset(bus.tx + 1, 0, bus.count - 1);
    else bus.tx[1] = *data;
}

int imu_progress(void)
{
    if (bus.target == IMU_SPI_IDLE) return -1;
    if (expired()) return end_burst(false);
    if (!bus.selected) {
        ImuSpiSelect part = bus.primed ? bus.target : IMU_SPI_ACCEL;
        if (!bus.port.select(bus.port.context, part) || expired())
            return end_burst(false);
        bus.selected = true;
    }
    const uint8_t *tx = bus.primed ? bus.tx : prime_id;
    uint8_t count = bus.primed ? bus.count : (uint8_t)sizeof prime_id;
    int done = bus.port.exchange(bus.port.context, tx, bus.rx, count);
    if (!done && !expired()) return 0;
    return end_burst(done == count);
}
