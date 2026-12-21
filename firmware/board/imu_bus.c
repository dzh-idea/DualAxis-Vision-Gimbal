#include "imu_bus.h"
#include "board_config.h"
#include "stm32g4xx_ll_i2c.h"

/* Register pointer, repeated START, burst read, STOP. Runtime uses bounded
 * foreground polling; interrupts keep draining UARTs even during IMU boot. */
static struct {
    uint32_t start, slave;
    uint8_t reg, *bytes, size, index;
    bool read, pointer_sent, restarted, started;
} bus;

void imu_begin(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len, bool read)
{
    bus.start = platform_us();
    bus.slave = (uint32_t)addr << 1;
    bus.reg = reg;
    bus.bytes = data;
    bus.size = len;
    bus.read = read;
    bus.index = 0;
    bus.pointer_sent = bus.restarted = bus.started = false;
}

static int bus_error(void)
{
    /* Drop the current transfer. Re-initialize after at least 3 APB cycles
     * with PE low. A bus physically held low still fails by timeout. */
    LL_I2C_Disable(I2C1);
    (void)I2C1->CR1;
    (void)I2C1->CR1;
    (void)I2C1->CR1;
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
                I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    I2C1->CR2 = 0;
    LL_I2C_SetTiming(I2C1, IMU_TIMING);
    LL_I2C_Enable(I2C1);
    return -1;
}

int imu_progress(void)
{
    const uint32_t status = I2C1->ISR;
    if (platform_us() - bus.start > 1200u ||
        (status & (I2C_ISR_NACKF | I2C_ISR_ARLO | I2C_ISR_BERR | I2C_ISR_OVR)))
        return bus_error();
    if (!bus.started) {
        if (status & I2C_ISR_BUSY) return 0;
        LL_I2C_HandleTransfer(I2C1, bus.slave, LL_I2C_ADDRSLAVE_7BIT,
                              bus.read ? 1u : bus.size + 1u,
                              bus.read ? LL_I2C_MODE_SOFTEND : LL_I2C_MODE_AUTOEND,
                              LL_I2C_GENERATE_START_WRITE);
        bus.started = true;
        return 0;
    }
    if (status & I2C_ISR_TXIS) {
        if (!bus.pointer_sent) {
            LL_I2C_TransmitData8(I2C1, bus.reg);
            bus.pointer_sent = true;
        } else if (!bus.read && bus.index < bus.size)
            LL_I2C_TransmitData8(I2C1, bus.bytes[bus.index++]);
        else return bus_error();
    } else if ((status & I2C_ISR_TC) && bus.read && !bus.restarted) {
        LL_I2C_HandleTransfer(I2C1, bus.slave, LL_I2C_ADDRSLAVE_7BIT,
                              bus.size, LL_I2C_MODE_AUTOEND,
                              LL_I2C_GENERATE_RESTART_7BIT_READ);
        bus.restarted = true;
    } else if (status & I2C_ISR_RXNE) {
        if (bus.index >= bus.size || !bus.restarted) return bus_error();
        bus.bytes[bus.index++] = LL_I2C_ReceiveData8(I2C1);
    }
    if (status & I2C_ISR_STOPF) {
        LL_I2C_ClearFlag_STOP(I2C1);
        return bus.index == bus.size ? 1 : bus_error();
    }
    return 0;
}
