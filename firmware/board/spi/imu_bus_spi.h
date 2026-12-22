#ifndef GIMBAL_IMU_BUS_SPI_H
#define GIMBAL_IMU_BUS_SPI_H

#include "imu_bus.h"

/* Optional four-wire transport for the single foreground BMI088 driver.
 * Link this backend instead of imu_bus.c. No MCU pin assignments are implied. */
typedef enum { IMU_SPI_IDLE, IMU_SPI_ACCEL, IMU_SPI_GYRO } ImuSpiSelect;

typedef struct {
    void *context;
    /* Select exactly one part. IDLE must stop any pending exchange, end all
     * buffer access and release both selects even on an error or timeout. */
    bool (*select)(void *context, ImuSpiSelect part);
    /* Start once, then poll the same full-duplex burst while CS stays low.
     * Return 0 while pending, the byte count on completion, or <0 on error.
     * Both callbacks must be bounded and must not re-enter the driver. */
    int (*exchange)(void *context, const uint8_t *tx, uint8_t *rx, uint8_t count);
} ImuSpiPort;

/* Bind after configuring the port and before bmi088_init(), including after
 * sensor power loss. The table is copied. Its context must remain valid. */
bool imu_spi_bind(const ImuSpiPort *port);

#endif
