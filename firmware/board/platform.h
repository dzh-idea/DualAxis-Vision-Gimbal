#ifndef GIMBAL_PLATFORM_H
#define GIMBAL_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

enum { PORT_MOTOR, PORT_PI, PORT_DEBUG, PORT_COUNT };
typedef struct {
    float accel_g[3], gyro_dps[3];      /* sensor coordinates, before mount/bias */
    uint32_t accel_us, gyro_us;         /* local ready observation, modulo 2^32 */
    uint32_t missed, errors;            /* estimated dropped pairs, bad events */
    uint32_t jitter_us, skew_us;        /* last pair: worst |dt-5ms|, |ta-tg| */
} ImuSample;

bool platform_init(void);              /* false means IMU unavailable */
uint32_t platform_us(void);
uint32_t platform_reset_flags(void);   /* RCC_CSR snapshot before RMVF */
void platform_watchdog(void);          /* call only from healthy foreground */
bool platform_rx(unsigned port, uint8_t *byte);
bool platform_tx(unsigned port, const uint8_t *data, size_t len);
bool platform_tx_idle(unsigned port);  /* true after last stop bit */
uint32_t platform_errors(unsigned port);
/* Call continuously, not just at control ticks. Only true = a new valid pair. */
bool platform_imu(ImuSample *sample);
uint32_t platform_imu_errors(void); /* also available during a stream failure */
#endif
