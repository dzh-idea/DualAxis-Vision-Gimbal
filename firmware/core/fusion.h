#ifndef GIMBAL_FUSION_H
#define GIMBAL_FUSION_H
#include <stdbool.h>
#include <stdint.h>

/* Body frame: forward, right, down. Accelerometers measure specific force. */
typedef struct {
    double q[4], bias[3], last_yaw, yaw, pitch, rate[2];
    uint32_t us, count, steady;
    bool ready, singular;
} Fusion;
bool mount_valid(const float m[9]);
bool fusion_update(Fusion *f, const float mount[9], const float accel_g[3],
                   const float gyro_dps[3], uint32_t us);
#endif
