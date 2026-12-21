#ifndef GIMBAL_HARDWARE_H
#define GIMBAL_HARDWARE_H
#include "motion.h"

/* Commissioning template. The release image never sends a motion/enable frame.
 * Populate only from measured wiring, travel, mounting and per-axis limits.
 * Select one hardware profile at compile time; no serial command alters this. */
static const Settings hardware = {
    .commissioned=false,
    .sign={0,0}, .rpm={0,0}, .start_side=1,
    .segment_ms={2960,880,2960},
    .mount={1,0,0, 0,1,0, 0,0,1},
    .control={
        .max_dt_s=.015, .imu_timeout_s=.016, .encoder_timeout_s=.04,
        .axis={
            {.kp=0, .ki=0, .kd=0, .integral_limit_dps=0, .motor_per_imu=1,
             .speed_dps=0, .accel_dps2=0, .step_deg=0, .min_deg=0, .max_deg=0, .following_deg=0},
            {.kp=0, .ki=0, .kd=0, .integral_limit_dps=0, .motor_per_imu=1,
             .speed_dps=0, .accel_dps2=0, .step_deg=0, .min_deg=0, .max_deg=0, .following_deg=0}
        }
    }
};
#endif
