#ifndef GIMBAL_SIMULATION_H
#define GIMBAL_SIMULATION_H
#include "motion.h"
#ifdef __arm__
#error Host simulation is never a board profile
#endif

static const Settings simulation={
    .commissioned=true, .sign={1,-1}, .start_side=1, .rpm={25,20},
    .segment_ms={2960,880,2960},
    .mount={1,0,0, 0,1,0, 0,0,1},
    .control={
        .max_dt_s=.015, .imu_timeout_s=.016, .encoder_timeout_s=.04,
        .axis={
            {.kp=9, .ki=.15, .kd=.12, .integral_limit_dps=1, .motor_per_imu=1,
             .speed_dps=130, .accel_dps2=250, .step_deg=1.5,
             .min_deg=-720, .max_deg=720, .following_deg=8},
            {.kp=9, .ki=.15, .kd=.12, .integral_limit_dps=1, .motor_per_imu=1,
             .speed_dps=100, .accel_dps2=450, .step_deg=1.2,
             .min_deg=-720, .max_deg=720, .following_deg=8}
        }
    }
};
#endif
