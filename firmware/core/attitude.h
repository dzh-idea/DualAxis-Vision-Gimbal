#ifndef GIMBAL_ATTITUDE_H
#define GIMBAL_ATTITUDE_H

#include <stdbool.h>

/* Portable outer loop. No I/O, physical enable, or device-specific gains.
 * Axis index 0 = yaw, 1 = pitch. All angles in degrees, times in seconds.
 * Motor positions are continuous, relative to the same datum as the limits. */
enum { ATT_YAW, ATT_PITCH, ATT_AXES };
typedef struct {
    double kp, ki, kd;            /* 1/s, 1/s², dimensionless gyro damping */
    double integral_limit_dps;    /* bound on the integral contribution */
    double motor_per_imu;         /* signed motor deg per camera deg */
    double speed_dps, accel_dps2, step_deg;
    double min_deg, max_deg, following_deg; /* following_deg = 0 disables check */
} AttAxisConfig;

typedef struct {
    AttAxisConfig axis[ATT_AXES];
    double max_dt_s, imu_timeout_s, encoder_timeout_s;
} AttConfig;

typedef struct {
    bool imu_ok, encoder_ok; /* both axes valid, calibrated and synchronized */
    double imu_age_s, encoder_age_s; /* use the oldest sample in each pair */
    double imu_deg[ATT_AXES], gyro_dps[ATT_AXES], encoder_deg[ATT_AXES];
} AttFeedback;

typedef struct {
    double target_deg[ATT_AXES];
    bool continuous[ATT_AXES]; /* true requires BOTH target and IMU unwrapped */
} AttTarget;

typedef struct {
    bool armed;
    AttConfig cfg;
    double position_deg[ATT_AXES], rate_dps[ATT_AXES], integral_dps[ATT_AXES];
} AttController;

/* Start with AttController c = {0}. Only an explicit arm accepts a new
 * calibration and re-seeds both positions from fresh encoder readings.
 * On false, DO NOT transmit c.position_deg. Invoke the platform fault handler.
 * No successful step is possible after a fault without another explicit arm. */
bool att_arm(AttController *c, const AttConfig *cfg, const AttFeedback *fb);
void att_disarm(AttController *c);
bool att_step(AttController *c, const AttTarget *goal, const AttFeedback *fb,
              double dt_s);

#endif
