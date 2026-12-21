#include "attitude.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/* Synthetic gains and limits, used for unit tests only. */
static AttConfig fixture(void)
{
    AttAxisConfig axis = {
        .kp = 3, .ki = 0.5, .kd = 0.2, .integral_limit_dps = 2,
        .motor_per_imu = 1, .speed_dps = 60, .accel_dps2 = 1000, .step_deg = 0.5,
        .min_deg = -720, .max_deg = 720, .following_deg = 4
    };
    AttConfig cfg = { .axis = {axis, axis}, .max_dt_s = 0.02,
                      .imu_timeout_s = 0.03, .encoder_timeout_s = 0.04 };
    cfg.axis[ATT_PITCH].motor_per_imu = -1;
    return cfg;
}

static void dynamics(void)
{
    AttController c = {0};
    AttConfig cfg = fixture();
    AttFeedback f = {.imu_ok = true, .encoder_ok = true};
    AttTarget g = {.target_deg = {90,90}};
    assert(!att_step(&c, &g, &f, 0.01));
    assert(att_arm(&c, &cfg, &f));
    assert(att_step(&c, &g, &f, 0.01));
    assert(fabs(c.position_deg[0] - 0.1) < 1e-9);
    assert(fabs(c.position_deg[1] + 0.1) < 1e-9);
    assert(c.integral_dps[0] == 0); /* acceleration saturation */
    for (int n = 0; n < 1000; ++n) {
        for (int i = 0; i < ATT_AXES; ++i) {
            const double sign = i == ATT_YAW ? 1 : -1;
            f.encoder_deg[i] = c.position_deg[i]; /* ideal motor response */
            f.imu_deg[i] = sign * c.position_deg[i];
            f.gyro_dps[i] = sign * c.rate_dps[i];
        }
        assert(att_step(&c, &g, &f, 0.01));
        for (int i = 0; i < ATT_AXES; ++i) {
            assert(fabs(c.position_deg[i] - f.encoder_deg[i]) <= 0.500001);
            assert(fabs(c.integral_dps[i]) <= 2);
        }
    }
    assert(fabs(f.imu_deg[0] - 90) < 0.5 && fabs(f.imu_deg[1] - 90) < 0.5);
    g = (AttTarget){0};
    f = (AttFeedback){.imu_ok = true, .encoder_ok = true, .gyro_dps = {10,0}};
    assert(att_arm(&c, &cfg, &f) && att_step(&c, &g, &f, 0.01));
    assert(fabs(c.rate_dps[0] + 2) < 1e-9);
}

static void paths(void)
{
    AttController c = {0};
    AttConfig cfg = fixture();
    AttFeedback f = {.imu_ok = true, .encoder_ok = true, .imu_deg = {-120,0}};
    AttTarget g = {.target_deg = {120,0}};
    assert(att_arm(&c, &cfg, &f) && att_step(&c, &g, &f, 0.01));
    assert(c.position_deg[0] < 0); /* shortest arc -120 */
    g.continuous[0] = true;
    assert(att_arm(&c, &cfg, &f) && att_step(&c, &g, &f, 0.01));
    assert(c.position_deg[0] > 0); /* requested arc +240 */
    f.encoder_deg[0] = 719.99;
    assert(att_arm(&c, &cfg, &f) && att_step(&c, &g, &f, 0.01));
    assert(c.position_deg[0] == 720);
}

static void faults(void)
{
    AttController c = {0};
    AttConfig cfg = fixture();
    AttFeedback f = {.imu_ok = true, .encoder_ok = true};
    AttTarget g = {.target_deg = {15,15}};
    assert(att_arm(&c, &cfg, &f));
    f.imu_age_s = 0.05;
    assert(!att_step(&c, &g, &f, 0.01) && !c.armed);
    f.imu_age_s = 0;
    f.encoder_deg[0] = 37;
    assert(!att_step(&c, &g, &f, 0.01));
    assert(att_arm(&c, &cfg, &f) && c.position_deg[0] == 37);
    f.encoder_deg[1] = -8;
    assert(!att_step(&c, &g, &f, 0.01) && c.position_deg[0] == 37);
    assert(att_arm(&c, &cfg, &f) && !att_step(&c, &g, &f, 0.03));
    g.target_deg[1] = NAN;
    assert(att_arm(&c, &cfg, &f) && !att_step(&c, &g, &f, 0.01));
    f.encoder_age_s = 0.1;
    assert(!att_arm(&c, &cfg, &f));
    f.encoder_age_s = 0;
    cfg.axis[1].motor_per_imu = 0;
    assert(!att_arm(&c, &cfg, &f));
}

int main(void)
{
    dynamics();
    paths();
    faults();
    puts("attitude: offline checks passed");
    return 0;
}
