/* Only for the host-side optical loop test. No UART, drivers or real devices.
 * stdin: new-target flag and camera-relative yaw/pitch corrections in degrees.
 * stdout: simulated optical angles after four 10 ms steps. */
#include "attitude.h"
#include "f32c.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* Independent, deliberately strict mock of the actuator position receiver. */
static double position_wire(int id, double motor_deg)
{
    uint8_t b[9];
    if (f32c_position((uint8_t)id, (int32_t)lround(motor_deg * 10), b, 9) != 9)
        exit(2);
    unsigned check = 0;
    for (int j = 0; j <= 7; ++j) check ^= b[j];
    if (check || b[0] != 0x7A || b[1] != id || b[2] != 2 || b[8] != 0x7B)
        exit(3);
    double value = b[3] >= 128 ? (int)b[3] - 256 : b[3];
    for (int j = 4; j < 7; ++j) value = value * 256 + b[j];
    return value / 10.0;
}

int main(void)
{
    const AttAxisConfig axis = {
        .kp = 5, .ki = 0, .kd = 0.12, .integral_limit_dps = 0,
        .motor_per_imu = 1, .speed_dps = 40, .accel_dps2 = 250,
        .step_deg = 0.5, .min_deg = -45, .max_deg = 45, .following_deg = 4
    };
    AttConfig cfg = { .axis = {axis,axis}, .max_dt_s = 0.02,
                      .imu_timeout_s = 0.03, .encoder_timeout_s = 0.04 };
    cfg.axis[1].motor_per_imu = -1;
    AttController c = {0};
    AttFeedback f = {.imu_ok = true, .encoder_ok = true};
    AttTarget g = {0};
    if (!att_arm(&c, &cfg, &f)) return 4;
    int valid;
    double delta[2];
    while (scanf("%d %lf %lf", &valid, &delta[0], &delta[1]) == 3) {
        /* Convert each vision update to one absolute goal, hold on loss. */
        for (int i = 0; i < 2; ++i)
            g.target_deg[i] = f.imu_deg[i] + (valid ? delta[i] : 0.0);
        for (int step = 0; step < 4; ++step) {
            if (!att_step(&c, &g, &f, 0.01)) return 5;
            for (int i = 0; i < 2; ++i) {
                const double cmd = position_wire(i + 1, c.position_deg[i]);
                const double prev = f.imu_deg[i];
                /* First order actuator, ideal angular observations. */
                f.encoder_deg[i] += 0.4 * (cmd - f.encoder_deg[i]);
                f.imu_deg[i] = (i ? -1 : 1) * f.encoder_deg[i];
                f.gyro_dps[i] = (f.imu_deg[i] - prev) / 0.01;
            }
        }
        printf("%.8f %.8f\n", f.imu_deg[0], f.imu_deg[1]);
        fflush(stdout);
    }
    return feof(stdin) ? 0 : 6;
}
