#include "attitude.h"
#include <math.h>

static bool positive(double x) { return isfinite(x) && x > 0.0; }
static bool nonnegative(double x) { return isfinite(x) && x >= 0.0; }
static double clip(double x, double low, double high)
{
    return x < low ? low : (x > high ? high : x);
}

static bool valid_axis(const AttAxisConfig *a)
{
    return nonnegative(a->kp) && nonnegative(a->ki) && nonnegative(a->kd)
        && nonnegative(a->integral_limit_dps) && positive(fabs(a->motor_per_imu))
        && positive(a->speed_dps) && positive(a->accel_dps2) && positive(a->step_deg)
        && isfinite(a->min_deg) && isfinite(a->max_deg) && a->min_deg < a->max_deg
        && nonnegative(a->following_deg);
}

static bool fresh(const AttConfig *cfg, const AttFeedback *fb)
{
    if (!fb || !fb->imu_ok || !fb->encoder_ok ||
        !nonnegative(fb->imu_age_s) || fb->imu_age_s > cfg->imu_timeout_s ||
        !nonnegative(fb->encoder_age_s) || fb->encoder_age_s > cfg->encoder_timeout_s)
        return false;

    for (int i = 0; i < ATT_AXES; ++i) {
        const AttAxisConfig *a = &cfg->axis[i];
        if (!isfinite(fb->imu_deg[i]) || !isfinite(fb->gyro_dps[i]) ||
            !isfinite(fb->encoder_deg[i]) || fb->encoder_deg[i] < a->min_deg ||
            fb->encoder_deg[i] > a->max_deg)
            return false;
    }
    return true;
}

void att_disarm(AttController *c)
{
    if (c) c->armed = false;
}

bool att_arm(AttController *c, const AttConfig *cfg, const AttFeedback *fb)
{
    if (!c) return false;
    att_disarm(c);
    if (!cfg || !positive(cfg->max_dt_s) || !positive(cfg->imu_timeout_s)
        || !positive(cfg->encoder_timeout_s) || !fresh(cfg, fb))
        return false;
    for (int i = 0; i < ATT_AXES; ++i)
        if (!valid_axis(&cfg->axis[i])) return false;

    AttController next = { .armed = true, .cfg = *cfg };
    for (int i = 0; i < ATT_AXES; ++i) next.position_deg[i] = fb->encoder_deg[i];
    *c = next;
    return true;
}

static bool update_axis(AttController *s, const AttTarget *g,
                        const AttFeedback *fb, double dt, int i)
{
    const AttAxisConfig *a = &s->cfg.axis[i];
    const double x = s->position_deg[i], v = s->rate_dps[i];
    const double measured = fb->encoder_deg[i];
    if (a->following_deg > 0 && fabs(x - measured) > a->following_deg) return false;

    double e = g->target_deg[i] - fb->imu_deg[i];
    if (!isfinite(e)) return false;
    if (!g->continuous[i]) e = remainder(e, 360.0);
    const double old_i = s->integral_dps[i];
    const double trial = old_i + a->ki * e * dt;
    if (!isfinite(trial)) return false;
    const double next_i = clip(trial, -a->integral_limit_dps, a->integral_limit_dps);
    const double demand = a->motor_per_imu *
        (a->kp * e + next_i - a->kd * fb->gyro_dps[i]);
    if (!isfinite(demand)) return false;

    /* Hard speed, step and travel constraints take priority over slew. */
    const double dv = a->accel_dps2 * dt;
    const double cap = fmin(a->speed_dps, a->step_deg / dt);
    const double speed = clip(clip(demand, v - dv, v + dv), -cap, cap);
    const double pos = clip(x + speed * dt, a->min_deg, a->max_deg);
    if (a->following_deg > 0 && fabs(pos - measured) > a->following_deg)
        return false;

    /* Conditional integration: freeze only if the error pushes farther into
     * saturation. Compute applied rate before any downstream quantization. */
    const double actual = (pos - x) / dt;
    if (!isfinite(actual)) return false;
    const double residual = demand - actual;
    if (fabs(residual) < 1e-8 || residual * a->motor_per_imu * (next_i - old_i) <= 0)
        s->integral_dps[i] = next_i;
    s->rate_dps[i] = actual;
    s->position_deg[i] = pos;
    return true;
}

bool att_step(AttController *c, const AttTarget *goal, const AttFeedback *fb,
              double dt_s)
{
    if (!c || !c->armed) return false;
    if (!goal || !positive(dt_s) || dt_s > c->cfg.max_dt_s || !fresh(&c->cfg, fb)) {
        att_disarm(c);
        return false;
    }
    /* Commit yaw and pitch together. A bad pitch must not publish a new yaw. */
    AttController next = *c;
    for (int i = 0; i < ATT_AXES; ++i) {
        if (!update_axis(&next, goal, fb, dt_s, i)) {
            att_disarm(c);
            return false;
        }
    }
    *c = next;
    return true;
}
