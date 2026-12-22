#ifndef GIMBAL_MOTION_H
#define GIMBAL_MOTION_H
#include "attitude.h"
#include <stdint.h>

typedef enum { DISARMED, DRY_RUN, HOLD, TRACK, SCAN, ENDURANCE, FAULT, ROTATE } Mode;
typedef struct {
    AttConfig control;
    float mount[9];
    int sign[2], start_side;
    uint16_t rpm[2];
    uint32_t segment_ms[3];
    bool commissioned;
} Settings;
typedef struct {
    uint8_t phase;
    uint16_t point;
    uint32_t started_ms, leg_ms, dwell_ms, profile_us;
    bool dwelling;
    double goal[2];
} Motion;
bool motion_allowed(const Settings *s, Mode mode);
bool motion_tick(Motion *m, Mode mode, const Settings *s, const AttFeedback *f,
                 uint32_t ms, uint32_t period_us, double out[2]);
#endif
