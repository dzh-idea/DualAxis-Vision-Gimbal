#ifndef GIMBAL_APP_H
#define GIMBAL_APP_H
#include "fusion.h"
#include "motion.h"
#include "wire.h"
#include "bus.h"

typedef enum {
    OK, LINK_TIMEOUT, SENSOR, ENCODER, PERIOD, CONTROL, LOSS, OUT_OF_RANGE,
    ARRIVAL_TIMEOUT, IO_ERROR, SINGULARITY, BAD_TARGET, BUS_STALL
} Failure;

/* 120 ms of accepted camera latency, even at the estimator's shortest
 * accepted 2 ms interval. Yaw is unwrapped before storing samples. */
enum { HISTORY_LEN = 64 };
typedef struct {
    uint32_t us;
    double yaw, pitch;
} CapturePose;

typedef struct {
    Settings cfg;
    CapturePose history[HISTORY_LEN];
    unsigned next_pose, pose_count;
    Fusion imu;
    AttController outer;
    AttTarget goal;
    MotorBus bus;
    Motion plan;
    Decoder pi;
    Mode mode;
    Failure fault;
    int32_t home[2];
    double datum[2];
    uint32_t us, ms, remainder_us, last_control, controls, jitter_us, missed,
             skew_us, sensor_errors, reset_flags, io_errors, token, token_ms,
             last_beat, last_valid, frame_id, remote_ms, local_ms, drift_epoch_ms, last_pair,
             pair_us, oldest_us, scheduled_us;
    uint16_t rx_seq, tx_seq;
    bool session, has_frame, valid, tracking, ticket;
} Gimbal;

void gimbal_init(Gimbal *g, const Settings *cfg, uint32_t us, uint32_t reset_flags);
void gimbal_clock(Gimbal *g, uint32_t us);
void gimbal_sensor(Gimbal *g, const float acc[3], const float gyro[3],
                   uint32_t gyro_us, uint32_t acc_us);
void gimbal_tick(Gimbal *g);
void gimbal_fault(Gimbal *g, Failure why);
bool gimbal_receive(Gimbal *g, uint8_t v, Packet *ack);
void gimbal_telemetry(Gimbal *g, Packet *p);
#endif
