#ifndef GIMBAL_BUS_H
#define GIMBAL_BUS_H
#include "f32c.h"

typedef bool (*BusSend)(void *ctx, const uint8_t *bytes, size_t length);
typedef struct {
    f32c_parser_t parser;
    f32c_angle_t candidate;
    uint32_t received_us;
    uint8_t reply_bytes;
    uint32_t stamp[2], count[2], pairs, timeouts, unexpected, request_us, idle_us, boot_us;
    int32_t feedback[2], pending[2], snapshot[2];
    uint16_t rpm[2];
    uint8_t awaiting, stage, slot, stopping, query;
    bool busy, online, enabled, ready, dirty, seen[2];
} MotorBus;

void bus_start(MotorBus *b, const uint16_t rpm[2]);
void bus_stop(MotorBus *b);
void bus_command(MotorBus *b, const int32_t pair[2]);
void bus_byte(MotorBus *b, uint8_t v, uint32_t us);
void bus_service(MotorBus *b, uint32_t us, bool tx_idle, BusSend send, void *ctx);
#endif
