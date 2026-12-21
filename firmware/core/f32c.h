#ifndef GIMBAL_F32C_H
#define GIMBAL_F32C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Byte codec only. The bus owner handles commissioning, angle limits, timing
 * (115200 8N1, whole frames, >= 1 ms idle between transmissions) and timeouts.
 * The driver has no command ACK. Never interpret a successful encode as motion. */
enum {
    F32C_YAW = 1, F32C_PITCH = 2,
    F32C_QUERY_LEN = 6, F32C_POSITION_LEN = 9, F32C_FEEDBACK_LEN = 9
};

/* Both encoders return bytes written or zero on error. Positions use the
 * driver's multi-turn reference, NOT the camera's calibrated zero. */
size_t f32c_query_total(uint8_t id, uint8_t *dst, size_t capacity);
size_t f32c_position(uint8_t id, int32_t tenths_deg, uint8_t *dst, size_t capacity);

typedef struct {
    uint8_t id;
    int32_t tenths_deg;
} f32c_angle_t;

typedef struct {
    uint8_t bytes[F32C_FEEDBACK_LEN];
    size_t used;
} f32c_parser_t;

/* Zero-initialize one parser per bus. Feed each received byte in order.
 * Only a valid total-angle reply changes out and returns true. The caller
 * checks outstanding request ID and freshness before using the sample. */
bool f32c_feed(f32c_parser_t *p, uint8_t byte, f32c_angle_t *out);

#endif
