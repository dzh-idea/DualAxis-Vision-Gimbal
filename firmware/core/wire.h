#ifndef GIMBAL_WIRE_H
#define GIMBAL_WIRE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

enum { HEARTBEAT = 1, TARGET, MODE, STOP, CLEAR, ACK, TELEMETRY };
enum { TEL_BYTES = 110, FRAME_MAX = TEL_BYTES + 14 };
typedef struct {
    uint8_t kind;
    uint16_t seq;
    uint32_t ms;
    uint8_t payload[TEL_BYTES];
} Packet;
typedef struct {
    uint8_t buf[FRAME_MAX];
    size_t n;
    uint32_t errors;
    bool commands_only;
    uint8_t stop_window[14];
} Decoder;
uint16_t get16(const uint8_t *p);
uint32_t get32(const uint8_t *p);
float getf(const uint8_t *p);
void put16(uint8_t *p, uint16_t v);
void put32(uint8_t *p, uint32_t v);
void putf(uint8_t *p, float v);
size_t wire_write(const Packet *p, uint8_t out[FRAME_MAX]);
bool wire_read(Decoder *d, uint8_t byte, Packet *out);
#endif
