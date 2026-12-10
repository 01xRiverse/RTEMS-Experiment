#include "protocol.h"

#include <string.h>

uint16_t protocol_read_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t protocol_read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int32_t protocol_read_i32(const uint8_t *p)
{
    uint32_t value = protocol_read_u32(p);
    if (value <= INT32_MAX) {
        return (int32_t)value;
    }
    /* Explicit two's-complement decoding, without an out-of-range signed cast. */
    return INT32_MIN + (int32_t)(value - UINT32_C(0x80000000));
}

void protocol_write_u16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

void protocol_write_u32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

uint16_t protocol_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = UINT16_C(0xffff);
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint16_t)((crc & UINT16_C(0x8000)) != 0
                ? (crc << 1) ^ UINT16_C(0x1021) : crc << 1);
        }
    }
    return crc;
}

size_t protocol_encode_frame(uint8_t *frame, size_t capacity, uint8_t command,
                             uint32_t request_id, const uint8_t *payload,
                             size_t length)
{
    if (frame == NULL || length > MAX_PAYLOAD ||
        capacity < FRAME_OVERHEAD + length ||
        (length != 0 && payload == NULL)) {
        return 0;
    }

    frame[0] = 0xa5;
    frame[1] = 0x5a;
    frame[2] = 1;
    frame[3] = command;
    protocol_write_u16(frame + 4, (uint16_t)length);
    protocol_write_u32(frame + 6, request_id);
    if (length != 0) {
        memcpy(frame + HEADER_SIZE, payload, length);
    }
    protocol_write_u16(frame + HEADER_SIZE + length,
                        protocol_crc16(frame + 2, 8 + length));
    return FRAME_OVERHEAD + length;
}
