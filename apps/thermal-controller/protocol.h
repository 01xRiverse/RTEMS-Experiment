#ifndef THERMAL_PROTOCOL_H
#define THERMAL_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

/*
 * Wire format, all multibyte fields little-endian:
 *   A5 5A | version:u8 | type:u8 | payload_length:u16 | request_id:u32
 *         | payload[0..32] | crc:u16
 * Version = 1. CRC-16/CCITT-FALSE covers version through the payload:
 * poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0.
 * Check vector: "123456789" -> 0x29B1.
 *
 * Host -> RTEMS:
 *   01 SET_TARGET:    signed i32, hundredths of degrees C.
 *   02 START_CONTROL: empty; requires a configured target.
 *   03 STOP_CONTROL:  empty.
 *   90 SENSOR_REPLY:  signed i32 measurement; echoes READ_SENSOR's ID.
 * RTEMS -> host:
 *   10 READ_SENSOR:       empty; host must acquire a NEW sample for this request.
 *   11 SET_HEATER_OUTPUT:  u16, 0=off, 1000=full heating.
 *   81 COMMAND_RESULT:    u8 original type, u8 result.
 * Result 0 means local controller state applied, not physical temperature
 * reached or remote actuator delivery confirmed. Actuator ACKs are not tracked.
 */
#define MAX_PAYLOAD    32u
#define HEADER_SIZE   10u
#define FRAME_OVERHEAD 12u
#define MAX_FRAME      (FRAME_OVERHEAD + MAX_PAYLOAD)

enum MessageType {
    SET_TARGET = 0x01,
    START_CONTROL = 0x02,
    STOP_CONTROL = 0x03,
    READ_SENSOR = 0x10,
    SET_HEATER_OUTPUT = 0x11,
    COMMAND_RESULT = 0x81,
    SENSOR_REPLY = 0x90
};

enum CommandResult {
    RESULT_APPLIED = 0,
    RESULT_UNSUPPORTED = 1,
    RESULT_BAD_PAYLOAD = 2,
    RESULT_NOT_READY = 3,
    RESULT_IO_ERROR = 4
};

/* The caller supplies enough bytes for each integer read or write. */
uint16_t protocol_read_u16(const uint8_t *p);
uint32_t protocol_read_u32(const uint8_t *p);
int32_t protocol_read_i32(const uint8_t *p);
void protocol_write_u16(uint8_t *p, uint16_t value);
void protocol_write_u32(uint8_t *p, uint32_t value);
uint16_t protocol_crc16(const uint8_t *data, size_t length);

/* Returns the complete frame length, or zero for invalid arguments/capacity.
 * A NULL payload is valid only when length is zero. */
size_t protocol_encode_frame(uint8_t *frame, size_t capacity, uint8_t command,
                             uint32_t request_id, const uint8_t *payload,
                             size_t length);

#endif /* THERMAL_PROTOCOL_H */
