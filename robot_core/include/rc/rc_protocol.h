/**
 * @file rc_protocol.h
 * @brief Binary host <-> MCU protocol.
 *
 * Frame on the wire:   COBS( payload | CRC16 ) | 0x00
 *   - COBS removes every 0x00 byte from the data, so 0x00 marks the end of a frame.
 *     Losing a byte mid-stream corrupts only 1 frame; the receiver resynchronises by itself.
 *   - CRC16-CCITT (init 0xFFFF, poly 0x1021), little-endian.
 *
 * Payload:          [type:u8][seq:u8][body...]   (integers/floats are all little-endian)
 *
 * Host -> MCU (every command except PING/GET_INFO is answered with an ACK):
 *   0x01 PING           body: -                              -> PONG
 *   0x02 ENABLE         body: on:u8                          -> ACK
 *   0x03 JOINT_TARGETS  body: n:u8, n x (joint:u8, mode:u8, value:f32) -> ACK
 *   0x04 PROFILE_CMD    body: cmd:u8, data...                -> ACK
 *   0x05 SET_TELEMETRY  body: hz:u16                         -> ACK
 *   0x06 ESTOP          body: -                              -> ACK
 *   0x07 CLEAR_FAULT    body: -                              -> ACK
 *   0x08 GET_INFO       body: -                              -> INFO + n x JOINT_INFO
 *   0x09 SET_JOINT_CALIB body: n:u8, n x (joint:u8, direction:i8, offset:f32) -> ACK
 *                        (only while not ENABLED, unless every value is unchanged)
 *   0x0A GET_JOINT_CALIB body: -                             -> JOINT_CALIB
 *
 * MCU -> Host:
 *   0x80 ACK            body: seq_echo:u8, err:i8
 *   0x81 PONG           body: proto_ver:u8, uptime_ms:u32
 *   0x82 STATUS         body: state:u8, faults:u16, rx_ok:u32, rx_bad:u32
 *   0x83 JOINT_STATE    body: t_ms:u32, n:u8, n x (pos:f32, vel:f32)
 *   0x84 SENSOR_DATA    body: t_ms:u32, n:u8, n x (idx:u8, k:u8, k x f32)
 *   0x85 INFO           body: proto_ver:u8, n_joints:u8, n_sensors:u8, control_hz:u16,
 *                             name_len:u8, name, profile_len:u8, profile
 *   0x86 JOINT_INFO     body: idx:u8, mode:u8, min:f32, max:f32, max_vel:f32,
 *                             name_len:u8, name
 *   0x87 JOINT_CALIB    body: n:u8, n x (direction:i8, offset:f32)   (every joint, in index order)
 */
#ifndef RC_PROTOCOL_H
#define RC_PROTOCOL_H

#include "rc_config.h"
#include "rc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RC_MSG_PING          = 0x01,
    RC_MSG_ENABLE        = 0x02,
    RC_MSG_JOINT_TARGETS = 0x03,
    RC_MSG_PROFILE_CMD   = 0x04,
    RC_MSG_SET_TELEMETRY = 0x05,
    RC_MSG_ESTOP         = 0x06,
    RC_MSG_CLEAR_FAULT   = 0x07,
    RC_MSG_GET_INFO      = 0x08,
    RC_MSG_SET_JOINT_CALIB = 0x09,
    RC_MSG_GET_JOINT_CALIB = 0x0A,

    RC_MSG_ACK         = 0x80,
    RC_MSG_PONG        = 0x81,
    RC_MSG_STATUS      = 0x82,
    RC_MSG_JOINT_STATE = 0x83,
    RC_MSG_SENSOR_DATA = 0x84,
    RC_MSG_INFO        = 0x85,
    RC_MSG_JOINT_INFO  = 0x86,
    RC_MSG_JOINT_CALIB = 0x87,
} rc_msg_type_t;

/* ---- CRC & COBS --------------------------------------------------- */

uint16_t rc_crc16(const uint8_t *data, size_t len);

/** COBS encode. Returns the number of bytes written (excluding the trailing 0x00), 0 if out of space. */
size_t rc_cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t out_max);

/** COBS decode (input contains no 0x00). Returns the output length, 0 if the data is corrupt/out of space. */
size_t rc_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_max);

/** payload -> complete frame (CRC + COBS + 0x00). Returns the frame length, 0 on error. */
size_t rc_frame_encode(const uint8_t *payload, size_t len, uint8_t *out, size_t out_max);

/**
 * Decode one split frame (excluding the trailing 0x00): COBS -> CRC check -> payload.
 * May decode in place (payload == frame). payload_max must also hold the 2 CRC bytes.
 * Returns the payload length (>0) or a negative error code (RC_ERR_FRAME / RC_ERR_CRC).
 */
int rc_frame_decode(const uint8_t *frame, size_t len, uint8_t *payload, size_t payload_max);

/* ---- Safe binary writer/reader (overflow-checked) ------------------ */

typedef struct {
    uint8_t *buf;
    size_t cap;
    size_t len;
    bool err; /**< true if any write exceeded cap */
} rc_writer_t;

typedef struct {
    const uint8_t *buf;
    size_t len;
    size_t pos;
    bool err; /**< true if any read went past len */
} rc_reader_t;

void rc_writer_init(rc_writer_t *w, uint8_t *buf, size_t cap);
void rc_w_u8(rc_writer_t *w, uint8_t v);
void rc_w_u16(rc_writer_t *w, uint16_t v);
void rc_w_u32(rc_writer_t *w, uint32_t v);
void rc_w_f32(rc_writer_t *w, float v);
void rc_w_str(rc_writer_t *w, const char *s); /**< len:u8 + bytes (truncated at 255) */

void rc_reader_init(rc_reader_t *r, const uint8_t *buf, size_t len);
uint8_t rc_r_u8(rc_reader_t *r);
uint16_t rc_r_u16(rc_reader_t *r);
uint32_t rc_r_u32(rc_reader_t *r);
float rc_r_f32(rc_reader_t *r);
size_t rc_r_remaining(const rc_reader_t *r);

#ifdef __cplusplus
}
#endif

#endif /* RC_PROTOCOL_H */
