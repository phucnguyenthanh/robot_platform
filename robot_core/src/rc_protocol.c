/**
 * @file rc_protocol.c
 * @brief CRC16, COBS, framing/deframing and little-endian binary writer/reader.
 */
#include "rc/rc_protocol.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* CRC16-CCITT (FALSE): init 0xFFFF, poly 0x1021, no bit reflection   */
/* Check value: "123456789" -> 0x29B1                                  */
/* ------------------------------------------------------------------ */
uint16_t rc_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ------------------------------------------------------------------ */
/* Streaming COBS encoder (no intermediate buffer needed)              */
/* ------------------------------------------------------------------ */
typedef struct {
    uint8_t *out;
    size_t cap;
    size_t w;        /* next write position */
    size_t code_idx; /* position of the current block's code byte */
    uint8_t code;
    bool err;
} cobs_enc_t;

static void cobs_enc_init(cobs_enc_t *e, uint8_t *out, size_t cap)
{
    e->out = out;
    e->cap = cap;
    e->code_idx = 0;
    e->w = 1;
    e->code = 1;
    e->err = (cap == 0);
}

static void cobs_enc_put(cobs_enc_t *e, uint8_t b)
{
    if (e->err) {
        return;
    }
    if (b == 0) {
        e->out[e->code_idx] = e->code;
        e->code = 1;
        if (e->w >= e->cap) {
            e->err = true;
            return;
        }
        e->code_idx = e->w++;
        return;
    }
    if (e->w >= e->cap) {
        e->err = true;
        return;
    }
    e->out[e->w++] = b;
    e->code++;
    if (e->code == 0xFFu) { /* block full with 254 data bytes */
        e->out[e->code_idx] = e->code;
        e->code = 1;
        if (e->w >= e->cap) {
            e->err = true;
            return;
        }
        e->code_idx = e->w++;
    }
}

static size_t cobs_enc_finish(cobs_enc_t *e)
{
    if (e->err) {
        return 0;
    }
    e->out[e->code_idx] = e->code;
    return e->w;
}

size_t rc_cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t out_max)
{
    if (!in || !out) {
        return 0;
    }
    cobs_enc_t e;
    cobs_enc_init(&e, out, out_max);
    for (size_t i = 0; i < len; i++) {
        cobs_enc_put(&e, in[i]);
    }
    return cobs_enc_finish(&e);
}

/*
 * COBS decode. Safe when in == out because the write position always trails the read position
 * (each block reads `code` bytes and writes at most `code` bytes).
 */
size_t rc_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_max)
{
    if (!in || !out) {
        return 0;
    }
    size_t r = 0;
    size_t w = 0;
    while (r < len) {
        uint8_t code = in[r++];
        if (code == 0) {
            return 0;
        }
        for (uint8_t i = 1; i < code; i++) {
            if (r >= len || in[r] == 0 || w >= out_max) {
                return 0;
            }
            out[w++] = in[r++];
        }
        if (code != 0xFFu && r < len) {
            if (w >= out_max) {
                return 0;
            }
            out[w++] = 0;
        }
    }
    return w;
}

size_t rc_frame_encode(const uint8_t *payload, size_t len, uint8_t *out, size_t out_max)
{
    if (!payload || !out || len == 0 || out_max < 2) {
        return 0;
    }
    uint16_t crc = rc_crc16(payload, len);
    cobs_enc_t e;
    cobs_enc_init(&e, out, out_max - 1); /* reserve 1 byte for the 0x00 */
    for (size_t i = 0; i < len; i++) {
        cobs_enc_put(&e, payload[i]);
    }
    cobs_enc_put(&e, (uint8_t)(crc & 0xFFu));
    cobs_enc_put(&e, (uint8_t)(crc >> 8));
    size_t n = cobs_enc_finish(&e);
    if (n == 0) {
        return 0;
    }
    out[n++] = 0x00;
    return n;
}

int rc_frame_decode(const uint8_t *frame, size_t len, uint8_t *payload, size_t payload_max)
{
    size_t n = rc_cobs_decode(frame, len, payload, payload_max);
    if (n < 3) { /* at least 1 payload byte + 2 CRC bytes */
        return RC_ERR_FRAME;
    }
    n -= 2;
    uint16_t rx_crc = (uint16_t)(payload[n] | ((uint16_t)payload[n + 1] << 8));
    if (rc_crc16(payload, n) != rx_crc) {
        return RC_ERR_CRC;
    }
    return (int)n;
}

/* ------------------------------------------------------------------ */
/* Writer / Reader                                                     */
/* ------------------------------------------------------------------ */
void rc_writer_init(rc_writer_t *w, uint8_t *buf, size_t cap)
{
    w->buf = buf;
    w->cap = cap;
    w->len = 0;
    w->err = false;
}

void rc_w_u8(rc_writer_t *w, uint8_t v)
{
    if (w->len >= w->cap) {
        w->err = true;
        return;
    }
    w->buf[w->len++] = v;
}

void rc_w_u16(rc_writer_t *w, uint16_t v)
{
    rc_w_u8(w, (uint8_t)(v & 0xFFu));
    rc_w_u8(w, (uint8_t)(v >> 8));
}

void rc_w_u32(rc_writer_t *w, uint32_t v)
{
    rc_w_u16(w, (uint16_t)(v & 0xFFFFu));
    rc_w_u16(w, (uint16_t)(v >> 16));
}

void rc_w_f32(rc_writer_t *w, float v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof u); /* IEEE-754, safe with strict aliasing */
    rc_w_u32(w, u);
}

void rc_w_str(rc_writer_t *w, const char *s)
{
    size_t n = s ? strlen(s) : 0;
    if (n > 255u) {
        n = 255u;
    }
    rc_w_u8(w, (uint8_t)n);
    for (size_t i = 0; i < n; i++) {
        rc_w_u8(w, (uint8_t)s[i]);
    }
}

void rc_reader_init(rc_reader_t *r, const uint8_t *buf, size_t len)
{
    r->buf = buf;
    r->len = len;
    r->pos = 0;
    r->err = false;
}

uint8_t rc_r_u8(rc_reader_t *r)
{
    if (r->pos >= r->len) {
        r->err = true;
        return 0;
    }
    return r->buf[r->pos++];
}

uint16_t rc_r_u16(rc_reader_t *r)
{
    uint16_t lo = rc_r_u8(r);
    uint16_t hi = rc_r_u8(r);
    return (uint16_t)(lo | (uint16_t)(hi << 8));
}

uint32_t rc_r_u32(rc_reader_t *r)
{
    uint32_t lo = rc_r_u16(r);
    uint32_t hi = rc_r_u16(r);
    return lo | (hi << 16);
}

float rc_r_f32(rc_reader_t *r)
{
    uint32_t u = rc_r_u32(r);
    float v;
    memcpy(&v, &u, sizeof v);
    return v;
}

size_t rc_r_remaining(const rc_reader_t *r)
{
    return (r->pos <= r->len) ? (r->len - r->pos) : 0;
}
