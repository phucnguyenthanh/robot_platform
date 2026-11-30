/**
 * @file test_protocol.c
 * @brief TC-PRO-*: CRC, COBS, framing, binary writer/reader. TC-NFR-001: sizes.
 */
#include <stdlib.h>
#include <string.h>

#include "host_sim.h"
#include "tc.h"

static void tc_pro_001(void)
{
    CHECK(rc_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
    CHECK(rc_crc16((const uint8_t *)"", 0) == 0xFFFF);
}

static void tc_pro_002(void)
{
    static uint8_t in[700], enc[720], dec[720];
    srand(1234);
    const size_t lens[] = {1, 2, 253, 254, 255, 256, 508, 509, 600};
    for (int kind = 0; kind < 3; kind++) {
        for (size_t k = 0; k < RC_ARRAY_LEN(lens); k++) {
            size_t len = lens[k];
            for (size_t i = 0; i < len; i++) {
                /* 0: random with zeros; 1: no zeros; 2: all zeros */
                in[i] = (kind == 0) ? (uint8_t)rand() : (kind == 1) ? (uint8_t)(1 + rand() % 255) : 0;
            }
            size_t n = rc_cobs_encode(in, len, enc, sizeof enc);
            CHECK(n > 0 && n <= len + len / 254 + 2);
            CHECK(memchr(enc, 0, n) == NULL);
            size_t m = rc_cobs_decode(enc, n, dec, sizeof dec);
            CHECK(m == len && memcmp(in, dec, len) == 0);
        }
    }
}

static void tc_pro_003(void)
{
    static uint8_t in[600], buf[620];
    srand(99);
    for (size_t len = 1; len <= 600; len += 37) {
        for (size_t i = 0; i < len; i++) {
            in[i] = (uint8_t)(rand() % 4 == 0 ? 0 : rand());
        }
        size_t n = rc_cobs_encode(in, len, buf, sizeof buf);
        size_t m = rc_cobs_decode(buf, n, buf, sizeof buf); /* in-place decode */
        CHECK(m == len && memcmp(in, buf, len) == 0);
    }
}

static void tc_pro_004(void)
{
    uint8_t in[300], out[100];
    memset(in, 0x55, sizeof in);
    CHECK(rc_cobs_encode(in, sizeof in, out, sizeof out) == 0);
    uint8_t p[200];
    memset(p, 0x11, sizeof p);
    CHECK(rc_frame_encode(p, sizeof p, out, sizeof out) == 0);
    CHECK(rc_frame_encode(p, 0, out, sizeof out) == 0);       /* empty payload */
    CHECK(rc_cobs_encode(NULL, 1, out, sizeof out) == 0);     /* NULL */
}

static void tc_pro_005(void)
{
    uint8_t p[] = {0x03, 0x00, 0x11, 0x00, 0xFF};
    uint8_t f[64], out[64];
    size_t n = rc_frame_encode(p, sizeof p, f, sizeof f);
    CHECK(n > 0 && f[n - 1] == 0);
    CHECK(memchr(f, 0, n - 1) == NULL);
    CHECK(rc_frame_decode(f, n - 1, out, sizeof out) == (int)sizeof p);
    CHECK(memcmp(out, p, sizeof p) == 0);
    for (size_t i = 0; i < n - 1; i++) { /* flipping 1 bit at every position must be detected */
        uint8_t g[64];
        memcpy(g, f, n);
        g[i] ^= 0x40;
        if (g[i] == 0) {
            continue;
        }
        CHECK(rc_frame_decode(g, n - 1, out, sizeof out) < 0);
    }
    CHECK(rc_frame_decode(f, 2, out, sizeof out) < 0); /* too short */
}

static void tc_pro_006(void)
{
    uint8_t b[16];
    rc_writer_t w;
    rc_writer_init(&w, b, 7);
    rc_w_u8(&w, 0xAB);
    rc_w_u16(&w, 0x1234);
    rc_w_f32(&w, -2.5f);
    CHECK(!w.err && w.len == 7);
    CHECK(b[1] == 0x34 && b[2] == 0x12); /* little-endian */
    rc_w_u8(&w, 1);
    CHECK(w.err && w.len == 7);
    rc_reader_t r;
    rc_reader_init(&r, b, 7);
    CHECK(rc_r_u8(&r) == 0xAB);
    CHECK(rc_r_u16(&r) == 0x1234);
    CHECK(rc_r_f32(&r) == -2.5f);
    CHECK(rc_r_remaining(&r) == 0);
    (void)rc_r_u8(&r);
    CHECK(r.err);
    rc_writer_init(&w, b, sizeof b);
    rc_w_u32(&w, 0xA1B2C3D4u);
    CHECK(b[0] == 0xD4 && b[3] == 0xA1);
}

static void tc_pro_007(void)
{
    uint8_t out[32];
    const uint8_t zero_inside[] = {0x03, 0x11, 0x00};
    const uint8_t truncated[] = {0x05, 0x11, 0x22};
    const uint8_t code_zero[] = {0x00};
    CHECK(rc_cobs_decode(zero_inside, sizeof zero_inside, out, sizeof out) == 0);
    CHECK(rc_cobs_decode(truncated, sizeof truncated, out, sizeof out) == 0);
    CHECK(rc_cobs_decode(code_zero, sizeof code_zero, out, sizeof out) == 0);
    const uint8_t ok[] = {0x03, 0x11, 0x22, 0x02, 0x33};
    CHECK(rc_cobs_decode(ok, sizeof ok, out, 3) == 0); /* output too small */
    CHECK(rc_cobs_decode(ok, sizeof ok, out, sizeof out) == 4);
}

static void tc_nfr_001(void)
{
    printf("    sizeof(rc_robot_t) = %zu byte, RC_MAX_FRAME = %d, RC_MAX_PAYLOAD = %d\n",
           sizeof(rc_robot_t), RC_MAX_FRAME, RC_MAX_PAYLOAD);
    CHECK(sizeof(rc_robot_t) <= 2048);
    /* The largest JOINT_STATE (RC_MAX_JOINTS joints) must fit the payload */
    CHECK(2 + 4 + 1 + RC_MAX_JOINTS * 8 <= RC_MAX_PAYLOAD);
    /* Largest payload, COBS worst case (no zero bytes), fits the frame */
    static uint8_t p[RC_MAX_PAYLOAD], f[RC_MAX_FRAME];
    memset(p, 0x7E, sizeof p);
    size_t n = rc_frame_encode(p, sizeof p, f, sizeof f);
    CHECK(n > 0 && n <= RC_MAX_FRAME);
    int m = rc_frame_decode(f, n - 1, f, sizeof f);
    CHECK(m == RC_MAX_PAYLOAD);
}

/* ------------------------------------------------------------------ */
static void hex_line(FILE *f, const char *name, const rc_writer_t *w)
{
    uint8_t fr[RC_MAX_FRAME];
    size_t n = rc_frame_encode(w->buf, w->len, fr, sizeof fr);
    fprintf(f, "%s ", name);
    for (size_t i = 0; i < n; i++) {
        fprintf(f, "%02x", fr[i]);
    }
    fprintf(f, "\n");
}

void tc_write_vectors(const char *path)
{
    FILE *f = fopen(path, "w");
    if (!f) {
        return;
    }
    uint8_t b[64];
    rc_writer_t w;
    rc_writer_init(&w, b, sizeof b);
    rc_w_u8(&w, RC_MSG_PING);
    rc_w_u8(&w, 1);
    hex_line(f, "ping", &w);

    rc_writer_init(&w, b, sizeof b);
    rc_w_u8(&w, RC_MSG_JOINT_TARGETS);
    rc_w_u8(&w, 7);
    rc_w_u8(&w, 2);
    rc_w_u8(&w, 0);
    rc_w_u8(&w, 0);
    rc_w_f32(&w, 0.5f);
    rc_w_u8(&w, 5);
    rc_w_u8(&w, 0);
    rc_w_f32(&w, -1.25f);
    hex_line(f, "joints", &w);

    rc_writer_init(&w, b, sizeof b);
    rc_w_u8(&w, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, 9);
    rc_w_u8(&w, RC_DIFF_CMD_TWIST);
    rc_w_f32(&w, 0.3f);
    rc_w_f32(&w, -0.2f);
    hex_line(f, "twist", &w);

    rc_writer_init(&w, b, sizeof b);
    rc_w_u8(&w, RC_MSG_PROFILE_CMD);
    rc_w_u8(&w, 10);
    rc_w_u8(&w, RC_LEGGED_CMD_FOOT_TARGETS);
    rc_w_u8(&w, 1);
    rc_w_u8(&w, 2);
    rc_w_f32(&w, 0.1f);
    rc_w_f32(&w, 0.0f);
    rc_w_f32(&w, -0.08f);
    hex_line(f, "feet", &w);

    rc_writer_init(&w, b, sizeof b); /* MCU -> host message: ACK seq 5, error STATE */
    rc_w_u8(&w, RC_MSG_ACK);
    rc_w_u8(&w, 5);
    rc_w_u8(&w, 5);
    rc_w_u8(&w, (uint8_t)(int8_t)RC_ERR_STATE);
    hex_line(f, "ack", &w);
    fclose(f);
}

const tc_entry_t tc_protocol[] = {
    {"TC-PRO-001", "CRC16-CCITT for the standard check value", tc_pro_001},
    {"TC-PRO-002", "COBS encode/decode round trip, 254-byte boundary, no zero bytes left", tc_pro_002},
    {"TC-PRO-003", "COBS in-place decode (in == out)", tc_pro_003},
    {"TC-PRO-004", "Encoding reports errors on short buffers / bad parameters", tc_pro_004},
    {"TC-PRO-005", "CRC frame: round trip and bit-flip detection at every position", tc_pro_005},
    {"TC-PRO-006", "Little-endian writer/reader and overflow detection", tc_pro_006},
    {"TC-PRO-007", "COBS rejects corrupt data", tc_pro_007},
    {"TC-NFR-001", "Memory budget and maximum frame size", tc_nfr_001},
};
const size_t tc_protocol_n = RC_ARRAY_LEN(tc_protocol);
