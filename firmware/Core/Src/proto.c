/* proto.c — 帧解析状态机 + CRC + STATUS 组包
 * 契约：树莓派侧 communication/protocol.py（改动必须两边同时改）
 */
#include "proto.h"
#include <string.h>

/* 解析状态（对应 Python 的 FrameParser） */
typedef enum {
    ST_SOF1 = 0,
    ST_SOF2,
    ST_BUF,
} parse_state_t;

static parse_state_t s_state = ST_SOF1;
static uint8_t  s_buf[2 + PROTO_HDR_LEN + PROTO_MAX_PAYLOAD + 2];
static uint16_t s_len = 0;
static uint16_t s_total = 0;

uint16_t proto_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static void parser_reset(void)
{
    s_state = ST_SOF1;
    s_len = 0;
    s_total = 0;
}

/* 对外可见的复位入口：主环在"字节间隔 > 20 ms"时调用，
 * 避免半帧卡在缓冲里导致下一次组包错位。 */
void proto_parser_reset(void)
{
    parser_reset();
}

bool proto_feed(uint8_t byte, proto_frame_t *out)
{
    switch (s_state) {
    case ST_SOF1:
        if (byte == PROTO_SOF1) { s_state = ST_SOF2; }
        return false;

    case ST_SOF2:
        if (byte == PROTO_SOF2) {
            s_buf[0] = PROTO_SOF1;
            s_buf[1] = PROTO_SOF2;
            s_len = 2;
            s_state = ST_BUF;
        } else {
            s_state = (byte == PROTO_SOF1) ? ST_SOF2 : ST_SOF1;
        }
        return false;

    case ST_BUF:
    default:
        if (s_len >= sizeof(s_buf)) { parser_reset(); return false; }
        s_buf[s_len++] = byte;

        if (s_total == 0 && (s_len - 2) == PROTO_HDR_LEN) {
            uint8_t ver = s_buf[2];
            uint16_t plen = (uint16_t)(s_buf[6] | ((uint16_t)s_buf[7] << 8));
            if (ver != PROTO_VER || plen > PROTO_MAX_PAYLOAD) { parser_reset(); return false; }
            s_total = (uint16_t)(2 + PROTO_HDR_LEN + plen + 2);
        }
        if (s_total != 0 && s_len == s_total) {
            const uint16_t body_len = (uint16_t)(s_total - 4); /* 去掉 SOF 与 CRC */
            const uint16_t crc_rx = (uint16_t)(s_buf[s_total - 2] | (s_buf[s_total - 1] << 8));
            bool ok = (crc_rx == proto_crc16(&s_buf[2], body_len));

            if (ok) {
                out->msg_id = s_buf[3];
                out->seq    = (uint16_t)(s_buf[4] | (s_buf[5] << 8));
                out->len    = s_buf[6];
                memcpy(out->payload, &s_buf[8], out->len);
            }
            parser_reset();
            return ok;
        }
        return false;
    }
}

uint16_t proto_build(uint8_t *buf, uint8_t msg_id, uint16_t seq,
                     const uint8_t *payload, uint8_t len)
{
    if (len > PROTO_MAX_PAYLOAD) { len = 0; }
    buf[0] = PROTO_SOF1;
    buf[1] = PROTO_SOF2;
    buf[2] = PROTO_VER;
    buf[3] = msg_id;
    buf[4] = (uint8_t)(seq & 0xFFu);
    buf[5] = (uint8_t)(seq >> 8);
    buf[6] = len;
    buf[7] = 0;                       /* LEN 高字节（本实现 LEN ≤ 64，恒 0） */
    if (len && payload) { memcpy(&buf[8], payload, len); }
    const uint16_t body = (uint16_t)(PROTO_HDR_LEN + len);
    const uint16_t crc  = proto_crc16(&buf[2], body);
    buf[2 + body]      = (uint8_t)(crc & 0xFFu);
    buf[2 + body + 1]  = (uint8_t)(crc >> 8);
    return (uint16_t)(2 + body + 2);
}

void proto_status_payload(uint8_t *out, uint16_t seq, uint32_t ts_ms,
                          uint16_t battery_mv, uint32_t fault,
                          int32_t odom_x, int32_t odom_y, int32_t yaw_mdeg,
                          int16_t vx, int16_t w_mdeg_s,
                          const uint16_t duty[4])
{
    memset(out, 0, PROTO_STATUS_LEN);
    out[0] = (uint8_t)(seq & 0xFFu);  out[1] = (uint8_t)(seq >> 8);
    out[2] = (uint8_t)ts_ms; out[3] = (uint8_t)(ts_ms >> 8);
    out[4] = (uint8_t)(ts_ms >> 16); out[5] = (uint8_t)(ts_ms >> 24);
    out[6] = (uint8_t)(battery_mv & 0xFFu); out[7] = (uint8_t)(battery_mv >> 8);
    out[8] = (uint8_t)fault; out[9] = (uint8_t)(fault >> 8);
    out[10] = (uint8_t)(fault >> 16); out[11] = (uint8_t)(fault >> 24);
    out[12] = (uint8_t)odom_x; out[13] = (uint8_t)(odom_x >> 8);
    out[14] = (uint8_t)(odom_x >> 16); out[15] = (uint8_t)(odom_x >> 24);
    out[16] = (uint8_t)odom_y; out[17] = (uint8_t)(odom_y >> 8);
    out[18] = (uint8_t)(odom_y >> 16); out[19] = (uint8_t)(odom_y >> 24);
    out[20] = (uint8_t)yaw_mdeg; out[21] = (uint8_t)(yaw_mdeg >> 8);
    out[22] = (uint8_t)(yaw_mdeg >> 16); out[23] = (uint8_t)(yaw_mdeg >> 24);
    out[24] = (uint8_t)(vx & 0xFF); out[25] = (uint8_t)((uint16_t)vx >> 8);
    out[26] = (uint8_t)(w_mdeg_s & 0xFF); out[27] = (uint8_t)((uint16_t)w_mdeg_s >> 8);
    for (int i = 0; i < 4; i++) {
        out[28 + i * 2] = (uint8_t)(duty[i] & 0xFFu);
        out[29 + i * 2] = (uint8_t)(duty[i] >> 8);
    }
    /* 36..48 预留，必须保持 0（树莓派按 49 字节校验） */
}
