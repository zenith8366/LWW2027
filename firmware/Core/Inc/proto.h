/* proto.h — UART 帧协议（与树莓派端 communication/protocol.py 一一对应）
 *
 * 帧 = AA 55 | VER | MSG_ID | SEQ(2) | LEN(2) | PAYLOAD(LEN) | CRC16(2)
 * 小端；LEN ≤ 64；CRC16/MODBUS（初值 0xFFFF，多项式 0xA001）
 */
#ifndef PROTO_H
#define PROTO_H

#include <stdint.h>
#include <stdbool.h>

#define PROTO_SOF1        0xAAu
#define PROTO_SOF2        0x55u
#define PROTO_VER         0x01u
#define PROTO_MAX_PAYLOAD 64u
#define PROTO_HDR_LEN     6u
#define PROTO_STATUS_LEN  49u

/* 上位机 → MCU */
#define MSG_HEARTBEAT     0x01u
#define MSG_SPEED         0x10u
#define MSG_MOVE_DISTANCE 0x11u
#define MSG_ROTATE        0x12u
#define MSG_PUSH          0x13u
#define MSG_STOP          0x14u
#define MSG_EMERGENCY     0x15u
#define MSG_SET_END       0x16u
#define MSG_RESET_ODOM    0x17u
#define MSG_QUERY         0x18u
#define MSG_CLEAR_FAULT   0x19u

/* MCU → 上位机 */
#define MSG_ACK           0x80u
#define MSG_STATUS        0x81u
#define MSG_MOTION_EVENT  0x82u
#define MSG_FAULT_EVENT   0x83u

/* 结果码 */
#define RES_OK            0x00u
#define RES_CRC           0x01u
#define RES_BAD_PARAM     0x02u
#define RES_BUSY          0x03u
#define RES_REJECTED      0x04u

/* 故障位（与树莓派 fault_flags 对齐，按位叠加） */
#define FAULT_NONE        0x00000000u
#define FAULT_EMERGENCY   0x00000001u
#define FAULT_CMD_TIMEOUT 0x00000002u
#define FAULT_UNDERVOLT   0x00000004u
#define FAULT_STALL       0x00000008u
#define FAULT_ENCODER     0x00000010u
#define FAULT_CRC_SPIKE   0x00000020u

typedef struct {
    uint8_t  msg_id;
    uint16_t seq;
    uint8_t  len;
    uint8_t  payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

uint16_t proto_crc16(const uint8_t *data, uint16_t len);

/* 逐字节喂入；返回 true 表示凑出一帧（写入 *out） */
bool proto_feed(uint8_t byte, proto_frame_t *out);

/* 复位解析状态机（字节间隔超时时由主环调用） */
void proto_parser_reset(void);

/* 组帧：返回写入的总字节数 */
uint16_t proto_build(uint8_t *buf, uint8_t msg_id, uint16_t seq,
                     const uint8_t *payload, uint8_t len);

/* STATUS 组包：字段顺序必须与树莓派 parse_status() 一致，固定 49 字节 */
void proto_status_payload(uint8_t *out, uint16_t seq, uint32_t ts_ms,
                          uint16_t battery_mv, uint32_t fault,
                          int32_t odom_x, int32_t odom_y, int32_t yaw_mdeg,
                          int16_t vx, int16_t w_mdeg_s,
                          const uint16_t duty[4]);

void proto_send_ack(uint16_t seq, uint8_t result);

#endif /* PROTO_H */
