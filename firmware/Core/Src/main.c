/* main.c — 初始化 + 1 kHz 控制环 + 20 Hz STATUS + 看门狗
 *
 * 三条硬约束（《通信接口规范》§五）：
 *   1. 上位机命令 200 ms 未续 → 速度归零（不是停车；停车是 0x14）
 *   2. 0x15 EMERGENCY_STOP 任何状态都受理，立即断 PWM 并置 FAULT
 *   3. 看门狗 500 ms；串口中断只入队，控制环里才动电机
 */
#include "main.h"
#include "proto.h"
#include "motor.h"
#include "drive.h"
#include <limits.h>

/* ---------- 环形接收缓冲（UART 中断里只做入队） ---------- */
#define RX_RING 256
static volatile uint8_t  s_rx[RX_RING];
static volatile uint16_t s_rx_head, s_rx_tail;
static uint8_t s_rx_byte;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2) { return; }
    const uint16_t next = (uint16_t)((s_rx_head + 1) % RX_RING);
    if (next != s_rx_tail) {
        s_rx[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    }
    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
}

/* ---------- 运行状态 ---------- */
typedef struct {
    uint32_t fault;
    uint32_t last_cmd_ms;
    uint32_t last_speed_ms;
    uint16_t seq_out;
    int32_t  odom_x, odom_y, yaw_mdeg;
    int16_t  vx, w;
    uint16_t battery_mv; /* 当前接线未采集电池电压，0 表示未知。 */
    bool speed_active;
    bool speed_timed_out;
} sys_t;

static sys_t s_sys;

void proto_send_ack(uint16_t seq, uint8_t result)
{
    uint8_t payload[3] = { (uint8_t)seq, (uint8_t)(seq >> 8), result };
    uint8_t frame[13];
    uint16_t len = proto_build(frame, MSG_ACK, seq, payload, sizeof(payload));
    HAL_UART_Transmit(&huart2, frame, len, 10);
}

static void stop_motion(bool brake)
{
    s_sys.vx = 0;
    s_sys.w = 0;
    s_sys.speed_active = false;
    motor_stop_all(brake);
}

static void enter_fault(uint32_t bit)
{
    s_sys.fault |= bit;
    stop_motion(true);
    uint8_t pl[4] = { (uint8_t)bit, (uint8_t)(bit >> 8), (uint8_t)(bit >> 16), (uint8_t)(bit >> 24) };
    uint8_t f[80];
    uint16_t n = proto_build(f, MSG_FAULT_EVENT, s_sys.seq_out++, pl, 4);
    HAL_UART_Transmit(&huart2, f, n, 10);
}

static void handle_frame(const proto_frame_t *fr, uint32_t now)
{
    s_sys.last_cmd_ms = now;

    switch (fr->msg_id) {
    case MSG_EMERGENCY:
        enter_fault(FAULT_EMERGENCY);
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_STOP:
        stop_motion(true);
        s_sys.speed_timed_out = false;
        s_sys.fault &= ~FAULT_CMD_TIMEOUT;
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_SPEED: {
        /* vx(mm/s), vy(预留), w(0.01°/s) —— 四轮差速：vy 恒 0 */
        if (fr->len != 6 || fr->payload[2] || fr->payload[3]) {
            proto_send_ack(fr->seq, RES_BAD_PARAM);
            break;
        }
        int16_t vx = (int16_t)(fr->payload[0] | ((uint16_t)fr->payload[1] << 8));
        int16_t w  = (int16_t)(fr->payload[4] | ((uint16_t)fr->payload[5] << 8));
        if (vx == 0 && w == 0) {
            stop_motion(true);
            proto_send_ack(fr->seq, RES_OK);
            break;
        }
        if ((s_sys.fault & ~FAULT_CMD_TIMEOUT) || motor_reverse_locked(WHEEL_FL)) {
            proto_send_ack(fr->seq, RES_REJECTED);
            break;
        }
        s_sys.fault &= ~FAULT_CMD_TIMEOUT;
        s_sys.speed_timed_out = false;
        s_sys.last_speed_ms = now;
        s_sys.speed_active = true;
        s_sys.vx = vx;
        s_sys.w  = w;
        drive_set_velocity(vx, w);
        proto_send_ack(fr->seq, RES_OK);
        break;
    }

    case MSG_RESET_ODOM:
        s_sys.odom_x = s_sys.odom_y = 0;
        s_sys.yaw_mdeg = 0;
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_CLEAR_FAULT:
        /* 当前接线未分配 PB0 输入，收到清故障命令时清除软件故障。 */
        stop_motion(true);
        s_sys.speed_timed_out = false;
        s_sys.fault = FAULT_NONE;
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_QUERY:
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_HEARTBEAT:
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_MOVE_DISTANCE:
    case MSG_ROTATE:
    case MSG_PUSH:
    case MSG_SET_END:
        /* These commands need the encoder/IMU motion controller. */
        proto_send_ack(fr->seq, RES_REJECTED);
        break;

    default:
        proto_send_ack(fr->seq, RES_REJECTED);
        break;
    }
}

static void send_status(void)
{
    uint8_t payload[PROTO_STATUS_LEN];
    uint16_t duty[4];
    for (int i = 0; i < 4; i++) {
        /* STATUS uses the full uint16 range for the commanded drive fraction. */
        duty[i] = (uint16_t)(((uint32_t)motor_duty((wheel_t)i) * 65535u + 500u) / 1000u);
    }
    int32_t w_mdeg_s = (int32_t)s_sys.w * 10;
    if (w_mdeg_s > INT16_MAX) { w_mdeg_s = INT16_MAX; }
    if (w_mdeg_s < INT16_MIN) { w_mdeg_s = INT16_MIN; }
    proto_status_payload(payload, s_sys.seq_out++, HAL_GetTick(), s_sys.battery_mv,
                         s_sys.fault, s_sys.odom_x, s_sys.odom_y, s_sys.yaw_mdeg,
                         s_sys.vx, (int16_t)w_mdeg_s, duty);
    uint8_t buf[80];
    uint16_t n = proto_build(buf, MSG_STATUS, s_sys.seq_out, payload, PROTO_STATUS_LEN);
    HAL_UART_Transmit(&huart2, buf, n, 10);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();          /* 168 MHz */
    MX_GPIO_Init();
    MX_TIM1_Init();                /* 20 kHz PWM */
    MX_TIM2_Init(); MX_TIM3_Init(); MX_TIM4_Init(); MX_TIM8_Init();  /* 编码器 */
    MX_USART2_UART_Init();         /* 115200 8N1 */
    MX_IWDG_Init();                /* 500 ms */

    motor_type_t types[WHEEL_COUNT] = {
        MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871,   /* 左前 / 右前 */
        MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871,   /* 左后 / 右后：四轮同型号，倒推用 1-d */
    };
    motor_init(types);
    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);

    static proto_frame_t fr;
    uint32_t last_tick = HAL_GetTick();
    uint32_t last_status = 0;
    uint32_t last_parse_byte = HAL_GetTick();

    while (1) {
        HAL_IWDG_Refresh(&hiwdg);
        const uint32_t now = HAL_GetTick();
        const uint32_t dt = now - last_tick;
        last_tick = now;

        /* 1) 收包（每次最多 32 字节，避免饿死控制环） */
        for (int k = 0; k < 32 && s_rx_tail != s_rx_head; k++) {
            const uint8_t b = s_rx[s_rx_tail];
            s_rx_tail = (uint16_t)((s_rx_tail + 1) % RX_RING);
            if (proto_feed(b, &fr)) { handle_frame(&fr, now); }
            last_parse_byte = now;
        }
        if ((now - last_parse_byte) > 20) {
            /* 字节间隔超时：复位解析状态机（与树莓派侧一致） */
            proto_parser_reset();
            last_parse_byte = now;
        }

        /* 2) 命令超时：200 ms 没有新命令 → 速度归零 */
        if ((now - s_sys.last_cmd_ms) > 200 && !(s_sys.fault & FAULT_CMD_TIMEOUT)) {
            s_sys.fault |= FAULT_CMD_TIMEOUT;
            if (s_sys.speed_active) { stop_motion(false); }
        } else if ((now - s_sys.last_cmd_ms) <= 200 && !s_sys.speed_timed_out) {
            s_sys.fault &= ~FAULT_CMD_TIMEOUT;
        }
        /* Heartbeats keep the link alive, but do not refresh a velocity command. */
        if (s_sys.speed_active && (now - s_sys.last_speed_ms) > 200) {
            stop_motion(false);
            s_sys.speed_timed_out = true;
            s_sys.fault |= FAULT_CMD_TIMEOUT;
        }

        /* 3) 电机斜坡与输出 */
        motor_update(dt);
        if (s_sys.speed_active && motor_reverse_locked(WHEEL_FL)) {
            s_sys.vx = 0;
            s_sys.w = 0;
            s_sys.speed_active = false;
        }

        /* 4) 20 Hz STATUS */
        if ((now - last_status) >= 50) {
            last_status = now;
            send_status();
        }

        HAL_Delay(1);   /* 1 kHz 主环 */
    }
}
