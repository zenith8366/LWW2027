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

/* ---------- 环形接收缓冲（UART 中断里只做入队） ---------- */
#define RX_RING 256
static volatile uint8_t  s_rx[RX_RING];
static volatile uint16_t s_rx_head, s_rx_tail;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
    static uint8_t byte;
    const uint16_t next = (uint16_t)((s_rx_head + 1) % RX_RING);
    if (next != s_rx_tail) {
        s_rx[s_rx_head] = byte;
        s_rx_head = next;
    }
    HAL_UART_Receive_IT(&huart2, &byte, 1);
}

/* ---------- 运行状态 ---------- */
typedef struct {
    uint32_t fault;
    uint32_t last_cmd_ms;
    uint16_t seq_out;
    int32_t  odom_x, odom_y, yaw_mdeg;
    int16_t  vx, w;
    uint16_t battery_mv;
} sys_t;

static sys_t s_sys;

static void enter_fault(uint32_t bit)
{
    s_sys.fault |= bit;
    motor_stop_all(true);
    uint8_t pl[4] = { (uint8_t)bit, (uint8_t)(bit >> 8), (uint8_t)(bit >> 16), (uint8_t)(bit >> 24) };
    uint8_t f[80];
    uint16_t n = proto_build(f, MSG_FAULT_EVENT, s_sys.seq_out++, pl, 4);
    HAL_UART_Transmit(&huart2, f, n, 10);
}

static void handle_frame(const proto_frame_t *fr)
{
    s_sys.last_cmd_ms = HAL_GetTick();

    switch (fr->msg_id) {
    case MSG_EMERGENCY:
        enter_fault(FAULT_EMERGENCY);
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_STOP:
        motor_stop_all(true);
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_SPEED: {
        /* vx(mm/s), vy(预留), w(0.01°/s) —— 四轮差速：vy 恒 0 */
        if (fr->len < 6) { proto_send_ack(fr->seq, RES_BAD_PARAM); break; }
        int16_t vx = (int16_t)(fr->payload[0] | (fr->payload[1] << 8));
        int16_t w  = (int16_t)(fr->payload[4] | (fr->payload[5] << 8));
        s_sys.vx = vx;
        s_sys.w  = w;
        proto_send_ack(fr->seq, RES_OK);
        break;
    }

    case MSG_RESET_ODOM:
        s_sys.odom_x = s_sys.odom_y = 0;
        s_sys.yaw_mdeg = 0;
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_CLEAR_FAULT:
        if ((s_sys.fault & FAULT_EMERGENCY) && !HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)) {
            /* 急停按钮还按着，不许清 */
            proto_send_ack(fr->seq, RES_REJECTED);
        } else {
            s_sys.fault = FAULT_NONE;
            proto_send_ack(fr->seq, RES_OK);
        }
        break;

    case MSG_QUERY:
        proto_send_ack(fr->seq, RES_OK);
        break;

    case MSG_HEARTBEAT:
    case MSG_MOVE_DISTANCE:
    case MSG_ROTATE:
    case MSG_PUSH:
    case MSG_SET_END:
        /* 里程闭环由 motion 模块实现（骨架未实现）：先 ACK 保活 */
        proto_send_ack(fr->seq, RES_OK);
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
    for (int i = 0; i < 4; i++) { duty[i] = motor_duty((wheel_t)i); }
    proto_status_payload(payload, s_sys.seq_out++, HAL_GetTick(), s_sys.battery_mv,
                         s_sys.fault, s_sys.odom_x, s_sys.odom_y, s_sys.yaw_mdeg,
                         s_sys.vx, s_sys.w, duty);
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
            if (proto_feed(b, &fr)) { handle_frame(&fr); }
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
            motor_stop_all(false);
        } else if ((now - s_sys.last_cmd_ms) <= 200) {
            s_sys.fault &= ~FAULT_CMD_TIMEOUT;
        }

        /* 3) 电机斜坡与输出 */
        motor_update(dt);

        /* 4) 20 Hz STATUS */
        if ((now - last_status) >= 50) {
            last_status = now;
            send_status();
        }

        HAL_Delay(1);   /* 1 kHz 主环 */
    }
}
