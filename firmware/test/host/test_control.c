#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "motor.h"
#include "proto.h"
#include "drive.h"

int firmware_entry(void);
TIM_HandleTypeDef htim1 = { 0, 999 };
UART_HandleTypeDef huart2;
IWDG_HandleTypeDef hiwdg;

static uint32_t shadow[4], active[4], direction[4], now_ms;
static uint8_t *rx_byte;
static uint16_t ack_seq;
static int ack_result = -1, failures;
static int16_t status_w;
static uint16_t status_duty[4];
static int check_brake_order;
static int check_reverse_release;
static int check_brake_release;
static jmp_buf finished;

#define CHECK(condition, message) do { \
    if (!(condition)) { printf("FAIL: %s (t=%lu)\n", message, (unsigned long)now_ms); ++failures; } \
} while (0)

static void latch_pwm(void) { memcpy(active, shadow, sizeof(active)); }
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch) { (void)h; (void)ch; return 0; }
int HAL_TIM_GenerateEvent(TIM_HandleTypeDef *h, uint32_t event)
{
    (void)h;
    CHECK(event == TIM_EVENTSOURCE_UPDATE, "timer update event");
    latch_pwm();
    if (check_brake_release) {
        for (unsigned i = 0; i < 4; ++i) {
            CHECK(!(direction[i] == 1 && active[i] == 0), "brake release avoids reverse state");
        }
    }
    return 0;
}
void stub_set_compare(TIM_HandleTypeDef *h, uint32_t ch, uint32_t value)
{
    (void)h;
    shadow[ch / 4] = value;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, int state)
{
    (void)port;
    for (unsigned i = 0; i < 4; ++i) {
        if (pin & (1u << i)) {
            if (check_brake_order && state == GPIO_PIN_SET) {
                CHECK(active[i] == 1000, "brake sets IN1 high before IN2 high");
            }
            if (check_reverse_release && state == GPIO_PIN_RESET && direction[i] == 1) {
                CHECK(active[i] == 0, "reverse to coast clears PWM before changing IN2");
            }
            direction[i] = (uint32_t)state;
        }
    }
}
void HAL_Init(void) {}
void SystemClock_Config(void) {}
void MX_GPIO_Init(void) {}
void MX_TIM1_Init(void) {}
void MX_TIM2_Init(void) {}
void MX_TIM3_Init(void) {}
void MX_TIM4_Init(void) {}
void MX_TIM8_Init(void) {}
void MX_USART2_UART_Init(void) {}
void MX_IWDG_Init(void) {}
uint32_t HAL_GetTick(void) { return now_ms; }
int HAL_IWDG_Refresh(IWDG_HandleTypeDef *w) { (void)w; return 0; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *data, uint16_t len)
{
    CHECK(u == &huart2 && len == 1, "UART arms one byte");
    rx_byte = data;
    return 0;
}
int HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *data, uint16_t len, uint32_t timeout)
{
    (void)u; (void)timeout;
    if (len >= 13 && data[3] == MSG_ACK) {
        ack_seq = (uint16_t)(data[8] | (data[9] << 8));
        ack_result = data[10];
    } else if (len >= 59 && data[3] == MSG_STATUS) {
        status_w = (int16_t)(data[34] | ((uint16_t)data[35] << 8));
        for (unsigned i = 0; i < 4; ++i) {
            status_duty[i] = (uint16_t)(data[36 + 2*i] | ((uint16_t)data[37 + 2*i] << 8));
        }
    }
    return 0;
}

static void send_frame(uint8_t id, uint16_t seq, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[80];
    uint16_t count = proto_build(frame, id, seq, payload, len);
    for (uint16_t i = 0; i < count; ++i) {
        if (!rx_byte) {
            CHECK(0, "UART receive was armed");
            return;
        }
        *rx_byte = frame[i];
        rx_byte = NULL;
        HAL_UART_RxCpltCallback(&huart2);
    }
}
static void send_speed(int16_t vx, int16_t w, uint16_t seq)
{
    uint8_t p[6] = { (uint8_t)vx, (uint8_t)((uint16_t)vx >> 8), 0, 0,
                     (uint8_t)w, (uint8_t)((uint16_t)w >> 8) };
    send_frame(MSG_SPEED, seq, p, 6);
}
static int all_outputs(uint32_t dir, uint32_t compare)
{
    for (unsigned i = 0; i < 4; ++i) {
        if (direction[i] != dir || active[i] != compare) { return 0; }
    }
    return 1;
}
void HAL_Delay(uint32_t ms)
{
    now_ms += ms;
    latch_pwm();
    switch (now_ms) {
    case 1: send_speed(120, 0, 1); break;
    case 100:
        CHECK(ack_seq == 1 && ack_result == RES_OK, "speed ACK");
        CHECK(active[0] > 0 && active[0] < 1000 && direction[0] == 0 &&
              all_outputs(0, active[0]), "forward speed drives all wheels");
        CHECK(status_duty[0] > 10000, "status duty uses uint16 full scale");
        send_speed(-120, 0, 2);
        break;
    case 230:
        CHECK(active[0] > 0 && active[0] < 1000 && direction[0] == 1 &&
              all_outputs(1, active[0]), "reverse speed drives all wheels");
        send_frame(MSG_STOP, 3, NULL, 0);
        break;
    case 235:
        CHECK(all_outputs(1, 1000), "stop holds brake through updates");
        send_speed(0, 9000, 4);
        break;
    case 345:
        CHECK(direction[0] == 1 && direction[2] == 1 &&
              direction[1] == 0 && direction[3] == 0 &&
              active[0] < 1000 && active[1] > 0, "positive yaw turns left");
        CHECK(status_w == 32767, "status angular speed saturates in millidegrees");
        send_frame(MSG_EMERGENCY, 5, NULL, 0);
        break;
    case 347:
        CHECK(all_outputs(1, 1000), "emergency stop holds brake");
        send_speed(120, 0, 6);
        break;
    case 348:
        CHECK(ack_seq == 6 && ack_result == RES_REJECTED, "fault rejects speed");
        CHECK(all_outputs(1, 1000), "fault keeps brake");
        break;
    case 560:
        CHECK(all_outputs(1, 1000), "link timeout preserves a latched fault brake");
        send_frame(MSG_CLEAR_FAULT, 7, NULL, 0);
        break;
    case 561: send_speed(120, 0, 8); break;
    case 665:
        CHECK(direction[0] == 0 && active[0] > 0, "fresh speed after clear");
        send_frame(MSG_MOVE_DISTANCE, 10, NULL, 0);
        break;
    case 666:
        CHECK(ack_seq == 10 && ack_result == RES_REJECTED, "unfinished motion is rejected");
        {
            const uint8_t invalid[6] = { 120, 0, 1, 0, 0, 0 };
            send_frame(MSG_SPEED, 11, invalid, sizeof(invalid));
        }
        break;
    case 667:
        CHECK(ack_seq == 11 && ack_result == RES_BAD_PARAM, "lateral velocity is rejected");
        break;
    case 710: case 760: send_frame(MSG_HEARTBEAT, 9, NULL, 0); break;
    case 772:
        CHECK(all_outputs(0, 0), "heartbeat does not keep stale speed running");
        longjmp(finished, 1);
    default: break;
    }
}
static void test_parser(void)
{
    uint8_t frame[] = { 0xAA, 0x55, 1, MSG_SPEED, 1, 0, 6, 0,
                        120, 0, 0, 0, 0, 0, 0, 0 };
    uint16_t crc = proto_crc16(frame + 2, 12);
    frame[14] = (uint8_t)crc;
    frame[15] = (uint8_t)(crc >> 8);
    proto_frame_t parsed = { 0 };
    int count = 0;
    proto_parser_reset();
    for (unsigned i = 0; i < sizeof(frame); ++i) {
        if (proto_feed(frame[i], &parsed)) { ++count; }
    }
    CHECK(count == 1 && parsed.len == 6 && parsed.msg_id == MSG_SPEED &&
          parsed.payload[0] == 120, "six-byte speed frame parses");
    proto_parser_reset();
    frame[7] = 1; /* Length 262 is outside the 64-byte limit. */
    count = 0;
    for (unsigned i = 0; i < sizeof(frame); ++i) {
        if (proto_feed(frame[i], &parsed)) { ++count; }
    }
    CHECK(count == 0, "oversized length is rejected");
    proto_parser_reset();
}
static void test_drive(void)
{
    motor_type_t types[4] = { MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871,
                              MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871 };
    motor_init(types);
    drive_set_velocity(120, 0);
    for (unsigned i = 0; i < 100; ++i) { motor_update(1); latch_pwm(); }
    CHECK(all_outputs(0, 321), "120 mm/s maps to nominal 321 per mille");
    drive_set_velocity(0, 9000);
    for (unsigned i = 0; i < 200; ++i) { motor_update(1); latch_pwm(); }
    CHECK(direction[0] == 1 && direction[2] == 1 && active[0] == 497 &&
          direction[1] == 0 && direction[3] == 0 && active[1] == 503,
          "90 deg/s maps to opposite wheel directions");
    drive_set_velocity(0, -9000);
    for (unsigned i = 0; i < 250; ++i) { motor_update(1); latch_pwm(); }
    CHECK(direction[0] == 0 && active[0] == 503 &&
          direction[1] == 1 && active[1] == 497, "negative yaw turns right");
    drive_set_velocity(300, 9000);
    for (unsigned i = 0; i < 250; ++i) { motor_update(1); latch_pwm(); }
    CHECK(direction[0] == 0 && active[0] >= 215 && active[0] <= 219 &&
          active[1] == 950 && active[3] == 950, "saturation preserves wheel ratio");
    drive_set_velocity(1, 0);
    for (unsigned i = 0; i < 200; ++i) { motor_update(1); latch_pwm(); }
    CHECK(all_outputs(0, 0), "small commands use symmetric dead band");
}
static void test_stop(void)
{
    motor_type_t types[4] = { MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871,
                              MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871 };
    motor_init(types);
    motor_set(WHEEL_FL, 500);
    for (unsigned i = 0; i < 100; ++i) { motor_update(1); latch_pwm(); }
    check_brake_order = 1;
    motor_stop_all(true);
    check_brake_order = 0;
    latch_pwm();
    CHECK(all_outputs(1, 1000), "brake uses IN1=1 IN2=1 on all wheels");
    motor_update(1);
    latch_pwm();
    CHECK(all_outputs(1, 1000), "brake survives the next update");
    check_brake_release = 1;
    motor_stop_all(false);
    check_brake_release = 0;
    latch_pwm();
    CHECK(all_outputs(0, 0), "coast uses IN1=0 IN2=0 on all wheels");
    motor_set(WHEEL_FL, -300);
    for (unsigned i = 0; i < 100; ++i) { motor_update(1); latch_pwm(); }
    check_reverse_release = 1;
    motor_set(WHEEL_FL, 0);
    for (unsigned i = 0; i < 100; ++i) { motor_update(1); latch_pwm(); }
    check_reverse_release = 0;
    CHECK(all_outputs(0, 0), "ramped reverse to zero coasts");
}
int main(void)
{
    test_parser();
    test_stop();
    test_drive();
    if (setjmp(finished) == 0) { firmware_entry(); }
    printf("CONTROL TESTS: %d failure(s)\n", failures);
    return failures ? 1 : 0;
}
