#include <stdio.h>
#include "main.h"

TIM_HandleTypeDef htim1 = { 0, 999 };      /* ARR=999 → compare 值即千分比 */
static uint32_t g_duty[4];

int  HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch) { (void)h; (void)ch; return 0; }
int  HAL_TIM_GenerateEvent(TIM_HandleTypeDef *h, uint32_t event) { (void)h; (void)event; return 0; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, int state) { (void)p; (void)pin; (void)state; }
void stub_set_compare(TIM_HandleTypeDef *h, uint32_t ch, uint32_t v) { (void)h; g_duty[ch / 4] = v; }

#include "motor.h"

static int fails = 0, checks = 0;
#define CHECK(cond, msg) do { checks++; if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } } while (0)

static void run(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) { motor_update(1); } }

int main(void)
{
    motor_type_t t[WHEEL_COUNT] = { MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871,
                                    MOTOR_TYPE_DRV8871, MOTOR_TYPE_DRV8871 };
    motor_init(t);
    run(5);
    CHECK(g_duty[WHEEL_FL] == 0, "init: 输出为 0");

    /* 正反转使用相同的目标驱动比例。 */
    motor_set(WHEEL_FL, 500); run(200);
    CHECK(g_duty[WHEEL_FL] == 500, "正转 500 → 500‰");

    /* 倒推 300‰ → IN1 = 1000-300 = 700 */
    motor_set(WHEEL_FL, -300); run(200);
    CHECK(g_duty[WHEEL_FL] == 700, "倒推 300 → IN1 700‰");

    /* 倒推下限：给 -10 被抬到 -50 → IN1 = 950 */
    motor_set(WHEEL_FL, -10); run(200);
    CHECK(g_duty[WHEEL_FL] == 950, "倒推下限 50 → IN1 950‰（不能进刹车）");

    /* 满倒推 950 → IN1 = 50 */
    motor_set(WHEEL_FL, -950); run(300);
    CHECK(g_duty[WHEEL_FL] == 50, "满倒推 → IN1 50‰");

    /* 超时：从 -50 开始累计，满 3 s 锁定 */
    motor_stop_all(false); run(5);
    motor_set(WHEEL_FR, 500);                    /* 另一侧仍在前进 */
    motor_set(WHEEL_FL, -50); run(100);          /* 倒推 100 ms */
    CHECK(!motor_reverse_locked(WHEEL_FL), "3 s 前未锁定");
    run(2950);                                    /* 累计 3050 ms → 锁定 */
    CHECK(motor_reverse_locked(WHEEL_FL), "超过 3 s 锁定");
    CHECK(g_duty[WHEEL_FL] == 0, "锁定后目标归零并滑行");
    CHECK(g_duty[WHEEL_FR] == 0, "任一轮超时后四轮一起停止");

    /* 锁定期间再发倒推被忽略（还没滑够 200 ms） */
    motor_set(WHEEL_FL, -300); run(20);
    motor_set(WHEEL_FR, 500); run(1);
    CHECK(motor_reverse_locked(WHEEL_FL), "锁定期间仍在锁定");
    CHECK(g_duty[WHEEL_FL] == 0, "锁定期间忽略倒推");
    CHECK(g_duty[WHEEL_FR] == 0, "冷却期间拒绝其他轮目标");

    /* 滑行满 200 ms 解锁 */
    run(250);
    CHECK(!motor_reverse_locked(WHEEL_FL), "滑行 200 ms 后解锁");

    /* 解锁后可再次倒推 */
    motor_set(WHEEL_FL, -300); run(100);
    CHECK(g_duty[WHEEL_FL] == 700, "解锁后可倒推");

    /* 停止全体：清零并复位锁定 */
    motor_stop_all(false); run(5);
    CHECK(g_duty[WHEEL_FL] == 0 && !motor_reverse_locked(WHEEL_FL), "stop_all 复位");

    printf(fails ? "MOTOR TESTS: %d FAIL\n" : "MOTOR TESTS: ALL PASS (%d checks)\n", fails ? fails : checks);
    return fails ? 1 : 0;
}
