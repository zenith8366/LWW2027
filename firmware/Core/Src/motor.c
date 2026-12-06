/* motor.c — 斜坡 + 两种驱动类型的输出映射 + 倒推保护
 *
 * 关键（《小车搭建》§三）：DRV8871 的 IN1=IN2=1 是刹车态，所以反转必须
 * 用「IN2=1, IN1=1-d」。这条逻辑只允许出现在 motor_apply() 里。
 *
 * 倒推保护（同样来自 §三，写死在固件里，业务层不要再算一遍）：
 *   - 反转占空比下限 REV_DUTY_MIN = 50‰：再低 IN1 就落到 950‰ 以上，进入
 *     以刹车为主的区间，电机不转只发热。
 *   - 单次连续倒推不超过 REV_MAX_MS = 3000 ms，超时自动滑行并锁定倒推。
 *   - 两次倒推之间至少滑行 REV_GAP_MS = 200 ms，滑行期间不接受新的倒推。
 */
#include "motor.h"
#include "main.h"   /* HAL 头；CubeMX 生成的 main.h 提供 htim1 / GPIO 定义 */

#define PWM_MAX_PERMILLE   950   /* 留 5% 余量，避免 DRV8871 上下管重叠 */
#define RAMP_STEP_PER_MS   6     /* 6‰/ms ≈ 1 kHz 下 0→950‰ 约 158 ms */

#define REV_DUTY_MIN       50    /* 反转占空比下限，‰ */
#define REV_MAX_MS         3000  /* 单次连续倒推上限 */
#define REV_GAP_MS         200   /* 两次倒推之间的强制滑行时间 */

typedef struct {
    motor_type_t type;
    int16_t  target;     /* 目标占空比（带符号） */
    int16_t  current;    /* 当前占空比（带符号） */
    uint16_t duty_abs;   /* 实际写入定时器的绝对值，给 STATUS 用 */
    uint32_t rev_ms;     /* 本次倒推已持续的毫秒数 */
    uint32_t coast_ms;   /* 停止后已滑行的毫秒数 */
    bool     rev_locked; /* 倒推超时锁定，滑行够 REV_GAP_MS 才解锁 */
} motor_state_t;

static motor_state_t s_m[WHEEL_COUNT];

static const uint32_t s_ch[WHEEL_COUNT] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

void motor_init(motor_type_t type[WHEEL_COUNT])
{
    for (int i = 0; i < WHEEL_COUNT; i++) {
        s_m[i].type = type[i];
        s_m[i].target = 0;
        s_m[i].current = 0;
        s_m[i].duty_abs = 0;
        s_m[i].rev_ms = 0;
        s_m[i].coast_ms = 0;
        s_m[i].rev_locked = false;
        HAL_TIM_PWM_Start(&htim1, s_ch[i]);   /* 会自动置 MOE */
    }
    motor_stop_all(false);
}

static void motor_apply(wheel_t w, int16_t permille)
{
    const int16_t mag = (int16_t)(permille < 0 ? -permille : permille);
    const bool fwd = permille >= 0;
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1;

    switch (s_m[w].type) {
    case MOTOR_TYPE_DRV8871: {
        /* IN2 = 方向；正向 IN1=d，反向 IN1=1-d（d 是期望的电压比例） */
        uint32_t d;
        if (fwd) {
            d = (uint32_t)((PWM_MAX_PERMILLE * mag) / 1000);
        } else {
            d = (uint32_t)(1000 - mag);                 /* 1-d，单位‰ */
            if (d > PWM_MAX_PERMILLE) { d = PWM_MAX_PERMILLE; }
        }
        HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, GPIO_MOTOR_DIR_PIN(w), fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, s_ch[w], (d * arr) / 1000);
        break;
    }
    case MOTOR_TYPE_DRV8876:
    default: {
        /* PH = 方向；EN = d，正反对称（当前不采购，保留分支） */
        const uint32_t duty = (uint32_t)((PWM_MAX_PERMILLE * mag) / 1000);
        HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, GPIO_MOTOR_DIR_PIN(w), fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, s_ch[w], (duty * arr) / 1000);
        break;
    }
    }
    s_m[w].duty_abs = (uint16_t)((PWM_MAX_PERMILLE * mag) / 1000);
}

void motor_set(wheel_t w, int16_t permille)
{
    if (permille > PWM_MAX_PERMILLE)  permille = PWM_MAX_PERMILLE;
    if (permille < -PWM_MAX_PERMILLE) permille = -PWM_MAX_PERMILLE;

    if (permille < 0) {
        /* 下限：慢于 50‰ 的倒推实际是刹车为主，直接抬到 50‰ */
        if (permille > -REV_DUTY_MIN) { permille = -REV_DUTY_MIN; }
        /* 超时锁定期间拒绝新的倒推，保持滑行 */
        if (s_m[w].rev_locked) { return; }
    }
    s_m[w].target = permille;
}

void motor_update(uint32_t dt_ms)
{
    for (int i = 0; i < WHEEL_COUNT; i++) {
        motor_state_t *m = &s_m[i];
        int16_t step = (int16_t)(RAMP_STEP_PER_MS * (int32_t)dt_ms);
        if (step < 1) { step = 1; }

        /* 倒推计时：只在当前确实在反转时累加 */
        if (m->current < 0 && !m->rev_locked) {
            m->rev_ms += dt_ms;
            if (m->rev_ms >= REV_MAX_MS) {
                m->rev_locked = true;   /* 强制改目标 0，下面斜坡滑行 */
                m->target = 0;
            }
        }

        /* 滑行计时：目标与当前都为 0 时累加，够 REV_GAP_MS 解锁并清零计时 */
        if (m->target == 0 && m->current == 0) {
            if (m->coast_ms < REV_GAP_MS) {
                m->coast_ms += dt_ms;
            }
            m->rev_ms = 0;
            if (m->coast_ms >= REV_GAP_MS) {
                m->rev_locked = false;
            }
        } else {
            m->coast_ms = 0;
        }

        if (m->current < m->target) {
            m->current = (int16_t)((m->target - m->current) <= step ? m->target : m->current + step);
        } else if (m->current > m->target) {
            m->current = (int16_t)((m->current - m->target) <= step ? m->target : m->current - step);
        }
        motor_apply((wheel_t)i, m->current);
    }
}

void motor_stop_all(bool brake)
{
    for (int i = 0; i < WHEEL_COUNT; i++) {
        s_m[i].target = 0;
        s_m[i].current = 0;
        s_m[i].rev_ms = 0;
        s_m[i].coast_ms = 0;
        s_m[i].rev_locked = false;
        __HAL_TIM_SET_COMPARE(&htim1, s_ch[i], 0);
        if (brake) {
            /* 两种驱动都是 IN1=IN2=1 进入刹车 */
            HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, GPIO_MOTOR_DIR_PIN(i), GPIO_PIN_SET);
        }
        s_m[i].duty_abs = 0;
    }
}

uint16_t motor_duty(wheel_t w)
{
    return s_m[w].duty_abs;
}

bool motor_busy(void)
{
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (s_m[i].current != s_m[i].target) { return true; }
    }
    return false;
}

bool motor_reverse_locked(wheel_t w)
{
    return s_m[w].rev_locked;
}
