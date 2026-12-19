/* motor.c — 斜坡 + 两种驱动类型的输出映射 + 倒推保护
 *
 * 关键（《小车搭建》§三）：DRV8871 的 IN1=IN2=1 是刹车态，所以反转必须
 * 用「IN2=1, IN1=1-d」。这条逻辑只允许出现在 motor_apply() 里。
 *
 * 倒推保护（同样来自 §三，写死在固件里，业务层不要再算一遍）：
 *   - 反转占空比下限 REV_DUTY_MIN = 50‰：再低 IN1 就落到 950‰ 以上，进入
 *     以刹车为主的区间，电机不转只发热。
 *   - 任一轮连续反转达到 REV_MAX_MS = 3000 ms，四轮一起滑行。
 *   - 滑行 REV_GAP_MS = 200 ms 后才接受新的目标。
 */
#include "motor.h"
#include "main.h"   /* HAL 头；CubeMX 生成的 main.h 提供 htim1 / GPIO 定义 */

#define PWM_MAX_PERMILLE   MOTOR_MAX_PERMILLE
#define RAMP_STEP_PER_MS   6     /* 6‰/ms ≈ 1 kHz 下 0→950‰ 约 158 ms */

#define REV_DUTY_MIN       MOTOR_MIN_REVERSE_PERMILLE
#define REV_MAX_MS         3000  /* 单次连续倒推上限 */
#define REV_GAP_MS         200   /* 两次倒推之间的强制滑行时间 */

typedef struct {
    motor_type_t type;
    int16_t  target;     /* 目标占空比（带符号） */
    int16_t  current;    /* 当前占空比（带符号） */
    uint16_t duty_abs;   /* 实际写入定时器的绝对值，给 STATUS 用 */
    uint32_t rev_ms;     /* 本次倒推已持续的毫秒数 */
    bool     brake_hold; /* 保持制动，直到收到新的目标 */
    bool     dir_high;
} motor_state_t;

static motor_state_t s_m[WHEEL_COUNT];
static bool s_reverse_hold;
static uint32_t s_reverse_hold_ms;

static const uint32_t s_ch[WHEEL_COUNT] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

void motor_init(motor_type_t type[WHEEL_COUNT])
{
    s_reverse_hold = false;
    s_reverse_hold_ms = 0;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        s_m[i].type = type[i];
        s_m[i].target = 0;
        s_m[i].current = 0;
        s_m[i].duty_abs = 0;
        s_m[i].rev_ms = 0;
        s_m[i].brake_hold = false;
        s_m[i].dir_high = false;
    }
    motor_stop_all(false);
    for (int i = 0; i < WHEEL_COUNT; i++) {
        HAL_TIM_PWM_Start(&htim1, s_ch[i]);   /* 会自动置 MOE */
    }
}

static void motor_apply(wheel_t w, int16_t permille)
{
    const int16_t mag = (int16_t)(permille < 0 ? -permille : permille);
    const bool fwd = permille >= 0;
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1;
    uint16_t effective = (uint16_t)mag;
    uint32_t compare;
    bool dir_high;

    switch (s_m[w].type) {
    case MOTOR_TYPE_DRV8871: {
        /* IN2 = 方向；正向 IN1=d，反向 IN1=1-d（d 是期望的电压比例） */
        uint32_t d;
        if (fwd) {
            d = (uint32_t)mag;
        } else {
            d = (uint32_t)(1000 - mag);                 /* 1-d，单位‰ */
            if (d > PWM_MAX_PERMILLE) { d = PWM_MAX_PERMILLE; }
            effective = (uint16_t)(1000u - d);
        }
        dir_high = !fwd;
        compare = (d * arr) / 1000;
        break;
    }
    case MOTOR_TYPE_DRV8876:
    default: {
        /* PH = 方向；EN = d，正反对称（当前不采购，保留分支） */
        const uint32_t duty = (uint32_t)mag;
        dir_high = fwd;
        compare = (duty * arr) / 1000;
        break;
    }
    }
    motor_state_t *m = &s_m[w];
    /* Leaving a held brake toward forward must not expose reverse drive. */
    if (m->brake_hold && m->dir_high && !dir_high) {
        HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, GPIO_MOTOR_DIR_PIN(w), GPIO_PIN_RESET);
        m->dir_high = false;
    }
    __HAL_TIM_SET_COMPARE(&htim1, s_ch[w], compare);
    if (dir_high != m->dir_high || m->brake_hold) {
        /* Latch the new PWM before changing direction GPIO. */
        HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);
        if (dir_high != m->dir_high) {
            HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, GPIO_MOTOR_DIR_PIN(w),
                              dir_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
    }
    m->dir_high = dir_high;
    m->brake_hold = false;
    s_m[w].duty_abs = effective;
}

void motor_set(wheel_t w, int16_t permille)
{
    if ((unsigned)w >= WHEEL_COUNT || s_reverse_hold) { return; }
    if (permille > PWM_MAX_PERMILLE)  permille = PWM_MAX_PERMILLE;
    if (permille < -PWM_MAX_PERMILLE) permille = -PWM_MAX_PERMILLE;

    if (permille < 0) {
        /* 下限：慢于 50‰ 的倒推实际是刹车为主，直接抬到 50‰ */
        if (permille > -REV_DUTY_MIN) { permille = -REV_DUTY_MIN; }
    }
    s_m[w].target = permille;
}

void motor_update(uint32_t dt_ms)
{
    if (dt_ms == 0) { return; }
    if (s_reverse_hold) {
        if (dt_ms >= REV_GAP_MS - s_reverse_hold_ms) {
            s_reverse_hold = false;
            s_reverse_hold_ms = 0;
        } else {
            s_reverse_hold_ms += dt_ms;
        }
        return;
    }

    for (int i = 0; i < WHEEL_COUNT; i++) {
        motor_state_t *m = &s_m[i];
        int16_t step = dt_ms >= 159u ? PWM_MAX_PERMILLE : (int16_t)(RAMP_STEP_PER_MS * dt_ms);

        if (m->current < 0) {
            if (dt_ms >= REV_MAX_MS - m->rev_ms) {
                /* Stop all wheels together when any reverse limit is reached. */
                motor_stop_all(false);
                s_reverse_hold = true;
                s_reverse_hold_ms = 0;
                return;
            }
            m->rev_ms += dt_ms;
        } else {
            m->rev_ms = 0;
        }
        if (m->brake_hold && m->target == 0 && m->current == 0) { continue; }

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
    const uint32_t full = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1u;
    /* TIM1 CCR is 16-bit. An unrepresentable full-scale value must coast. */
    const bool use_brake = brake && full != 0u && full <= UINT16_MAX;
    uint16_t release_brake = 0;
    if (!use_brake) {
        for (int i = 0; i < WHEEL_COUNT; ++i) {
            if (s_m[i].brake_hold && s_m[i].dir_high) {
                release_brake |= GPIO_MOTOR_DIR_PIN(i);
            }
        }
        /* Release IN2 before dropping IN1 to avoid the reverse input state. */
        if (release_brake) {
            HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, release_brake, GPIO_PIN_RESET);
        }
    }
    for (int i = 0; i < WHEEL_COUNT; i++) {
        s_m[i].target = 0;
        s_m[i].current = 0;
        s_m[i].rev_ms = 0;
        s_m[i].brake_hold = use_brake;
        s_m[i].dir_high = use_brake && s_m[i].type == MOTOR_TYPE_DRV8871;
        /* DRV8871 brake requires IN1 high and IN2 high. */
        __HAL_TIM_SET_COMPARE(&htim1, s_ch[i],
                              use_brake && s_m[i].type == MOTOR_TYPE_DRV8871 ? full : 0u);
        s_m[i].duty_abs = 0;
    }
    /* Transfer preloaded CCR values before changing the GPIO directions. */
    HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);
    uint16_t set_mask = 0, reset_mask = 0;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (use_brake && s_m[i].type == MOTOR_TYPE_DRV8871) {
            set_mask |= GPIO_MOTOR_DIR_PIN(i);
        } else {
            reset_mask |= GPIO_MOTOR_DIR_PIN(i);
        }
    }
    if (reset_mask) { HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, reset_mask, GPIO_PIN_RESET); }
    if (set_mask) { HAL_GPIO_WritePin(GPIO_MOTOR_DIR_PORT, set_mask, GPIO_PIN_SET); }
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
    return (unsigned)w < WHEEL_COUNT && s_reverse_hold;
}
