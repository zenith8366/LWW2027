/* motor.h — 四轮驱动抽象：当前四轮全部为 DRV8871(IN/IN)
 *
 * PH/EN 型（DRV8876）分支保留在 motor.c 里，当前四轮都不走该分支。
 *
 * 真实引脚（《小车搭建》§三）：
 *   FL: IN1/TIM1_CH1 = PA8   IN2/DIR = PC8
 *   FR: IN1/TIM1_CH2 = PA9   IN2/DIR = PC9
 *   RL: IN1/TIM1_CH3 = PA10  IN2/DIR = PC10
 *   RR: IN1/TIM1_CH4 = PA11  IN2/DIR = PC11
 *
 * 注意 TIM1 是高级定时器：HAL_TIM_PWM_Start() 会自动置 MOE，
 * 用寄存器/LL 驱动时必须手动 TIM1->BDTR |= TIM_BDTR_MOE。
 *
 * 倒推保护写在 motor.c 里（下限 50‰、单次 3 s、间隔滑行 200 ms），
 * 上层只给带符号的速度，不要自己再裁剪。
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    MOTOR_TYPE_DRV8871 = 0,   /* IN/IN：反转要 1-d */
    MOTOR_TYPE_DRV8876 = 1,   /* PH/EN：正反转对称 */
} motor_type_t;

typedef enum { WHEEL_FL = 0, WHEEL_FR, WHEEL_RL, WHEEL_RR, WHEEL_COUNT } wheel_t;

#define MOTOR_MAX_PERMILLE          950
#define MOTOR_MIN_REVERSE_PERMILLE   50

void motor_init(motor_type_t type[WHEEL_COUNT]);
void motor_stop_all(bool brake);      /* brake=true 短路刹车，false 滑行 */
void motor_set(wheel_t w, int16_t permille);   /* -950..950，正=前进 */
void motor_update(uint32_t dt_ms);    /* 斜坡 + 输出 + 倒推保护，1 kHz 调用 */
uint16_t motor_duty(wheel_t w);       /* 当前占空比‰，给 STATUS 用 */
bool motor_busy(void);                /* 是否仍在执行目标速度 */
bool motor_reverse_locked(wheel_t w); /* 倒推超时锁：等待滑行解锁 */

#endif /* MOTOR_H */
