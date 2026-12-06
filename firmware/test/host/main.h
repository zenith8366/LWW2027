#ifndef STUB_MAIN_H
#define STUB_MAIN_H
#include <stdint.h>
#include <stdbool.h>
typedef struct { void *Instance; uint32_t ARR; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1;
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 4u
#define TIM_CHANNEL_3 8u
#define TIM_CHANNEL_4 12u
typedef struct { int dummy; } GPIO_TypeDef;
#define GPIO_MOTOR_DIR_PORT ((GPIO_TypeDef *)0)
#define GPIO_MOTOR_DIR_PIN(w) (1u << (w))
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
int  HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch);
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, int state);
void stub_set_compare(TIM_HandleTypeDef *h, uint32_t ch, uint32_t v);
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->ARR)
#define __HAL_TIM_SET_COMPARE(h,ch,v) stub_set_compare((h), (ch), (v))
#endif
