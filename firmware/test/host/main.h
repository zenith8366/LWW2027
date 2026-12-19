#ifndef STUB_MAIN_H
#define STUB_MAIN_H
#include <stdint.h>
#include <stdbool.h>
typedef struct { void *Instance; uint32_t ARR; } TIM_HandleTypeDef;
extern TIM_HandleTypeDef htim1;
typedef struct { int dummy; } UART_HandleTypeDef;
typedef struct { int dummy; } IWDG_HandleTypeDef;
extern UART_HandleTypeDef huart2;
extern IWDG_HandleTypeDef hiwdg;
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
#define TIM_EVENTSOURCE_UPDATE 1u
int  HAL_TIM_GenerateEvent(TIM_HandleTypeDef *h, uint32_t event);
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, int state);
void stub_set_compare(TIM_HandleTypeDef *h, uint32_t ch, uint32_t v);
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->ARR)
#define __HAL_TIM_SET_COMPARE(h,ch,v) stub_set_compare((h), (ch), (v))

void HAL_Init(void);
void SystemClock_Config(void);
void MX_GPIO_Init(void);
void MX_TIM1_Init(void);
void MX_TIM2_Init(void);
void MX_TIM3_Init(void);
void MX_TIM4_Init(void);
void MX_TIM8_Init(void);
void MX_USART2_UART_Init(void);
void MX_IWDG_Init(void);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
int HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *data, uint16_t len);
int HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *data, uint16_t len, uint32_t timeout);
int HAL_IWDG_Refresh(IWDG_HandleTypeDef *w);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u);
#endif
