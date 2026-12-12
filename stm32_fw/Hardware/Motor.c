#include "stm32f10x.h"
#include "PWM.h"

void Motor_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
	PWM_Init();
}

void Motor_SetDuty(uint8_t n, float duty)
{
	uint16_t ccr;

	if (duty > 1.0f) {
		duty = 1.0f;
	} else if (duty < -1.0f) {
		duty = -1.0f;
	}

	if (n == 1) {
		if (duty > 0.0002f) {
			ccr = (uint16_t)(duty * (float)PWM_MAX_ARR + 0.5f);
			GPIO_SetBits(GPIOB, GPIO_Pin_12);
			GPIO_ResetBits(GPIOB, GPIO_Pin_13);
			PWM_SetCompare1(ccr);
		} else if (duty < -0.0002f) {
			ccr = (uint16_t)(-duty * (float)PWM_MAX_ARR + 0.5f);
			GPIO_ResetBits(GPIOB, GPIO_Pin_12);
			GPIO_SetBits(GPIOB, GPIO_Pin_13);
			PWM_SetCompare1(ccr);
		} else {
			GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13);
			PWM_SetCompare1(0);
		}
	} else if (n == 2) {
		if (duty > 0.0002f) {
			ccr = (uint16_t)(duty * (float)PWM_MAX_ARR + 0.5f);
			GPIO_ResetBits(GPIOB, GPIO_Pin_14);
			GPIO_SetBits(GPIOB, GPIO_Pin_15);
			PWM_SetCompare2(ccr);
		} else if (duty < -0.0002f) {
			ccr = (uint16_t)(-duty * (float)PWM_MAX_ARR + 0.5f);
			GPIO_SetBits(GPIOB, GPIO_Pin_14);
			GPIO_ResetBits(GPIOB, GPIO_Pin_15);
			PWM_SetCompare2(ccr);
		} else {
			GPIO_ResetBits(GPIOB, GPIO_Pin_14 | GPIO_Pin_15);
			PWM_SetCompare2(0);
		}
	}
}

void Motor_SetPWM(uint8_t n, int8_t PWM)
{
	Motor_SetDuty(n, (float)PWM * 0.01f);
}
