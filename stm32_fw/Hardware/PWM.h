#ifndef __PWM_H
#define __PWM_H

#define PWM_MAX_ARR  3600U

void PWM_Init(void);
void PWM_SetCompare1(uint16_t Compare);
void PWM_SetCompare2(uint16_t Compare);

#endif
