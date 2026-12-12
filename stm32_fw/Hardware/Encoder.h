#ifndef __ENCODER_H
#define __ENCODER_H

#define ENCODER_CPR_WHEEL    408.173333f
#define ENCODER_RAD_PER_CNT  (6.283185307f / ENCODER_CPR_WHEEL)

void Encoder_Init(void);
int16_t Encoder_Get(uint8_t n);

#endif
