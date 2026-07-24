#ifndef _BSP_VOFA_H
#define _BSP_VOFA_H
#include "main.h"

#define VOFA_CH_NUM  6   // 通道数，改了这里其它地方自动变

extern float   vofa_data[VOFA_CH_NUM];
extern uint8_t vofa_tx_buf[VOFA_CH_NUM * 4 + 4];

void Vofa_Init(void);
void Vofa_Send(void);

#endif
