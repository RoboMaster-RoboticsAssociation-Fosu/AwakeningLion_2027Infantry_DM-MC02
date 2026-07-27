#ifndef _BSP_VOFA_H
#define _BSP_VOFA_H
#include "main.h"

#define VOFA_CH_NUM  6   // ͨ�������������������ط��Զ���

extern float   vofa_data[VOFA_CH_NUM];
extern uint8_t vofa_tx_buf[VOFA_CH_NUM * 4 + 4];

void Vofa_Init(void);
void Vofa_Send();

#endif
