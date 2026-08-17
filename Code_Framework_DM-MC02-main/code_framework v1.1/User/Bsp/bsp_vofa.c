#include "bsp_vofa.h"
#include "main.h"
#include "usart.h"
#include "string.h"
#include "gimbal_task.h"
#include "shoot_task.h"

float   vofa_data[VOFA_CH_NUM] = {0};
uint8_t vofa_tx_buf[VOFA_CH_NUM * 4 + 4];

static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F}; //justfoat֡βд��



void Vofa_Init(void)
{
	
    memcpy(vofa_tx_buf + VOFA_CH_NUM * 4, tail, 4);
}

/* 填数据，发DMA */
void Vofa_Send()
{
	if (huart10.gState != HAL_UART_STATE_READY)
        return;  // 发送失败则跳过
	
	vofa_data[0] = Shoot.feeder_target_angle; 
	vofa_data[1] = Shoot.feeder_angle_start;
	vofa_data[2] = Shoot.Motor[2].Data.SET_Current; 
	vofa_data[3] = Shoot.last_feeder_angle_start;
	vofa_data[4] = 0;
	vofa_data[5] = 0;
    memcpy(vofa_tx_buf, vofa_data, VOFA_CH_NUM * 4);
    HAL_UART_Transmit_DMA(&huart10, vofa_tx_buf, sizeof(vofa_tx_buf));
}
