/**
 ******************************************************************************
 * @file    bsp_can.c
 * @version V1.0.0
 * @date    2026.03.04
 * @brief   CAN通信功能函数
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 无
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "bsp_can.h"
#include "fdcan.h"
#include "string.h"
#include "gimbal_task.h"
#include "shoot_task.h"
#include "gim_cha_task.h"
#include "FOC_2305.h"

/* Defines ----------------------------------------------------------------- */

/* Global variable --------------------------------------------------------- */
FDCAN_RxHeaderTypeDef RxHeader1;
uint8_t g_Can1RxData[64];

FDCAN_RxHeaderTypeDef RxHeader2;
uint8_t g_Can2RxData[64];

FDCAN_RxHeaderTypeDef RxHeader3;
uint8_t g_Can3RxData[64];

/* Static Fun -------------------------------------------------------------- */

/* Functions --------------------------------------------------------------- */
/**
 * @brief  FDCAN1过滤器和中断配置
 * @param  无
 * @return 无
 * @note   无
 */
void FDCAN1_Config(void)
{
	FDCAN_FilterTypeDef sFilterConfig;
	/* 配置Rx过滤器 */	
	sFilterConfig.IdType = FDCAN_STANDARD_ID; //标准ID
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;

	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/* 配置扩展ID Rx过滤器 */
	/* 扩展过滤器索引与标准过滤器索引是两套独立地址空间，索引0对扩展帧未被占用 */
	/* FilterID1是ID，FilterID2是掩码；掩码为0表示全通，任意扩展ID均命中并进入RXFIFO0 */
	/* 同时把此前从未被初始化、内容未定义的EFT[0]变成确定状态 */
	sFilterConfig.IdType = FDCAN_EXTENDED_ID; //扩展ID
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;

	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/* 全局过滤器配置 */
	/* 接收到消息ID为标准ID，过滤器不匹配，则拒绝标准ID远程帧 */
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}
	
	/* 激活RX FIFO0新消息通知中断 */
	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	
  	/* 启动FDCAN模块 */
  	if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  	{
  	  Error_Handler();
  	}
}

/**
 * @brief  FDCAN2过滤器和中断配置
 * @param  无
 * @return 无
 * @note   无
 */
void FDCAN2_Config(void)
{
	FDCAN_FilterTypeDef sFilterConfig;
	/* 配置Rx过滤器 */
	sFilterConfig.IdType =  FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 1;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;
	if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/* 全局过滤器配置 */
	/* 接收到消息ID为标准ID，过滤器不匹配，则拒绝标准ID远程帧 */
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}

	/* 激活RX FIFO1新消息通知中断 */
	if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	
	/* 启动FDCAN模块 */
	if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief  FDCAN3过滤器和中断配置
 * @param  无
 * @return 无
 * @note   无
 */
void FDCAN3_Config(void)
{
	FDCAN_FilterTypeDef sFilterConfig;
	/* 配置Rx过滤器 */
	sFilterConfig.IdType =  FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 2;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;
	if (HAL_FDCAN_ConfigFilter(&hfdcan3, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/* 全局过滤器配置 */
	/* 接收到消息ID为标准ID，过滤器不匹配，则拒绝标准ID远程帧 */
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}

	/* 激活RX FIFO0新消息通知中断 */
	if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	
	/* 启动FDCAN模块 */
	if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief  CAN发送数据
 * @param  hcan: CAN句柄
 * @param  id: 	 CAN ID
 * @param  data: 数据指针
 * @param  len:  数据长度
 * @return 0: 	 成功
 * @note   无
 */
static uint8_t canx_send_frame(FDCAN_HandleTypeDef *hcan, uint32_t id, uint32_t id_type, uint8_t *data, uint32_t len)
{
	FDCAN_TxHeaderTypeDef TxHeader;

	TxHeader.Identifier = id;
	TxHeader.IdType =  id_type;
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;
	if(len<=8){
		TxHeader.DataLength = len<<16;
	}else if(len==12){
		TxHeader.DataLength = FDCAN_DLC_BYTES_12;
	}else if(len==16){
		TxHeader.DataLength = FDCAN_DLC_BYTES_16;
	}else if(len==20){
		TxHeader.DataLength = FDCAN_DLC_BYTES_20;
	}else if(len==24){
		TxHeader.DataLength = FDCAN_DLC_BYTES_24;	
	}else if(len==48){
		TxHeader.DataLength = FDCAN_DLC_BYTES_48;
	}else if(len==64){
		TxHeader.DataLength = FDCAN_DLC_BYTES_64;
	}
											
	TxHeader.ErrorStateIndicator =  FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF; // 比特率切换关闭，仅用于经典CAN
	TxHeader.FDFormat =  FDCAN_CLASSIC_CAN; // 经典CAN
	TxHeader.TxEventFifoControl =  FDCAN_NO_TX_EVENTS;
	TxHeader.MessageMarker = 0; // 消息标记

	 HAL_FDCAN_AddMessageToTxFifoQ(hcan, &TxHeader, data);
	 return 0;
}

/**
 * @brief  CAN发送标准帧数据
 * @param  hcan: CAN句柄
 * @param  id: 	 标准CAN ID (0x000~0x7FF)
 * @param  data: 数据指针
 * @param  len:  数据长度
 * @return 0: 	 成功
 * @note   无
 */
uint8_t canx_send_data(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
	return canx_send_frame(hcan, id, FDCAN_STANDARD_ID, data, len);
}

/**
 * @brief  CAN发送扩展帧数据
 * @param  hcan: CAN句柄
 * @param  id: 	 扩展CAN ID，29位 (0x00000000~0x1FFFFFFF)
 * @param  data: 数据指针
 * @param  len:  数据长度
 * @return 0: 	 成功
 * @note   无
 */
uint8_t canx_send_ext_data(FDCAN_HandleTypeDef *hcan, uint32_t id, uint8_t *data, uint32_t len)
{
	return canx_send_frame(hcan, id, FDCAN_EXTENDED_ID, data, len);
}

/* Private functions ------------------------------------------------------- */

/* Interrupt functions ----------------------------------------------------- */
/**
 * @brief  FDCAN RxFifo0回调函数
 * @param  hfdcan: FDCAN句柄
 * @param  RxFifo0ITs: RxFifo0中断标志
 * @return 无
 * @note   在FDCAN1和FDCAN3接收到新消息时调用
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{ 
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    if(hfdcan->Instance == FDCAN1)
    {
		/* 从RX_FIFO0检索Rx消息 */
		memset(g_Can1RxData, 0, sizeof(g_Can1RxData));	//清空接收缓冲区	
		HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader1, g_Can1RxData);
			
		if(RxHeader1.IdType == FDCAN_STANDARD_ID)
		{
			switch(RxHeader1.Identifier)
			{
				case Gimbal_J4310_Motor_Pitch_RXID:
					DM_Motor_Info_Update(&Gimbal.DM_Motor, g_Can1RxData, RxHeader1.DataLength);
					break;
				case Shoot_Motor_FIR1_RxID:
					DJI_Motor_Info_Update(&Shoot.Motor[SHOOT_FIR1_ID], g_Can1RxData, RxHeader1.DataLength);
					break;
				case Shoot_Motor_FIR2_RxID:
					DJI_Motor_Info_Update(&Shoot.Motor[SHOOT_FIR2_ID], g_Can1RxData, RxHeader1.DataLength);
					break;
//				case Chassis_3508_Motor1_RxID  :DJI_Motor_Info_Update(&Chassis_Ctrl.Wheel_Motor[0],g_Can1RxData,RxHeader1.DataLength);break;
//				case Chassis_3508_Motor2_RxID  :DJI_Motor_Info_Update(&Chassis_Ctrl.Wheel_Motor[1],g_Can1RxData,RxHeader1.DataLength);break;	
//				case Chassis_3508_Motor3_RxID  :DJI_Motor_Info_Update(&Chassis_Ctrl.Wheel_Motor[2],g_Can1RxData,RxHeader1.DataLength);break;
//				case Chassis_3508_Motor4_RxID  :DJI_Motor_Info_Update(&Chassis_Ctrl.Wheel_Motor[3],g_Can1RxData,RxHeader1.DataLength);break;
			
				default: break;
			}
		}
		else
		{
			switch(RxHeader1.Identifier)
			{
				case (STATUS_MESSAGE_1_CMD << 8) | (SHOOT_FIR1_2305_ID):
					FOC_2305_Motor_Info_Update(&Shoot.FOC_2305_Motor, g_Can1RxData, RxHeader1.DataLength, STATUS_MESSAGE_1_CMD);
					break;
				case (STATUS_MESSAGE_4_CMD << 8) | (SHOOT_FIR1_2305_ID):
					FOC_2305_Motor_Info_Update(&Shoot.FOC_2305_Motor, g_Can1RxData, RxHeader1.DataLength, STATUS_MESSAGE_4_CMD);
					break;
				default: break;
			}
		}
					
	}
	else if(hfdcan->Instance == FDCAN3)
	{
		/* 从RX_FIFO0检索Rx消息 */
		memset(g_Can3RxData, 0, sizeof(g_Can3RxData));	// 清空接收缓冲区	
		HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader3, g_Can3RxData);
			
		switch(RxHeader3.Identifier)
		{
			case GIM_TO_CHA_TXID1:
				remote_ctrl.rc.ch[0] = (int16_t)(((uint16_t)g_Can3RxData[0] << 8) | (uint16_t)g_Can3RxData[1]);
				remote_ctrl.rc.ch[1] = (int16_t)(((uint16_t)g_Can3RxData[2] << 8) | (uint16_t)g_Can3RxData[3]);
				remote_ctrl.rc.ch[2] = (int16_t)(((uint16_t)g_Can3RxData[4] << 8) | (uint16_t)g_Can3RxData[5]);
				remote_ctrl.rc.ch[3] = (int16_t)(((uint16_t)g_Can3RxData[6] << 8) | (uint16_t)g_Can3RxData[7]);
				break;
			case GIM_TO_CHA_TXID2:
				remote_ctrl.rc.ch[4] = (int16_t)(((uint16_t)g_Can3RxData[0] << 8) | (uint16_t)g_Can3RxData[1]);
				remote_ctrl.rc.s[0] = g_Can3RxData[2];
				remote_ctrl.rc.s[1] = g_Can3RxData[3];
				remote_ctrl.key.v = ((uint16_t)g_Can3RxData[4] << 8) | (uint16_t)g_Can3RxData[5];
				remote_ctrl.rc_lost = g_Can3RxData[6];
				remote_ctrl.online_cnt = g_Can3RxData[7];
				break;
			case GIM_TO_CHA_TXID3:
				remote_ctrl.mouse.x = (int16_t)(((uint16_t)g_Can3RxData[0] << 8) | (uint16_t)g_Can3RxData[1]);
				remote_ctrl.mouse.y = (int16_t)(((uint16_t)g_Can3RxData[2] << 8) | (uint16_t)g_Can3RxData[3]);
				remote_ctrl.mouse.z = (int16_t)(((uint16_t)g_Can3RxData[4] << 8) | (uint16_t)g_Can3RxData[5]);
				remote_ctrl.mouse.press_l = g_Can3RxData[6];
				remote_ctrl.mouse.press_r = g_Can3RxData[7];
				break;
			case Gimbal_6020_Motor_Yaw_RXID:
				DJI_Motor_Info_Update(&Gimbal.DJI_Motor, g_Can3RxData, RxHeader3.DataLength);
				break;
			default: break;
		}
	}
  }
}

/**
 * @brief  FDCAN RxFifo1回调函数
 * @param  hfdcan: FDCAN句柄
 * @param  RxFifo1ITs: RxFifo1中断标志
 * @return 无
 * @note   在FDCAN2接收到新消息时调用
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET)
  {
    if(hfdcan->Instance == FDCAN2)
    {
		/* 从RX_FIFO1检索Rx消息 */
		memset(g_Can2RxData, 0, sizeof(g_Can2RxData));
		HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader2, g_Can2RxData);
		switch(RxHeader2.Identifier)
		{
			case Gimbal_6020_Motor_Yaw_RXID:
				DJI_Motor_Info_Update(&Gimbal.DJI_Motor, g_Can2RxData, RxHeader2.DataLength);
				break;
			case Shoot_Motor_FEEDER_RxID:
				DJI_Motor_Info_Update(&Shoot.Motor[2], g_Can2RxData, RxHeader2.DataLength);
				break;
//			case Chassis_J4340_Motor_L_RxID:DM_Motor_Info_Update(&Chassis_Ctrl.Joint_Motor[LEFT],g_Can2RxData,RxHeader2.DataLength);break;
//			case Chassis_J4340_Motor_R_RxID:DM_Motor_Info_Update(&Chassis_Ctrl.Joint_Motor[RIGHT],g_Can2RxData,RxHeader2.DataLength);break;				
			default: break;
		}	
    }
  }
}

/* ------------------------------------------------------------------------- */
