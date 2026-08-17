/**
 ******************************************************************************
 * @file    PC_Comm.c
 * @version V1.0.0
 * @date    2026.04.11
 * @brief   上位机通信驱动实现
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 模板示例 未运用到实际工程里面
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "PC_Comm.h"
#include <string.h>
#include <CRC.h>

/* Defines ----------------------------------------------------------------- */

/* Global variable --------------------------------------------------------- */
PC_Info_RX_Typedef PC_RxInfo = {
    .online_cnt = 0xFAU,
    .pc_lost = true,
};
PC_Info_TX_Typedef PC_TxInfo;

__attribute__((section (".AXI_SRAM"))) uint8_t PC_MultiRx_Buf[PC_RX_DATA_LEN];

/* Static Fun -------------------------------------------------------------- */

/* Functions --------------------------------------------------------------- */
/**
 * @brief	上位机数据解包
 * @param	buff: 接收数据缓冲区指针
 * @param	PC_Info: 上位机信息结构体指针
 * @return	无
 * @note	无
 */
void PC_Info_Update(uint8_t *buff,PC_Info_RX_Typedef *PC_Info)
{
	PC_Info->SOF = buff[0];
	if(PC_Info->SOF == PC_RxHEAD)
	{
		PC_Info->data_length = buff[1] | buff[2] << 8;
        PC_Info->seq = buff[3];
        PC_Info->CRC8 = buff[4];
//        if (Verify_CRC8_Check_Sum(buff, 5))
//        {
            PC_Info->cmd_id = buff[5] | buff[6] << 8;
            PC_Info->yaw = buff[7] | buff[8] << 8 | buff[9] << 16 | buff[10] << 24;
            PC_Info->pitch = buff[11] | buff[12] << 8 | buff[13] << 16 | buff[14] << 24;
            PC_Info->shoot = buff[15];
            PC_Info->crc16 = buff[16] | buff[17] << 8;

//            if(!Verify_CRC16_Check_Sum(buff, 18))
//            {
//                PC_Info->cmd_id = 0;
//                PC_Info->yaw = 0;
//                PC_Info->pitch = 0;
//                PC_Info->shoot = 0;
//                return;
//            }

            PC_Info->pc_lost = false;
            PC_Info->online_cnt = 0xFAu;
//        }
//        else
//        {
//            PC_Info->SOF = 0;
//            PC_Info->data_length = 0;
//            PC_Info->seq = 0;
//        }
    }
}

/**
 * @brief	上位机数据上传
 * @param	无
 * @return	无
 * @note	无
 */
void PC_Info_Upload()
{

}

/**
 * @brief	上位机离线检测
 * @param	PC_Info: 上位机信息结构体指针
 * @return	无
 * @note	在线计数值低于阈值时判定为离线
 */
void PC_Offline_Detect(PC_Info_RX_Typedef *PC_Info)
{
    if(PC_Info->online_cnt <= 0x32U)
    {
        memset(PC_Info,0,sizeof(PC_Info_RX_Typedef));
        PC_Info->pc_lost = true;
    }
    else if(PC_Info->online_cnt > 0)
    {
        PC_Info->online_cnt--;
    }
}

/* Private functions ------------------------------------------------------- */

/* Interrupt functions ----------------------------------------------------- */

/* ------------------------------------------------------------------------- */