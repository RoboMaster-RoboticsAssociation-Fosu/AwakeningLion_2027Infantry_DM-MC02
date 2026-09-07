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

uint8_t PC_UploadBuf[PC_TX_BUF_LEN];
uint8_t usb_cnt;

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
    PC_turn_Typedef yaw_conv, pitch_conv;
	PC_Info->SOF = buff[0];
	if(PC_Info->SOF == PC_RxHEAD)
	{
		PC_Info->data_length = buff[1] | (buff[2] << 8);
        if(PC_Info->data_length == PC_RX_DATA_LEN)
        {
            PC_Info->seq = buff[3];
            PC_Info->CRC8 = buff[4];
            if (Verify_CRC8_Check_Sum(buff, 5))
            {
                PC_Info->cmd_id = buff[5] | (buff[6] << 8);

                yaw_conv.uval = (uint32_t)buff[7] | (uint32_t)(buff[8] << 8) 
                | (uint32_t)(buff[9] << 16) | (uint32_t)(buff[10] << 24);
                PC_Info->yaw = yaw_conv.fval;
                pitch_conv.uval = (uint32_t)buff[11] | (uint32_t)(buff[12] << 8) 
                | (uint32_t)(buff[13] << 16) | (uint32_t)(buff[14] << 24);
                PC_Info->pitch = pitch_conv.fval;

                PC_Info->shoot = buff[15];
                PC_Info->crc16 = buff[16] | (buff[17] << 8);

                if(!Verify_CRC16_Check_Sum(buff, 18))
                {
                    PC_Info->cmd_id = 0;
                    PC_Info->yaw = 0;
                    PC_Info->pitch = 0;
                    PC_Info->shoot = 0;
                    return;
                }

                PC_Info->pc_lost = false;
                PC_Info->online_cnt = 0xFAu;
            }
        }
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
    PC_turn_Typedef yaw_conv, pitch_conv, roll_conv, bullet_speed_conv, heat_conv;

    PC_TxInfo.SOF = PC_RxHEAD;
    PC_TxInfo.data_length = PC_TX_BUF_LEN;
    PC_TxInfo.seq = 10;
    PC_TxInfo.cmd_id = 1;

    PC_TxInfo.roll = INS.Roll;
    PC_TxInfo.yaw = INS.YawTotalAngle;
    PC_TxInfo.pitch = INS.Pitch;
    PC_TxInfo.bullet_speed = 10;
    PC_TxInfo.heat = 10;
    PC_TxInfo.enemy_color = 1;
    PC_TxInfo.mode = 1;

    PC_UploadBuf[0] = PC_TxInfo.SOF;
    PC_UploadBuf[1] = PC_TxInfo.data_length & 0xff;
    PC_UploadBuf[2] = (PC_TxInfo.data_length >> 8) & 0xff;
    PC_UploadBuf[3] = PC_TxInfo.seq & 0xff;
    PC_TxInfo.CRC8 = Get_CRC8_Check_Sum(&PC_UploadBuf[0],4,0xff);
    PC_UploadBuf[4] = PC_TxInfo.CRC8;

    PC_UploadBuf[5] = PC_TxInfo.cmd_id;
    PC_UploadBuf[6] = (PC_TxInfo.cmd_id >> 8) & 0xff;

    roll_conv.fval = PC_TxInfo.roll;
    PC_UploadBuf[7] = roll_conv.uval & 0xff;
    PC_UploadBuf[8] = (roll_conv.uval >> 8) & 0xff;
    PC_UploadBuf[9] = (roll_conv.uval >> 16) & 0xff;
    PC_UploadBuf[10] = (roll_conv.uval >> 24) & 0xff;

    yaw_conv.fval = PC_TxInfo.yaw;
    PC_UploadBuf[11] = yaw_conv.uval & 0xff;
    PC_UploadBuf[12] = (yaw_conv.uval >> 8) & 0xff;
    PC_UploadBuf[13] = (yaw_conv.uval >> 16) & 0xff;
    PC_UploadBuf[14] = (yaw_conv.uval >> 24) & 0xff;

    pitch_conv.fval = PC_TxInfo.pitch;
    PC_UploadBuf[15] = pitch_conv.uval & 0xff;
    PC_UploadBuf[16] = (pitch_conv.uval >> 8) & 0xff;
    PC_UploadBuf[17] = (pitch_conv.uval >> 16) & 0xff;
    PC_UploadBuf[18] = (pitch_conv.uval >> 24) & 0xff;

    bullet_speed_conv.fval = PC_TxInfo.bullet_speed;
    PC_UploadBuf[19] = bullet_speed_conv.uval & 0xff;
    PC_UploadBuf[20] = (bullet_speed_conv.uval >> 8) & 0xff;
    PC_UploadBuf[21] = (bullet_speed_conv.uval >> 16) & 0xff;
    PC_UploadBuf[22] = (bullet_speed_conv.uval >> 24) & 0xff;

    heat_conv.fval = PC_TxInfo.heat;
    PC_UploadBuf[23] = heat_conv.uval & 0xff;
    PC_UploadBuf[24] = (heat_conv.uval >> 8) & 0xff;
    PC_UploadBuf[25] = (heat_conv.uval >> 16) & 0xff;
    PC_UploadBuf[26] = (heat_conv.uval >> 24) & 0xff;

    PC_UploadBuf[27] = PC_TxInfo.enemy_color;
    PC_UploadBuf[28] = PC_TxInfo.mode;

    PC_TxInfo.crc16 = Get_CRC16_Check_Sum(&PC_UploadBuf[0], PC_TX_LEN - 2, 0xffff);
    PC_UploadBuf[29] = PC_TxInfo.crc16 & 0xff;
    PC_UploadBuf[30] = (PC_TxInfo.crc16 >> 8) & 0xff;

    USB_Transmit_Data(&PC_UploadBuf, PC_TX_LEN);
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