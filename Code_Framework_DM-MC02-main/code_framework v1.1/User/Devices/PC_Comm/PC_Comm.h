/**
 ******************************************************************************
 * @file    PC_Comm.h
 * @version V1.0.0
 * @date    2026.04.11
 * @brief   上位机通信驱动实现声明
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 模板示例 未运用到实际工程里面
 ******************************************************************************
 */

/* Define to prevent recursive inclusion ------------------------------------ */
#ifndef __PC_COMM_H
#define __PC_COMM_H

/* Includes ----------------------------------------------------------------- */
#include "cmsis_os.h"
#include "ins_task.h"
#include "bsp_usb.h"
#include "stdbool.h"

/* Defines ------------------------------------------------------------------ */
#define PC_RxHEAD						0xA0		/* 上位机接收帧头 */
#define PC_RX_DATA_LEN					9u			/* 接收数据长度 */
#define PC_TX_BUF_LEN					22u			/* 发送数据长度(不包含帧头) */
#define PC_TX_LEN					    31u	        /* 发送数据长度(包含帧头) */

/* Enums -------------------------------------------------------------------- */

/* Structs ------------------------------------------------------------------ */
/**
 * @brief 数据类型转换联合体
 */
typedef union {
	float fval;			/* 浮点数值 */
	uint32_t uval;		/* 无符号整数值 */
} PC_turn_Typedef;

/**
 * @brief 上位机帧头结构体
 */
typedef struct {
    uint8_t RxHEAD;		/* 接收帧头 */
} PC_Head_Typedef;

/**
 * @brief 上位机信息结构体
 */
typedef struct {
    uint8_t SOF;				    //帧头
    uint16_t data_length;		    //数据长度
    uint8_t seq;			        //包序数
    uint8_t CRC8;                   //帧头crc校验
    uint16_t cmd_id;                //命令ID

    float yaw;                      //视觉解算出的、需要云台转动到的偏航角
    float pitch;                    //视觉解算出的、需要云台转动到的俯仰角
    uint8_t shoot;                  //发射指令

    uint16_t crc16;                 //帧尾crc校验

    bool pc_lost;				    //上位机丢失标志
	bool pc_active;				    //上位机活动标志
	uint8_t online_cnt;			    //在线计数
} PC_Info_RX_Typedef;

typedef struct {
    uint8_t SOF;				    //帧头
    uint16_t data_length;		    //数据长度
    uint8_t seq;			        //包序数
    uint8_t CRC8;                   //帧头crc校验
    uint16_t cmd_id;                //命令ID

    float roll;                     // 云台滚转角
    float yaw;                      // 云台的偏航角
    float pitch;                    // 云台的俯仰角
    float bullet_speed;             // 当前弹丸的初速度
    float heat;                     // 发射机构当前的热量值
    uint8_t enemy_color;            // 敌方颜色
    uint8_t mode;                   // 系统模式

    uint16_t crc16;                 //帧尾crc校验
} PC_Info_TX_Typedef;

/* Externs ------------------------------------------------------------------ */
//extern uint8_t buff[19];
extern PC_Info_RX_Typedef PC_RxInfo;
extern PC_Info_TX_Typedef PC_TxInfo;
extern uint8_t PC_MultiRx_Buf[PC_RX_DATA_LEN];

/* Functions ---------------------------------------------------------------- */
void PC_Info_Update(uint8_t *buff,PC_Info_RX_Typedef *data);
void PC_Info_Upload(void);
void PC_Offline_Detect(PC_Info_RX_Typedef *PC_Info);

/* -------------------------------------------------------------------------- */
#endif /* __PC_COMM_H */