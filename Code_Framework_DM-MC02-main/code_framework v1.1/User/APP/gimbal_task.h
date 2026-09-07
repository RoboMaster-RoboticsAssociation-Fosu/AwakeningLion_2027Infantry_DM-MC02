/**
 ******************************************************************************
 * @file    gimbal_task.h
 * @brief   云台双环PID — MIT只发转矩, MCU跑位置+速度双环
 *          反馈=电机Data.pos, 机械限位
 ******************************************************************************
 */
#ifndef __GIMBAL_TASK_H__
#define __GIMBAL_TASK_H__

#include "main.h"
#include "DM_Motor.h"
#include "DJI_Motor.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "Remote_Control.h"
#include "pid.h"
#include "ins_task.h"


#define YAW    0
#define PITCH  1

/*CAN 标识符*/
#define Gimbal_J4310_Motor_Pitch_TXID  0x02
#define Gimbal_6020_Motor_Yaw_TXID    0x1FE
#define Gimbal_J4310_Motor_Pitch_RXID  0x22
#define Gimbal_6020_Motor_Yaw_RXID    0x206

/*遥控器通道映射*/
#define GIMBAL_YAW_CH           0       //右摇杆左右
#define GIMBAL_PITCH_CH         1       //右摇杆上下
#define GIMBAL_ENABLE_SW        0       //左拨杆

/*遥控器灵敏度*/
#define GIMBAL_YAW_SENSITIVITY   0.000025f //yaw灵敏度
//#define GIMBAL_YAW_SENSITIVITY   0.0003f //yaw编码器控灵敏度
#define GIMBAL_PITCH_SENSITIVITY 0.000007f //pit灵敏度
#define GIMBAL_RC_DEADZONE       10     //摇杆死区，Remote_Control中也有死区，后续测试是否需要

/*PITCH 机械限位*/
#define PITCH_POS_MAX            0.65f //pit最高机械角
#define PITCH_POS_MIN            -0.44f //pit最低机械角

/*任务周期*/
#define GIMBAL_TASK_PERIOD_MS    2     //freertos任务阻塞时间

/*使用数组初始化PID，以下宏定义中KP,KI,KD项暂未使用*/
/*PID 参数: YAW 位置环*/
#define YAW_POS_KP               1.0f
#define YAW_POS_KI               0.0f
#define YAW_POS_KD               0.0f
#define YAW_POS_MAX_OUT          300.0f       //最大输出=转速 rpm
#define YAW_POS_MAX_IOUT         10.0f

/*PID 参数: YAW 速度环*/
#define YAW_SPD_KP               1.0f
#define YAW_SPD_KI               0.0f
#define YAW_SPD_KD               0.0f
#define YAW_SPD_MAX_OUT          16384.0f   //最大输出=电流 A
#define YAW_SPD_MAX_IOUT         2000.0f

/*PID 参数: PITCH 位置环*/
#define PITCH_POS_KP             1.0f
#define PITCH_POS_KI             0.0f
#define PITCH_POS_KD             0.0f
#define PITCH_POS_MAX_OUT        3.0f       //最大输出=角速率 rad/s
#define PITCH_POS_MAX_IOUT       0.8f

/*PID 参数: PITCH 速度环*/
#define PITCH_SPD_KP             1.0f
#define PITCH_SPD_KI             0.0f
#define PITCH_SPD_KD             0.0f
#define PITCH_SPD_MAX_OUT        3.0f       //最大输出=转矩 Nm
#define PITCH_SPD_MAX_IOUT       0.5f

/*云台信息结构体*/
typedef struct
{
    DM_Motor_Info_Typedef DM_Motor;         //yaw电机信息
    DJI_Motor_Info_Typedef DJI_Motor;       //pitch电机信息
    PidTypedef            Yaw_Pos_PID;      //yaw位置环PID
    PidTypedef            Yaw_Spd_PID;      //yaw速度环PID
    PidTypedef            Pitch_Pos_PID;    //pit位置环PID
    PidTypedef            Pitch_Spd_PID;    //pit速度环PID
    float yaw_target;                       //yaw目标值
    float pitch_target;                     //pit目标值
    float yaw_torq;                         //yaw发送电流
    float pitch_torq;                       //pit发送力矩
    uint8_t init_flag;                      //初始化完成标志位
} Gimbal_Info_Typedef;

extern Gimbal_Info_Typedef Gimbal;

void gimbal_task(void);
void Gimbal_Init(Gimbal_Info_Typedef *Gimbal);
void Gimbal_RC_Ctrl(Gimbal_Info_Typedef *Gimbal, Remote_Info_Typedef *rc);
void Gimbal_Motor_Output(Gimbal_Info_Typedef *G, Remote_Info_Typedef *rc);
float Gravity_compensation(float angle,float w);

#endif
