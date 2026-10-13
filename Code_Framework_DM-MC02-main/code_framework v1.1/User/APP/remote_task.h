#ifndef __REMOTE_TASK_H__
#define __REMOTE_TASK_H__

#include "main.h"
#include "cmsis_os.h"
#include "gimbal_task.h"
#include "shoot_task.h"
#include "gim_cha_task.h"
#include "Remote_Control.h"
#include "ins_task.h"
#include "user_lib.h"

/*遥控器通道映射*/
#define GIMBAL_YAW_CH           2       //左摇杆左右
#define GIMBAL_PITCH_CH         1       //右摇杆上下
#define GIMBAL_ENABLE_SW        0       //左拨杆

/*遥控器灵敏度*/
#define GIMBAL_YAW_SENSITIVITY   0.000025f //yaw灵敏度
//#define GIMBAL_YAW_SENSITIVITY   0.0003f //yaw编码器控灵敏度
#define GIMBAL_PITCH_SENSITIVITY 0.000010f //pit灵敏度
#define GIMBAL_RC_DEADZONE       10     //摇杆死区，Remote_Control中也有死区，后续测试是否需要

/*遥控器通道映射*/
#define SHOOT_FIRE_SW           1           //s[1] = 右开关: UP=1, MID=3, DOWN=2

#define SHOOT_SW_DEBOUNCE_CNT   5           //拨杆去抖计数值

#define REMOTE_TASK_PERIOD_MS       1       //控制周期

void remote_task(void);          //任务主循环
void Remote_Gimbal_Cmd(Gimbal_Info_Typedef *G, Remote_Info_Typedef *rc);    //云台命令层状态机
void Remote_Shoot_Cmd(Shoot_Info_Typedef *S, Remote_Info_Typedef *rc);     //发射命令层状态机

#endif