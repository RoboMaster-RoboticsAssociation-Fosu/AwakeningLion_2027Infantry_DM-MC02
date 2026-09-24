#ifndef __GIM_CHA_TASK_H__
#define __GIM_CHA_TASK_H__

#include "main.h"
#include "DM_Motor.h"
#include "DJI_Motor.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "Remote_Control.h"
#include "pid.h"
#include "ins_task.h"

#define GIM_TO_CHA_TXID1            0x51        //云台发送给底盘的canID，该帧发送遥控器左右摇杆
#define GIM_TO_CHA_TXID2            0x61        //该帧发送遥控器拨轮拨杆，键盘，丢失计数和在线计数
#define GIM_TO_CHA_TXID3            0x71        //该帧发送鼠标

#define GIM_CHA_TASK_PERIOD_MS       1         //控制周期

void gimbal_to_chassis_tx1(Remote_Info_Typedef *remote);
void gimbal_to_chassis_tx2(Remote_Info_Typedef *remote);
void gimbal_to_chassis_tx3(Remote_Info_Typedef *remote);
void gim_cha_task(void);

#endif
