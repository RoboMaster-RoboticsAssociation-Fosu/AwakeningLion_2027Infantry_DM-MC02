/**
 ******************************************************************************
 * @file    gimbal_task.c
 * @brief   云台双环PID — MIT只发转矩, MCU端位置+速度双环
 *          YAW: INS.YawTotalAngle反馈 → 无限连续不跳变
 *          PITCH: 电机Data.pos反馈 → 机械限位
 ******************************************************************************
 */
#include "gimbal_task.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "bsp_vofa.h"

/*云台信息结构体初始化*/
Gimbal_Info_Typedef Gimbal = {
    .yaw_target   = 0.0f,
    .pitch_target = 0.0f,
    .init_flag    = 0,

    .DJI_Motor= {
        .ID_Set.TxIdentifier = Gimbal_6020_Motor_Yaw_TXID,
        .ID_Set.RxIdentifier = Gimbal_6020_Motor_Yaw_RXID,
        .Motor_Type          = DJI_GM6020,
         
    },
    .DM_Motor= {
        .ID_Set.TxIdentifier = Gimbal_J4310_Motor_Pitch_TXID,
        .ID_Set.RxIdentifier = Gimbal_J4310_Motor_Pitch_RXID,
        .Motor_Type          = DM_J4310,
        .Mode                = Mit_mode,
        .Data.id             = Gimbal_J4310_Motor_Pitch_TXID,
    },
};

/*云台任务入口*/
void gimbal_task(void)
{
    Gimbal_Init(&Gimbal);
    uint8_t pitch_test_done = 0;
    while (1)
    {
        Gimbal_RC_Ctrl(&Gimbal, &remote_ctrl);
        Gimbal_Motor_Output(&Gimbal, &remote_ctrl);

//				//拟合重力补偿用
//		if (!pitch_test_done && remote_ctrl.rc.s[GIMBAL_ENABLE_SW] == RC_SW_UP)
//		{	
//			
//            Gimbal.pitch_torq = PID_Calc(&Gimbal.Pitch_Spd_PID,
//                            Gimbal.DM_Motor.Data.vel,-2);
//            Gimbal.pitch_torq += Gravity_compensation(INS.Pitch,Gimbal.DM_Motor.Data.vel);
//		    DM_Motor_Ctrl(&hfdcan1 , &Gimbal.DM_Motor,
//                        0.0f, 0.0f, 0.0f, 0.0f, Gimbal.pitch_torq, 1);

//			if (INS.Pitch != PITCH_POS_MIN)
//			{
//				Vofa_Send();
//			}
//		}
//		else if (remote_ctrl.rc.s[GIMBAL_ENABLE_SW] != RC_SW_UP)
//		{
//			DM_Motor_Ctrl(&hfdcan1, &Gimbal.DM_Motor,
//                        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1);  
//		}
////拟合重力补偿用

  		Vofa_Send();
        osDelay(GIMBAL_TASK_PERIOD_MS);
    }
}

/*云台初始化*/
void Gimbal_Init(Gimbal_Info_Typedef *G)
{
    for(int i = 0; i < 5; i++)
    {
        DM_Enable_Motor(&hfdcan1, G->DM_Motor.Data.id, Mit_mode, 10u);
    }
    
	osDelay(100);

    /*初始化 4 个 PID: 位置环 + 速度环*/
    fp32 yaw_pos[3] = {25.0f, 0.01f, 0.0f};
    fp32 yaw_spd[3] = {6000.0f, 0.0f, 0.0f};

    /*yaw编码器控pid*/
//    fp32 yaw_pos[3] = {90.0f, 0.0f, 0.0f};
//    fp32 yaw_spd[3] = {30.0f, 0.0f, 0.0f};

    fp32 pit_pos[3] = {25.0f, 0.0f, 0.0f};
    fp32 pit_spd[3] = {0.8f, 0.0f, 0.0f};

    PID_init(&G->Yaw_Pos_PID,   PID_POSITION, yaw_pos, YAW_POS_MAX_OUT,   YAW_POS_MAX_IOUT);
    PID_init(&G->Yaw_Spd_PID,   PID_POSITION, yaw_spd, YAW_SPD_MAX_OUT,   YAW_SPD_MAX_IOUT);
    PID_init(&G->Pitch_Pos_PID, PID_POSITION, pit_pos, PITCH_POS_MAX_OUT, PITCH_POS_MAX_IOUT);
    PID_init(&G->Pitch_Spd_PID, PID_POSITION, pit_spd, PITCH_SPD_MAX_OUT, PITCH_SPD_MAX_IOUT);

    G->yaw_torq   = 0.0f;
    G->pitch_torq = 0.0f;
    G->pitch_target = 30895.0;
	G->yaw_target = INS.YawTotalAngle;

    G->init_flag = 1;
}

/*遥控器摇杆值映射到云台yaw，pit目标值*/
void Gimbal_RC_Ctrl(Gimbal_Info_Typedef *G, Remote_Info_Typedef *rc)
{
    /*遥控器丢失或遥控器左拨杆未在打上，不映射遥控器值*/
    Remote_Offline_Detect(rc);

    if (rc->rc_lost)
    {
       return; 
    }
    if (rc->rc.s[GIMBAL_ENABLE_SW] != RC_SW_UP)
    {
        return;
    }


    float yaw_in   = (float)rc->rc.ch[GIMBAL_YAW_CH];
    float pitch_in = (float)rc->rc.ch[GIMBAL_PITCH_CH];
    if(fabsf(yaw_in) < GIMBAL_RC_DEADZONE)
    {
        yaw_in = 0.0f;
    }
    if(fabsf(pitch_in) < GIMBAL_RC_DEADZONE)
    {
        pitch_in = 0.0f;
    }

    float yaw_rate   = yaw_in   * GIMBAL_YAW_SENSITIVITY;
    float pitch_rate = pitch_in * GIMBAL_PITCH_SENSITIVITY;

    /* YAW: 目标连续累加, 反馈用 INS.YawTotalAngle, 永不跳变 */
    G->yaw_target -= yaw_rate;

    G->pitch_target += pitch_rate;
    G->pitch_target = float_constrain(G->pitch_target, PITCH_POS_MIN, PITCH_POS_MAX);
}

/*双环PID → pit使用MIT转矩输出，yaw使用电流输出*/
void Gimbal_Motor_Output(Gimbal_Info_Typedef *G, Remote_Info_Typedef *rc)
{
    if(G->init_flag == 0)
    {
        return;
    }

    /*遥控器丢失或遥控器左拨杆未在打上，转矩归零*/
    if (remote_ctrl.rc.s[GIMBAL_ENABLE_SW] != RC_SW_UP || rc->rc_lost)
    {
		G->yaw_torq   = 0.0f;
        G->pitch_torq = 0.0f;
        G->pitch_target = 0.0f;
		G->yaw_target = INS.YawTotalAngle;
        /*编码器控yaw解除注释，并把上一行注释*/
//        G->yaw_target = G->DJI_Motor.Data.Angle;
    }
    else
    {
        /*yaw外环*/
        float yaw_spd_cmd = PID_Calc(&G->Yaw_Pos_PID,
                                      INS.YawTotalAngle,
                                      G->yaw_target);

        /*内环*/
        G->yaw_torq = PID_Calc(&G->Yaw_Spd_PID,
                            INS.Gyro[2], yaw_spd_cmd);

        /*yaw编码器控pid计算*/
//        /*yaw外环*/
//        float yaw_spd_cmd = PID_Calc(&G->Yaw_Pos_PID,
//                                      G->DJI_Motor.Data.Angle,
//                                      G->yaw_target);

//        /*内环*/
//        G->yaw_torq = PID_Calc(&G->Yaw_Spd_PID,
//                            G->DJI_Motor.Data.Velocity, yaw_spd_cmd);



        /*pit外环*/
        float pit_spd_cmd = PID_Calc(&G->Pitch_Pos_PID,
                                     INS.Pitch,
                                     G->pitch_target);

        /*内环*/
        G->pitch_torq = PID_Calc(&G->Pitch_Spd_PID,
                              G->DM_Motor.Data.vel, pit_spd_cmd);

    }

    /*电流控制,编码器控注意不需要取反*/
    G->DJI_Motor.Data.SET_Current = -G->yaw_torq;
    uint8_t data[8] = {0, 0, 
                    (uint8_t)(G->DJI_Motor.Data.SET_Current >> 8), 
                    (uint8_t)(G->DJI_Motor.Data.SET_Current), 
                    0, 0, 0, 0};
    canx_send_data(&hfdcan2, Gimbal_6020_Motor_Yaw_TXID, data, 8);
    /*MIT模式: 只发转矩*/
    DM_Motor_Ctrl(&hfdcan1, &G->DM_Motor, 0.0f, 0.0f, 0.0f, 0.0f, G->pitch_torq, 0);
//    G->pitch_torq = Gravity_compensation(INS.Pitch,Gimbal.DM_Motor.Data.vel);
//    DM_Motor_Ctrl(&hfdcan1, &G->DM_Motor, 0.0f, 0.0f, 0.0f, 0.0f, G->pitch_torq, 0);
    
}

float Gravity_compensation(float angle,float w)
{
	float iq;
	float angle_5 = angle*angle*angle*angle*angle;
	float angle_4 = angle*angle*angle*angle;
	float angle_3 = angle*angle*angle;
	float angle_2 = angle*angle;
	float width = 0.6f;
	
	double iq_up = +28.2734f *angle_5
					+23.8201f * angle_4
					-4.5650f*angle_3
					-2.1745f*angle_2
					+0.0859f*angle
				  +0.7896;

	double iq_down = 64.9090f *angle_5
					 -43.4392f *angle_4
					 -18.7926f*angle_3
					 +4.2658f*angle_2
					 +1.1366f*angle
				   +0.0445;

	float b = (iq_up + iq_down)/2;
	float k = (iq_up - b)/width;
	if(w >=0 )
	{
		if(w <= width)
			iq = b + k*w;
		else
			iq = iq_up;
	}
	else if(w < 0)
	{
		if(w >= -width)
			iq = b + k*w;
		else
			iq = iq_down;
	}
	return iq;
}
