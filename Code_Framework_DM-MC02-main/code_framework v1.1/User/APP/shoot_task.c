#include "shoot_task.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "bsp_vofa.h"

/* 拨盘: 发射用pid */
fp32 feeder_pos_pid[3]  = {320.0f, 0.0f, 0.0f};
fp32 feeder_spd_pid[3]  = {12.0f, 0.1f, 0.0f};
/* 拨盘: 补弹用pid 纯速度环 */
fp32 feeder_feed_pid[3] = {1.0f,  0.0f,  0.0f};

/* 左右摩擦轮各自独立速度PID */
fp32 fir1_pid[3] = {1.0f, 0.0f, 0.0f};
fp32 fir2_pid[3] = {1.0f, 0.0f, 0.0f};

/*改这个数组就能调转方向 0左1右*/
static const uint8_t fir_reverse[2] = {1, 1};


Shoot_Info_Typedef Shoot = {
    .Motor[SHOOT_FIR1_ID] = {
        .Motor_Type = DJI_M3508,
        .ID_Set.TxIdentifier = Shoot_Motor_FIR_TxID,
        .ID_Set.RxIdentifier = Shoot_Motor_FIR1_RxID,
        .Data.Initlized = false,
    },
    .Motor[SHOOT_FIR2_ID] = {
        .Motor_Type = DJI_M3508,
        .ID_Set.TxIdentifier = Shoot_Motor_FIR_TxID,
        .ID_Set.RxIdentifier = Shoot_Motor_FIR2_RxID,
        .Data.Initlized = false,
    },
    .Motor[SHOOT_FEEDER_ID] = {
        .Motor_Type = DJI_M2006,
        .ID_Set.TxIdentifier = Shoot_Motor_FEEDER_TxID,
        .ID_Set.RxIdentifier = Shoot_Motor_FEEDER_RxID,
        .Data.Initlized = false,
    },
    .FOC_2305_Motor = {
        .ID_Set.Identifier = SHOOT_FIR1_2305_ID,
        .SET_Cueernt = 0,
    },
    .state                  = SHOOT_STOP,
    .target_fir_rpm         = {FIR1_RPM_DEFAULT, FIR2_RPM_DEFAULT},
    .init_flag              = 0,
    .last_sw_state          = RC_SW_DOWN,
    .fire_phase             = 0,
    .up_cnt                 = 0,
    .mid_cnt                = 0,
    .down_cnt               = 0,
    .feeder_angle_start     = 0,
    .feeder_target_angle    = 0,
    .jam_flag               = 0,
    .last_feeder_angle_start= 0,
    .pre_feed_flag          = 0,
    .pre_feed_time_ms       = 0,
    .flag                   = 0,
    .cut                    = 0,
    .last_shoot_fire_time_ms= 0,
};

void shoot_task(void)
{
	Shoot_Init(&Shoot);
    while (1)
    {
        Shoot_RC_Ctrl(&Shoot, &remote_ctrl);    //遥控器,状态切换
        Shoot_State_Machine(&Shoot);            //状态机
        Shoot_Motor_Output(&Shoot);         
        Vofa_Send();
        osDelay(SHOOT_TASK_PERIOD_MS);
    }
}

void Shoot_Init(Shoot_Info_Typedef *S)
{
    PID_init(&S->Speed_PID[0], PID_POSITION, fir1_pid, FIR_PID_MAX_OUT, FIR_PID_MAX_IOUT);
    PID_init(&S->Speed_PID[1], PID_POSITION, fir2_pid, FIR_PID_MAX_OUT, FIR_PID_MAX_IOUT);

    PID_init(&S->Feeder_Pos_PID,  PID_POSITION, feeder_pos_pid,  FEEDER_CASCADE_MAX_SPD, FEEDER_CASCADE_MAX_IOUT);
    PID_init(&S->Feeder_Speed_PID, PID_POSITION, feeder_spd_pid, FEEDER_SPD_MAX_OUT, FEEDER_SPD_MAX_IOUT);

	PID_init(&S->Feeder_PID, PID_POSITION, feeder_feed_pid, FEEDER_SPD_MAX_OUT, FEEDER_SPD_MAX_IOUT);

    S->state = SHOOT_STOP;
    S->init_flag = 1;
}

void Shoot_RC_Ctrl(Shoot_Info_Typedef *S, Remote_Info_Typedef *rc)
{
    Remote_Offline_Detect(rc);
    if (rc->rc_lost)
    { 
        S->state = SHOOT_STOP;
        return;
    }

    uint8_t sw = rc->rc.s[SHOOT_FIRE_SW];

    /*右拨杆打下，发射电流全给零*/
    if (sw == RC_SW_DOWN)
    {
        S->up_cnt = 0;
        S->mid_cnt = 0;
        S->down_cnt++;
        if(S->down_cnt >= SHOOT_SW_DEBOUNCE_CNT)
        {
            S->state = SHOOT_STOP;
            S->last_sw_state = sw; 
            S->down_cnt = SHOOT_SW_DEBOUNCE_CNT;
        }
        
        return;
    }

    if (sw == RC_SW_MID)
    {
        S->up_cnt = 0;
        S->down_cnt = 0;
        S->mid_cnt++;
        if(S->mid_cnt >= SHOOT_SW_DEBOUNCE_CNT)
        {
            S->state = SHOOT_PREPARE;
            S->last_sw_state = sw; 
            S->mid_cnt = SHOOT_SW_DEBOUNCE_CNT;
        }
        return;
    }

    if (sw == RC_SW_UP)
    {
        S->down_cnt = 0;
        S->mid_cnt = 0;
        S->up_cnt++;
        if(S->up_cnt >= SHOOT_SW_DEBOUNCE_CNT)
        {
            if (rc->rc.ch[4] < -400)
            {
                S->state = SHOOT_CONTINUE_FIRE;
                S->last_sw_state = sw; 
                S->up_cnt = SHOOT_SW_DEBOUNCE_CNT;
            }
            else
            {
                S->state = SHOOT_FIRE;
                S->last_sw_state = sw; 
                S->up_cnt = SHOOT_SW_DEBOUNCE_CNT;
            }
        }
        return;
    }
}

void Shoot_State_Machine(Shoot_Info_Typedef *S)
{
    /*各轮目标转速*/
    S->target_fir_rpm[0] = FIR1_RPM_DEFAULT;
    S->target_fir_rpm[1] = FIR2_RPM_DEFAULT;

    switch (S->state)
    {
        /* STOP: 全断电，PID复位 */
        case SHOOT_STOP:
            S->fire_phase = 0;
            for (uint8_t i = 0; i < 3; i++)
            {
                S->Motor[i].Data.SET_Current = 0;
            }
            S->FOC_2305_Motor.SET_Cueernt = 0;
            for (uint8_t i = 0; i < 2; i++)
            {
                S->Speed_PID[i].Iout = S->Speed_PID[i].out = 0.0f;
                S->Speed_PID[i].error[0] = S->Speed_PID[i].error[1] = S->Speed_PID[i].error[2] = 0.0f;
                S->Speed_PID[i].Dbuf[0]  = S->Speed_PID[i].Dbuf[1] = S->Speed_PID[i].Dbuf[2] = 0.0f;
            }
            S->Feeder_Pos_PID.out = S->Feeder_Pos_PID.Iout = 0.0f;
            S->Feeder_Pos_PID.error[0] = S->Feeder_Pos_PID.error[1] = S->Feeder_Pos_PID.error[2] = 0.0f;
            S->Feeder_Pos_PID.Dbuf[0]  = S->Feeder_Pos_PID.Dbuf[1] = S->Feeder_Pos_PID.Dbuf[2] = 0.0f;

            S->Feeder_Speed_PID.Iout = S->Feeder_Speed_PID.out = 0.0f;
            S->Feeder_Speed_PID.error[0] = S->Feeder_Speed_PID.error[1] = S->Feeder_Speed_PID.error[2] = 0.0f;
            S->Feeder_Speed_PID.Dbuf[0]  = S->Feeder_Speed_PID.Dbuf[1] = S->Feeder_Speed_PID.Dbuf[2] = 0.0f;

            S->Feeder_PID.Iout = S->Feeder_PID.out = 0.0f;
            S->Feeder_PID.error[0] = S->Feeder_PID.error[1] = S->Feeder_PID.error[2] = 0.0f;
            S->Feeder_PID.Dbuf[0]  = S->Feeder_PID.Dbuf[1] = S->Feeder_PID.Dbuf[2] = 0.0f;
            
            C615Simple_Stop(C615_SIMPLE_RIGHT);

            break;

        /*PREPARE: 摩擦轮PID + 拨盘补弹+位置保持*/
        case SHOOT_PREPARE:
        {
            S->fire_phase = 0;
            float rpm = S->Motor[SHOOT_FEEDER_ID].Data.Velocity;
            float out = PID_Calc(&S->Feeder_PID, rpm, FEEDER_SUPP_RPM);
            S->Motor[SHOOT_FEEDER_ID].Data.SET_Current = (int16_t)out;

            /* 双摩擦轮PID,Motor映射 */
            for (uint8_t i = 0; i < 2; i++)
            {
                float tgt;
                float rpm = (float)S->FOC_2305_Motor.Status_Message1.RPM;
                if(fir_reverse[i])
                {
                    tgt = S->target_fir_rpm[i];
                }
                else
                {
                    tgt = -S->target_fir_rpm[i];
                }
                float out = PID_Calc(&S->Speed_PID[i], rpm, tgt);
                S->FOC_2305_Motor.SET_Cueernt = (int16_t)out;
            }

            C615Simple_SetPercent(C615_SIMPLE_RIGHT, 30u);

            break;
        }							
				
        case SHOOT_CONTINUE_FIRE:
        {
            S->last_feeder_angle_start = S->feeder_angle_start;
            S->feeder_angle_start = S->Motor[SHOOT_FEEDER_ID].Data.Angle;
            
            if(S->fire_phase == 0)
            {
                S->time_ms = DWT_GetTimeline_us() / 1000;
                S->feeder_target_angle = S->feeder_angle_start + FEEDER_FIRE_ANGLE;
                S->Feeder_Speed_PID.Iout = 0.0f;
                S->Feeder_Pos_PID.Iout = 0.0f;
                S->fire_phase = 1;
            }
            else if(S->jam_flag)
            {
                S->cut++;
                if(S->flag == 0)
                {
                    S->feeder_target_angle = S->feeder_angle_start;
                    S->feeder_target_angle -= FEEDER_JAM_RELEASE_ANGLE;
                    S->flag = 1;
                }
                if(fabs(S->feeder_angle_start - S->feeder_target_angle) < 1.5f || S->cut >= 100)
                {
                    S->jam_flag = 0;
                    S->pre_feed_flag = 0;
                    S->flag = 0;
                    S->cut = 0;
                }
            }
            else if((DWT_GetTimeline_us() / 1000) - S->time_ms > SHOOT_CONTINUE_FIRE_INTERVAL_MS)
            {
                S->time_ms = DWT_GetTimeline_us() / 1000;
                S->feeder_target_angle += FEEDER_FIRE_ANGLE;
                S->fire_phase = 1;
            }
            
            if(fabs(S->feeder_angle_start - S->last_feeder_angle_start) <= 0.2f && S->pre_feed_flag == 0)
            {
                S->pre_feed_time_ms = DWT_GetTimeline_us() / 1000;
                S->pre_feed_flag = 1;
            }
            else if(fabs(S->feeder_angle_start - S->last_feeder_angle_start) > 0.2f)
            {
                S->pre_feed_flag = 0;
            }
            else if(S->pre_feed_flag)
            {
                if(DWT_GetTimeline_us() / 1000 - S->pre_feed_time_ms > 350.0f)
                {
                    S->jam_flag = 1;
                }
            }

            

            /*拨盘pid计算*/
            float target_speed = PID_Calc(&S->Feeder_Pos_PID, S->feeder_angle_start, S->feeder_target_angle);
            float rpm = (float)S->Motor[SHOOT_FEEDER_ID].Data.Velocity;
            float out = PID_Calc(&S->Feeder_Speed_PID, rpm, target_speed);
            S->Motor[SHOOT_FEEDER_ID].Data.SET_Current = (int16_t)out;

            /* 双摩擦轮PID,Motor映射 */
            for (uint8_t i = 0; i < 2; i++)
            {
                float tgt;
                float rpm = (float)S->Motor[i].Data.Velocity;
                if(fir_reverse[i])
                {
                    tgt = S->target_fir_rpm[i];
                }
                else
                {
                    tgt = -S->target_fir_rpm[i];
                }
                float out = PID_Calc(&S->Speed_PID[i], rpm, tgt);
                S->Motor[i].Data.SET_Current = (int32_t)out;
            }

            C615Simple_SetPercent(C615_SIMPLE_RIGHT, 30u);

            break;
        }

        case SHOOT_FIRE:
        {
            S->last_feeder_angle_start = S->feeder_angle_start;
            S->feeder_angle_start = S->Motor[SHOOT_FEEDER_ID].Data.Angle;
            
            if(S->fire_phase == 0)
            {
                S->feeder_target_angle = S->feeder_angle_start + FEEDER_FIRE_ANGLE;
                S->Feeder_Speed_PID.Iout = 0.0f;
                S->Feeder_Pos_PID.Iout = 0.0f;
                S->fire_phase = 1;
            }
            
            /*拨盘pid计算*/
            float target_speed = PID_Calc(&S->Feeder_Pos_PID, S->feeder_angle_start, S->feeder_target_angle);
            float rpm = (float)S->Motor[SHOOT_FEEDER_ID].Data.Velocity;
            float out = PID_Calc(&S->Feeder_Speed_PID, rpm, target_speed);
            S->Motor[SHOOT_FEEDER_ID].Data.SET_Current = (int16_t)out;

            /* 双摩擦轮PID,Motor映射 */
            for (uint8_t i = 0; i < 2; i++)
            {
                float tgt;
                float rpm = (float)S->Motor[i].Data.Velocity;
                if(fir_reverse[i])
                {
                    tgt = S->target_fir_rpm[i];
                }
                else
                {
                    tgt = -S->target_fir_rpm[i];
                }
                float out = PID_Calc(&S->Speed_PID[i], rpm, tgt);
                S->Motor[i].Data.SET_Current = (int16_t)out;
            }

            C615Simple_SetPercent(C615_SIMPLE_RIGHT, 30u);

            break;
        }

        default:
            S->state = SHOOT_STOP;
            break;
    }
}

void Shoot_Motor_Output(Shoot_Info_Typedef *S)
{
    if (S->init_flag == 0)
    {
        return;
    }

    /*帧1 控制拨盘 FDCAN2 0x200*/
    uint8_t data_feeder[8] = {0, 0,
                            (uint8_t)(S->Motor[SHOOT_FEEDER_ID].Data.SET_Current >> 8), 
                            (uint8_t)(S->Motor[SHOOT_FEEDER_ID].Data.SET_Current & 0xFF), 
                            0, 0, 0, 0,};                           
    canx_send_data(&hfdcan2, Shoot_Motor_FEEDER_TxID, data_feeder, 8);

    /* 帧2 控制摩擦轮 FDCAN1 0x200*/
    uint8_t data[8];
    data[0] = (uint8_t)(S->Motor[SHOOT_FIR1_ID].Data.SET_Current >> 8);
    data[1] = (uint8_t)(S->Motor[SHOOT_FIR1_ID].Data.SET_Current & 0xFF);
    data[2] = (uint8_t)(S->Motor[SHOOT_FIR2_ID].Data.SET_Current >> 8);
    data[3] = (uint8_t)(S->Motor[SHOOT_FIR2_ID].Data.SET_Current & 0xFF);
    data[4] = 0;data[5] = 0;data[6] = 0; data[7] = 0; 
//    canx_send_data(&hfdcan1, Shoot_Motor_FIR_TxID, data, 8);

	FOC_2305_Motor_Ctrl(&Shoot.FOC_2305_Motor, &hfdcan1, 4, CAN_PACKET_SET_CURRENT);
}
