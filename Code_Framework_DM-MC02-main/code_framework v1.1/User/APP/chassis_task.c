//#include "chassis_task.h"
//#include "gimbal_task.h"
//#include "bsp_vofa.h"


//Chassis_Info_Typedef Chassis = {
//    .Motor[CHASSIS_LF] = {
//        .Motor_Type = DJI_M3508,
//        .ID_Set.TxIdentifier = Chassis_Motor_TxID,
//        .ID_Set.RxIdentifier = Chassis_Motor_LF_RxID
//    },
//    .Motor[CHASSIS_RF] = {
//        .Motor_Type = DJI_M3508,
//        .ID_Set.TxIdentifier = Chassis_Motor_TxID,
//        .ID_Set.RxIdentifier = Chassis_Motor_RF_RxID
//    },
//    .Motor[CHASSIS_RB] = {
//        .Motor_Type = DJI_M3508,
//        .ID_Set.TxIdentifier = Chassis_Motor_TxID,
//        .ID_Set.RxIdentifier = Chassis_Motor_RB_RxID
//    },
//    .Motor[CHASSIS_LB] = {
//        .Motor_Type = DJI_M3508,
//        .ID_Set.TxIdentifier = Chassis_Motor_TxID,
//        .ID_Set.RxIdentifier = Chassis_Motor_LB_RxID
//    },
//    .state = CHASSIS_STOP,
//    .vx = 0,
//    .vy = 0,
//    .wz = 0,
//	.rel_angle = 0,
//	.setpoint = 0,
//	.yaw_enc = 0,
//    .init_flag = 0,
//};
//fp32 pid_lf[3] = {1.0f, 0.0f, 0.0f};
//fp32 pid_lr[3] = {1.0f, 0.0f, 0.0f};
//fp32 pid_rr[3] = {1.0f, 0.0f, 0.0f};
//fp32 pid_rf[3] = {1.0f, 0.0f, 0.0f};

//fp32 fp_follow[3] = {1.0f, 0.0f, 0.0f};



//void chassis_task(void)
//{
//		Chassis_Init(&Chassis);
//    
//		while (1)
//    {      
//        Chassis_RC_Ctrl(&Chassis,&remote_ctrl);
//        Chassis_Calc_Output(&Chassis);
//        Chassis_Notify_CanTask(&Chassis);
//		Vofa_Send();
//		osDelay(CHASSIS_TASK_PERIOD_MS);
//    }
//}
///*pid初始化*/
//void Chassis_Init(Chassis_Info_Typedef *C)
//{
//    PID_init(&C->Speed_PID[CHASSIS_LF], PID_POSITION, pid_lf, CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_IOUT);
//    PID_init(&C->Speed_PID[CHASSIS_RF], PID_POSITION, pid_lr, CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_IOUT);
//    PID_init(&C->Speed_PID[CHASSIS_RB], PID_POSITION, pid_rr, CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_IOUT);
//    PID_init(&C->Speed_PID[CHASSIS_LB], PID_POSITION, pid_rf, CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_IOUT);

//    PID_init(&C->Follow_PID, PID_POSITION, fp_follow, CHASSIS_MAX_FOLLOW_W, 5.0f);

//    C->state = CHASSIS_STOP;
//    C->init_flag = 1;
//}

///*遥控控制*/
//void Chassis_RC_Ctrl(Chassis_Info_Typedef *C, Remote_Info_Typedef *rc)
//{
//	Remote_Offline_Detect(rc);
//	if (rc->rc_lost) 
//	{
//        C->state = CHASSIS_STOP;
//		return;
//	}

//    uint8_t sw = remote_ctrl.rc.s[CHASSIS_ENABLE_SW];

//    if(sw == RC_SW_DOWN)
//    {
//        C->up_cnt = 0;
//        C->mid_cnt = 0;
//        C->down_cnt++;
//        if(C->down_cnt >= CHASSES_SW_DEBOUNCE_CNT)
//        {
//            C->state = CHASSIS_STOP;
//            C->down_cnt = CHASSES_SW_DEBOUNCE_CNT;
//        }
//        return;
//    }

//    if(sw == RC_SW_MID)
//    {
//        C->up_cnt = 0;
//        C->down_cnt = 0;
//        C->mid_cnt++;
//        if(C->mid_cnt >= CHASSES_SW_DEBOUNCE_CNT)
//        {
//            C->state = CHASSIS_FOLLOW;
//            C->mid_cnt = CHASSES_SW_DEBOUNCE_CNT;
//        }
//        return;
//    }

//    if(sw == RC_SW_UP)
//    {
//        C->mid_cnt = 0;
//        C->down_cnt = 0;
//        C->up_cnt++;
//        if(C->up_cnt >= CHASSES_SW_DEBOUNCE_CNT)
//        {
//            C->state = CHASSIS_GYRO;
//            C->up_cnt = CHASSES_SW_DEBOUNCE_CNT;
//        }
//        return;
//    }





//    static uint8_t last_sw = 0;
//    static uint8_t homing  = 0;

//    float x_in = (float)remote_ctrl.rc.ch[CHASSIS_X_CH] * CHASSIS_RC_SENSITIVITY;
//    float y_in = (float)remote_ctrl.rc.ch[CHASSIS_Y_CH] * CHASSIS_RC_SENSITIVITY;

//    if (fabsf(x_in) < 0.02f) x_in = 0;
//    if (fabsf(y_in) < 0.02f) y_in = 0;

//    VAL_LIMIT(x_in, -CHASSIS_MAX_V, CHASSIS_MAX_V);
//    VAL_LIMIT(y_in, -CHASSIS_MAX_V, CHASSIS_MAX_V);

//    uint8_t sw = remote_ctrl.rc.s[CHASSIS_ENABLE_SW];

//    /* 非UP->UP 上升沿触发归位 */
//    if (sw == RC_SW_UP && last_sw != RC_SW_UP)
//    {
//        homing = 1;
//        C->Follow_PID.out = 0;
//        C->Follow_PID.Iout = 0;
//        C->Follow_PID.error[0] = C->Follow_PID.error[1] = C->Follow_PID.error[2] = 0;
//    }
//    last_sw = sw;

//    if (sw == RC_SW_UP)
//    {
//        if (homing)
//        {
//            /* 归位: 底盘只转不平移, PID追编码器归零 */
//            float yaw_enc = get_yaw_enc();
//            float rel = yaw_enc;
//            if (fabsf(rel) > PI * 0.5f)
//                rel > 0 ? (rel -= PI) : (rel += PI);

//            C->wz = PID_Calc(&C->Follow_PID, rel, 0.0f);
//            C->vx = 0;
//            C->vy = 0;

//            if (fabsf(yaw_enc) < 0.05f && fabsf(C->wz) < 2.0f)
//            {
//                homing = 0;
//                C->Follow_PID.out = 0;
//                C->Follow_PID.Iout = 0;
//            }
//        }
//        else
//        {
//            chassis_follow(C, x_in, y_in);
//        }
//    }
//    else if (sw == RC_SW_DOWN)
//    {
//        homing = 0;
//        chassis_gyro(C, x_in, y_in);
//    }
//    else
//    {
//        homing = 0;
//        chassis_stop_handler(C);
//    }
//}

//float get_yaw_enc(void)/* 获取云台相对底盘的角度并归一化到 ±π */
//{
//    float enc = Gimbal.Motor[YAW].Data.pos - Gimbal.yaw_center_offset;
//    while (enc >  PI)  enc -= 2.0f * PI;
//    while (enc < -PI)  enc += 2.0f * PI;
//    return enc;
//}

///*底盘跟随云台模式*/
//void chassis_follow(Chassis_Info_Typedef *C, float x_in, float y_in)
//{
//		C->yaw_enc = get_yaw_enc();
//    /*  归一到 ±90° 最短路径 */
//    C->rel_angle = C->yaw_enc;
//    if (fabsf(C->rel_angle) > PI * 0.5f)
//    {
//        C->rel_angle > 0 ? (C->rel_angle -= PI) : (C->rel_angle += PI);
//    }

//    /* 设定值: 操作时和静止时都置0, 编码器驱动底盘回到中位 */
//    C->setpoint = 0.0f;

//    /* 底盘旋转PID: 反馈=编码器, 设定值=0 */
//    C->wz = PID_Calc(&C->Follow_PID, C->rel_angle, C->setpoint);

//    /* 平移方向跟随: RC输入在云台坐标系 → 底盘坐标系 */
//    C->vx = x_in * cosf(C->yaw_enc) + y_in * sinf(C->yaw_enc);
//    C->vy = -x_in * sinf(C->yaw_enc) + y_in * cosf(C->yaw_enc);
//}


///* 小陀螺模式云台朝向为前进方向 */
//void chassis_gyro(Chassis_Info_Typedef *C, float x_in, float y_in)
//{
//		C->yaw_enc = get_yaw_enc();

//    C->vx = x_in * cosf(C->yaw_enc) + y_in * sinf(C->yaw_enc);
//    C->vy = -x_in * sinf(C->yaw_enc) + y_in * cosf(C->yaw_enc);
//    C->wz = CHASSIS_DOWN_AUTO_WZ;
//}
///*停止模式*/
//void chassis_stop_handler(Chassis_Info_Typedef *C)
//{
//    C->vx = 0;
//    C->vy = 0;
//    C->wz = 0;
//}
///*麦轮解算，电流解算*/
//void Chassis_Calc_Output(Chassis_Info_Typedef *C)
//{
//    if (!C->init_flag) return;

//    uint8_t sw = remote_ctrl.rc.s[CHASSIS_ENABLE_SW];

//    if (sw == 0 || (sw != RC_SW_UP && sw != RC_SW_DOWN))
//    {
//        for (uint8_t i = 0; i < 4; i++)
//        {
//            C->Motor[i].Data.SET_Current = 0;
//            C->Speed_PID[i].Iout = 0;
//            C->Speed_PID[i].out  = 0;
//        }
//        return;
//    }

//    float rpm[4] = {
//        (-C->vx + C->vy + C->wz * CHASSIS_L) * WHEEL_RAD_TO_RPM,  /*LF*/
//        (-C->vx - C->vy + C->wz * CHASSIS_L) * WHEEL_RAD_TO_RPM,  /*LR*/
//        ( C->vx - C->vy + C->wz * CHASSIS_L) * WHEEL_RAD_TO_RPM,  /*RR*/
//        ( C->vx + C->vy + C->wz * CHASSIS_L) * WHEEL_RAD_TO_RPM,  /*RF*/
//    };

//    for (uint8_t i = 0; i < 4; i++)
//    {
//        float act = (float)C->Motor[i].Data.Velocity;
//        C->Motor[i].Data.SET_Current = (int16_t)PID_Calc(&C->Speed_PID[i], act, rpm[i]);
//    }
//}
///*通知can发送*/
//void Chassis_Notify_CanTask(Chassis_Info_Typedef *C)
//{
//    if (!C->init_flag) return;
//    for (uint8_t i = 0; i < 4; i++)
//    {
//        comm_motor_cur.chassis_current[i] = C->Motor[i].Data.SET_Current;
//    }
//    xTaskNotify(COMM_TASKHandle, CAN_SIGNAL_CHASSIS, eSetBits);
//}
