#include "remote_task.h"

void remote_task(void)
{
    while (1)
    {
        Remote_Offline_Detect(&remote_ctrl);

        Remote_Gimbal_Cmd(&Gimbal, &remote_ctrl);
        Remote_Shoot_Cmd(&Shoot, &remote_ctrl);

        osDelay(REMOTE_TASK_PERIOD_MS);
    }
}

void Remote_Gimbal_Cmd(Gimbal_Info_Typedef *G, Remote_Info_Typedef *rc)
{
    if (rc->rc_lost || rc->rc.s[GIMBAL_ENABLE_SW] == RC_SW_DOWN)
    {
        G->Gimbal_Ctrl = GIMBAL_DISABLE;
    }
    else
    {
        G->Gimbal_Ctrl = GIMBAL_ENABLE;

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

        G->yaw_target -= yaw_rate;

        G->pitch_target += pitch_rate;
        G->pitch_target = float_constrain(G->pitch_target, PITCH_POS_MIN, PITCH_POS_MAX);
    }
}

void Remote_Shoot_Cmd(Shoot_Info_Typedef *S, Remote_Info_Typedef *rc)
{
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
