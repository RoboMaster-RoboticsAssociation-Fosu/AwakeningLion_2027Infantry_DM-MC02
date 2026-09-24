#include "gimbal_task.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "gim_cha_task.h"
#include "bsp_vofa.h"

void gim_cha_task()
{
    while (1)
    {
        gimbal_to_chassis_tx1(&remote_ctrl);
        gimbal_to_chassis_tx2(&remote_ctrl);
//        gimbal_to_chassis_tx3(&remote_ctrl);

        osDelay(GIM_CHA_TASK_PERIOD_MS);
    }
}

void gimbal_to_chassis_tx1(Remote_Info_Typedef *remote)
{
    uint8_t data[8];

    data[0] = (uint8_t)(remote->rc.ch[0] >> 8);             //右摇杆左右
    data[1] = (uint8_t)(remote->rc.ch[0]);
    data[2] = (uint8_t)(remote->rc.ch[1] >> 8);             //右摇杆上下
    data[3] = (uint8_t)(remote->rc.ch[1]);
    data[4] = (uint8_t)(remote->rc.ch[2] >> 8);             //左摇杆左右
    data[5] = (uint8_t)(remote->rc.ch[2]);
    data[6] = (uint8_t)(remote->rc.ch[3] >> 8);             //左摇杆上下
    data[7] = (uint8_t)(remote->rc.ch[3]);

    canx_send_data(&hfdcan3, GIM_TO_CHA_TXID1, data, 8);
}

void gimbal_to_chassis_tx2(Remote_Info_Typedef *remote)
{
    uint8_t data[8];

    data[0] = (uint8_t)(remote->rc.ch[4] >> 8);             //拨轮
    data[1] = (uint8_t)(remote->rc.ch[4]);
    data[2] = (uint8_t)(remote->rc.s[0]);                   //左拨杆
    data[3] = (uint8_t)(remote->rc.s[1]);                   //右拨杆
    data[4] = (uint8_t)(remote->key.v >> 8);                //键盘
    data[5] = (uint8_t)(remote->key.v);
    data[6] = (uint8_t)(remote->rc_lost);                   //丢失标志
    data[7] = (uint8_t)(remote->online_cnt);                //在线计数

    canx_send_data(&hfdcan3, GIM_TO_CHA_TXID2, data, 8);
}

void gimbal_to_chassis_tx3(Remote_Info_Typedef *remote)
{
    uint8_t data[8];

    data[0] = (uint8_t)(remote->mouse.x >> 8);
    data[1] = (uint8_t)(remote->mouse.x);
    data[2] = (uint8_t)(remote->mouse.y >> 8);
    data[3] = (uint8_t)(remote->mouse.y);
    data[4] = (uint8_t)(remote->mouse.z >> 8);
    data[5] = (uint8_t)(remote->mouse.z);
    data[6] = (uint8_t)(remote->mouse.press_l);
    data[7] = (uint8_t)(remote->mouse.press_r);

    canx_send_data(&hfdcan3, GIM_TO_CHA_TXID3, data, 8);
}


