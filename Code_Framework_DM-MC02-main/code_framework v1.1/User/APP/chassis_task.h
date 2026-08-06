#ifndef __CHASSIS_TASK_H__
#define __CHASSIS_TASK_H__

#include "main.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "math.h"
#include "DJI_Motor.h"
#include "pid.h"
#include "Remote_Control.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "gimbal_task.h"
#include "INS_task.h"

#define CHASSIS_TASK_PERIOD_MS    5     //控制周期 ms

/* 电机索引 弹舱向电池架方向看*/
#define CHASSIS_LF  0       //左前
#define CHASSIS_RF  1       //右前
#define CHASSIS_RB  2       //右后
#define CHASSIS_LB  3       //左后

#define CHASSIS_ENABLE_SW 0     //左拨杆0

/* CAN ID */
#define Chassis_Motor_TxID       0x200
#define Chassis_Motor_LF_RxID    0x201      //左前
#define Chassis_Motor_RF_RxID    0x202      //右前
#define Chassis_Motor_RB_RxID    0x203      //右后
#define Chassis_Motor_LB_RxID    0x204      //左后

/* 机械参数 */
#define CHASSIS_WHEEL_R          0.0732f    //轮子半径 m
#define CHASSIS_WHEEL_BASE       0.40f      //轴距 m（前后轮子距离）
#define CHASSIS_TRACK_WIDTH      0.44f      //轮距 m （左右轮子距离）
#define CHASSIS_L                ((CHASSIS_WHEEL_BASE+CHASSIS_TRACK_WIDTH)*0.5f)    //自传力臂
#define WHEEL_RAD_TO_RPM         (60.0f/(2.0f*3.1415926f*CHASSIS_WHEEL_R))          //线速度转为rpm系数

#define CHASSIS_MAX_V           10.0f           //底盘最大速度
#define CHASSIS_MAX_FOLLOW_W    10000.0f        //最大跟随电流   
#define CHASSIS_DOWN_AUTO_WZ    60.0f           //小陀螺速度    

/* 遥控器 */
#define CHASSIS_X_CH             3          //ch[3]=前后
#define CHASSIS_Y_CH             2          //ch[2]=左右
#define CHASSIS_RC_SENSITIVITY   0.02f      //遥控器灵敏度

#define CHASSIS_PID_MAX_OUT      16384.0f   //输出限幅
#define CHASSIS_PID_MAX_IOUT     3000.0f    //积分限幅

#define CHASSES_SW_DEBOUNCE_CNT   5         //拨杆去抖计数值

/*底盘状态枚举*/
typedef enum
{
    CHASSIS_STOP = 0,               //底盘停止: 所有电机断电, PID 复位
    CHASSIS_FOLLOW,                 //底盘跟随
    CHASSIS_SEPARATE,               //底盘分离
    CHASSIS_GYRO,                   //小陀螺
} Chassis_State_e;

typedef struct
{
    DJI_Motor_Info_Typedef  Motor[4];
    PidTypedef              Speed_PID[4];
	PidTypedef              Follow_PID;
    Chassis_State_e         state;          //底盘状态机
    float                   vx, vy, wz;
	float                   rel_angle;
	float                   setpoint;
	float                   yaw_enc;
    uint8_t                 up_cnt;         //UP去抖计数器
    uint8_t                 mid_cnt;        //MID去抖计数器
    uint8_t                 down_cnt;       //DOWN去抖计数器
    uint8_t                 init_flag;
} Chassis_Info_Typedef;

extern Chassis_Info_Typedef Chassis;

void chassis_task(void);
void Chassis_Init(Chassis_Info_Typedef *C);
void Chassis_RC_Ctrl(Chassis_Info_Typedef *C, Remote_Info_Typedef *rc);
void chassis_follow(Chassis_Info_Typedef *C, float x_in, float y_in);
void chassis_gyro(Chassis_Info_Typedef *C, float x_in, float y_in);
void chassis_stop_handler(Chassis_Info_Typedef *C);
void Chassis_Calc_Output(Chassis_Info_Typedef *C);
void Chassis_Notify_CanTask(Chassis_Info_Typedef *C);
float get_yaw_enc(void);


#endif
