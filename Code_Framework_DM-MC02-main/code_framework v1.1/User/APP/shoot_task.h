#ifndef __SHOOT_TASK_H__
#define __SHOOT_TASK_H__

#include "main.h"
#include "DJI_Motor.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "pid.h"
#include "Remote_Control.h"
#include "c615_simple.h"
#include "FOC_2305.h"

#define SHOOT_CONTINUE_FIRE_INTERVAL_MS     40      //发弹间隔时间(ms), 连发时两发间最小间隔
#define SHOOT_FIRE_INTERVAL_MS              1000    //发弹间隔时间(ms), 单发时两发间最小间隔

/*电机索引*/
#define SHOOT_FIR1_ID           0        //左摩擦轮
#define SHOOT_FIR2_ID           1        //右摩擦轮
#define SHOOT_FEEDER_ID         2        //拨盘电机
#define SHOOT_FIR1_2305_ID      1        //摩擦轮电机

/*CAN 标识符*/
#define Shoot_Motor_FIR_TxID        0x200   //摩擦轮can发送id(can1)
#define Shoot_Motor_FEEDER_TxID     0x1FF   //拨盘can发送id(can2)
#define Shoot_Motor_FIR1_RxID       0x201   //左摩擦轮反馈id(can1)
#define Shoot_Motor_FIR2_RxID       0x202   //右摩擦轮反馈id(can1)
#define Shoot_Motor_FEEDER_RxID     0x206   //拨盘电机反馈id(can2)

/*摩擦轮转速*/
#define FIR1_RPM_DEFAULT         20000        //左摩擦轮目标转速(RPM)
#define FIR2_RPM_DEFAULT         20000        //右摩擦轮目标转速(RPM)

/*拨盘参数*/
#define FEEDER_FIRE_ANGLE           45.0f          //单发转动角度(°)
#define FEEDER_JAM_RELEASE_ANGLE    15.0f          //卡弹回转角度(°)
#define FEEDER_FIRE_TIMEOUT_MS      500            //超时保护 (ms), 防止堵转

/*使用数组初始化PID，以下宏定义中KP,KI,KD项暂未使用*/
/*PID 参数: 摩擦轮速度环*/
#define FIR_SPEED_KP            8.0f      
#define FIR_SPEED_KI            0.3f      
#define FIR_SPEED_KD            0.5f       
#define FIR_PID_MAX_OUT         2000.0f         //输出上限
#define FIR_PID_MAX_IOUT        2000.0f         //积分上限

/*使用数组初始化PID，以下宏定义中KP,KI,KD项暂未使用*/
/*PID 参数: 拨盘位置环*/
#define FEEDER_POS_KP           20.0f
#define FEEDER_POS_KI           0.01f
#define FEEDER_POS_KD           0.0f
#define FEEDER_CASCADE_MAX_SPD  9000.0f     //位置环最大输出转速(RPM)
#define FEEDER_CASCADE_MAX_IOUT 2000.0f     //积分上限 

/*使用数组初始化PID，以下宏定义中KP,KI,KD项暂未使用*/
/*PID 参数: 拨盘速度环*/
#define FEEDER_SPD_KP            7.0f
#define FEEDER_SPD_KI            0.15f
#define FEEDER_SPD_KD            0.5f
#define FEEDER_SPD_MAX_OUT       9000.0f   //输出上限
#define FEEDER_SPD_MAX_IOUT      2000.0f    //积分上限 

/*使用数组初始化PID，以下宏定义中KP,KI,KD项暂未使用*/
/*PID 参数: 拨盘补弹速度环*/
#define FEEDER_KP               5.0f
#define FEEDER_KI               0.1f
#define FEEDER_KD               0.0f

#define FEEDER_SUPP_RPM          1500.0f     //匀速补弹目标速度

/*遥控器通道映射*/
#define SHOOT_FIRE_SW           1           //s[1] = 右开关: UP=1, MID=3, DOWN=2

#define SHOOT_SW_DEBOUNCE_CNT   5           //拨杆去抖计数值

#define FEEDER_FIRE_MAX_CYCLES  50          //拨盘超时阈值

/*任务周期*/
#define SHOOT_TASK_PERIOD_MS    3          //控制周期 ms

/*发射状态枚举*/
typedef enum
{
    SHOOT_STOP = 0,             //停机: 所有电机断电, PID 复位
    SHOOT_PREPARE,              //准备: 双摩擦轮 PID 速度控制,拨盘保持
    SHOOT_FIRE,                 //发射: 拨盘转动 FEEDER_FIRE_ANGLE° 推一发弹丸 (单发)
    SHOOT_CONTINUE_FIRE,        //发射: 连续发射
} Shoot_State_e;

/* ── 发射机构信息结构体 ────────────────────────────────────────────────── */
typedef struct
{
    DJI_Motor_Info_Typedef  Motor[3];
    FOC_2305_Motor_Info_Typedef FOC_2305_Motor;
    PidTypedef              Speed_PID[2];               //摩擦轮速度 PID
    PidTypedef              Feeder_Pos_PID;             //拨盘位置 PID
    PidTypedef              Feeder_Speed_PID;           //拨盘速度 PID
    PidTypedef              Feeder_PID;                 //拨盘补弹速度 PID
    Shoot_State_e           state;                      //当前状态机状态
    float                   target_fir_rpm[2];          //目标摩擦轮转速 左0右1 (RPM) 
    float                   feeder_target_angle;        //拨盘目标角度
    float                   feeder_angle_start;         //拨盘起始角度
    float                   last_feeder_angle_start;    //拨盘上一次角度
    uint8_t                 init_flag;                  //初始化完成标志
    uint8_t                 last_sw_state;              //上一次 s[1] 状态
    uint8_t                 fire_phase;                 //0=等待进入FIRE, 1=FIRE执行中
    uint8_t                 up_cnt;                     //UP去抖计数器
    uint8_t                 mid_cnt;                    //MID去抖计数器
    uint8_t                 down_cnt;                   //DOWN去抖计数器
    uint8_t                 jam_flag;                   //卡弹标志位
    uint8_t                 pre_feed_flag;              //预卡弹标志位
    uint8_t                 flag;                       //用于回退时单次只回退10度的标志位
    uint8_t                 cut;                        //回转堵转计数
    uint64_t                time_ms;                    //获取dwt时间，用于发弹间隔 （ms）
    uint64_t                pre_feed_time_ms;           //预卡弹时间戳
    uint64_t                last_shoot_fire_time_ms;    //上一次单发时间戳
    
} Shoot_Info_Typedef;

extern Shoot_Info_Typedef Shoot;

void shoot_task(void);
void Shoot_Init(Shoot_Info_Typedef *Shoot);
void Shoot_RC_Ctrl(Shoot_Info_Typedef *Shoot, Remote_Info_Typedef *rc);
void Shoot_State_Machine(Shoot_Info_Typedef *Shoot);
void Shoot_Motor_Output(Shoot_Info_Typedef *Shoot);

#endif