#include "chassis_task.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "usart.h"

#define CHASSIS_TASK_PERIOD_MS  10

Chassis_Info_Typedef Chassis = {
    .Motor[WHEEL_LF] = {
        .Set.motor_Addr = 1,
        .Set.Firmware_v = Firmware_Emm,
    },
    .Motor[WHEEL_RF] = {
        .Set.motor_Addr = 2,
        .Set.Firmware_v = Firmware_Emm,
    },
    .Motor[WHEEL_LB] = {
        .Set.motor_Addr = 3,
        .Set.Firmware_v = Firmware_Emm,
    },
    .Motor[WHEEL_RB] = {
        .Set.motor_Addr = 4,
        .Set.Firmware_v = Firmware_Emm,
    },
    .vx_target = 0,
    .vy_target = 0,
    .wz_target = 0,
    .init_flag = 0,
};

static void Mecanum_Wheel_Calc(Chassis_Info_Typedef *chassis, float vx, float vy, float wz);
static void Chassis_Motor_Output(Chassis_Info_Typedef *chassis);

void chassis_task(void)
{
    Chassis_Init(&Chassis);

    while (1)
    {
        Stepper_Motor_Call_Info(&Chassis.Motor[WHEEL_LF], CHASSIS_TASK_PERIOD_MS);
        Stepper_Motor_Call_Info(&Chassis.Motor[WHEEL_RF], CHASSIS_TASK_PERIOD_MS);
        Stepper_Motor_Call_Info(&Chassis.Motor[WHEEL_LB], CHASSIS_TASK_PERIOD_MS);
        Stepper_Motor_Call_Info(&Chassis.Motor[WHEEL_RB], CHASSIS_TASK_PERIOD_MS);

        Chassis_Motor_Output(&Chassis);
        osDelay(CHASSIS_TASK_PERIOD_MS);
    }
}

void Chassis_Init(Chassis_Info_Typedef *chassis)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        Stepper_Motor_Set_Cmd(&chassis->Motor[i], Stepper_Enable, 10u);
    }
    osDelay(500);
    chassis->init_flag = 1;
}

void Chassis_Set_Velocity(Chassis_Info_Typedef *chassis, float vx, float vy, float wz)
{
    VAL_LIMIT(vx, -CHASSIS_MAX_V, CHASSIS_MAX_V);
    VAL_LIMIT(vy, -CHASSIS_MAX_V, CHASSIS_MAX_V);
    VAL_LIMIT(wz, -CHASSIS_MAX_W, CHASSIS_MAX_W);

    chassis->vx_target = vx;
    chassis->vy_target = vy;
    chassis->wz_target = wz;
}

void Chassis_Stop(Chassis_Info_Typedef *chassis)
{
    Chassis_Set_Velocity(chassis, 0, 0, 0);
}

static void Mecanum_Wheel_Calc(Chassis_Info_Typedef *chassis, float vx, float vy, float wz)
{
    float rpm[4];

    rpm[WHEEL_LF] = (-vx - vy - wz * CHASSIS_L) * WHEEL_RAD_TO_RPM;
    rpm[WHEEL_RF] = (-vx + vy - wz * CHASSIS_L) * WHEEL_RAD_TO_RPM;
    rpm[WHEEL_LB] = ( vx + vy - wz * CHASSIS_L) * WHEEL_RAD_TO_RPM;
    rpm[WHEEL_RB] = ( vx - vy - wz * CHASSIS_L) * WHEEL_RAD_TO_RPM;

    for (uint8_t i = 0; i < 4; i++)
    {
        Stepper_Motor_Set_Speed(&chassis->Motor[i], (int16_t)rpm[i], 10, 1);
    }
}

static void Chassis_Motor_Output(Chassis_Info_Typedef *chassis)
{
    if (chassis->init_flag == 0)
        return;

    Mecanum_Wheel_Calc(chassis, chassis->vx_target, chassis->vy_target, chassis->wz_target);
}
