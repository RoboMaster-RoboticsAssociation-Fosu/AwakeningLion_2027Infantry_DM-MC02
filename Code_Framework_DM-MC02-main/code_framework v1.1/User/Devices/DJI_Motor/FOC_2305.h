#ifndef _FOC_2305_H
#define _FOC_2305_H

#include "bsp_can.h"
#include "stdbool.h"
#include "stm32h723xx.h"
#include "pid.h"


#define CAN_PACKET_SET_DUTY                         0
#define CAN_PACKET_SET_CURRENT                      1
#define CAN_PACKET_SET_CURRENT_BRAKE                2
#define CAN_PACKET_SET_RPM                          3
#define CAN_PACKET_SET_POS                          4
#define CAN_PACKET_FILL_RX_BUFFER                   5
#define CAN_PACKET_FILL_RX_BUFFER_LONG              6
#define CAN_PACKET_PROCESS_RX_BUFFER                7
#define CAN_PACKET_PROCESS_SHORT_BUFFER             8
#define CAN_PACKET_SET_CURRENT_REL                  10
#define CAN_PACKET_SET_CURRENT_BRAKE_REL            11
#define CAN_PACKET_SET_CURRENT_HANDBRAKE            12
#define CAN_PACKET_SET_CURRENT_HANDBRAKE_REL        13
#define CAN_PACKET_PING                             17
#define CAN_PACKET_PONG                             18
#define CAN_PACKET_DETECT_APPLY_ALL_FOC             19
#define CAN_PACKET_DETECT_APPLY_ALL_FOC_RES         20
#define CAN_PACKET_CONF_CURRENT_LIMITS              21
#define CAN_PACKET_CONF_STORE_CURRENT_LIMITS        22
#define CAN_PACKET_CONF_CURRENT_LIMITS_IN           23
#define CAN_PACKET_CONF_STORE_CURRENT_LIMITS_IN     24
#define CAN_PACKET_CONF_FOC_ERPMS                   25
#define CAN_PACKET_CONF_STORE_FOC_ERPMS             26

#define STATUS_MESSAGE_1_CMD 			9
#define STATUS_MESSAGE_2_CMD 			14
#define STATUS_MESSAGE_3_CMD 			15
#define STATUS_MESSAGE_4_CMD 		    16
#define STATUS_MESSAGE_5_CMD 			27


/**
 * @brief 电调反馈帧cmd为9的数据内容
 */
typedef struct{
    int32_t RPM;
    int16_t Current;
    int16_t Duty_Cycle;     //占空比
}Status_Message_1_Data;

/**
 * @brief 电调反馈帧cmd为14的数据内容
 */
typedef struct{
    int32_t Amp_Hours;
    int32_t Amp_Hours_Charged;
}Status_Message_2_Data;

/**
 * @brief 电调反馈帧cmd为15的数据内容
 */
typedef struct{
    int32_t Watt_Hours;
    int32_t Watt_Hours_Charged;
}Status_Message_3_Data;

/**
 * @brief 电调反馈帧cmd为16的数据内容
 */
typedef struct{
    int16_t PID_Pos;
    int16_t Toal_Current_In;
    int16_t Motor_Temp;
    int16_t FET_Temp;
}Status_Message_4_Data;

/**
 * @brief 电调反馈帧cmd为27的数据内容
 */
typedef struct{
    int32_t Tachometer_value;
    int16_t Input_Voltage;
    int16_t Reserved;
}Status_Message_5_Data;

/**
 * @brief 电机ID结构体
 */
typedef struct{
    uint32_t Identifier;        //id
}FOC_2305_Motor_ID_Typedef;

/**
 * @brief 电机信息结构体
 */
typedef struct{
    Status_Message_1_Data Status_Message1;
    Status_Message_2_Data Status_Message2;
    Status_Message_3_Data Status_Message3;
    Status_Message_4_Data Status_Message4;
    Status_Message_5_Data Status_Message5;
    FOC_2305_Motor_ID_Typedef ID_Set;
    int32_t Duty_Cycle;
    int32_t SET_Cueernt;
    int32_t Set_Current_Brake;
    int32_t Set_RPM;
    int32_t Set_POS;
    int32_t Set_Relative_Current;
    int32_t Set_Relative_Current_Brake;
    int32_t Max_Current_Limit;
    int32_t Min_Current_Limit;
    int32_t Max_Input_Current_Limit;
    int32_t Min_Input_Current_Limit;
}FOC_2305_Motor_Info_Typedef;

void FOC_2305_Motor_Ctrl(FOC_2305_Motor_Info_Typedef *FOC_2305_Motor, hcan_t* hcan, uint32_t data_len, uint32_t ctrl_cmd);
void FOC_2305_Motor_Info_Update(FOC_2305_Motor_Info_Typedef *FOC_2305_Motor, uint8_t *rx_data, uint32_t data_len, uint32_t ctrl_cmd);
#endif
