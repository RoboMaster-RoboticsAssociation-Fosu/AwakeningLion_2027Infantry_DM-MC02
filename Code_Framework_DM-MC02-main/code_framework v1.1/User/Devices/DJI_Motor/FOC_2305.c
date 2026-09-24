#include "FOC_2305.h"
#include "fdcan.h"
#include "stdbool.h"
#include "cmsis_os.h"

void FOC_2305_Motor_Ctrl(FOC_2305_Motor_Info_Typedef *FOC_2305_Motor, hcan_t* hcan, uint32_t data_len, uint32_t ctrl_cmd)
{
    uint8_t data[8];
    switch (ctrl_cmd)
    {
        case CAN_PACKET_SET_DUTY:
            data[0] = (uint8_t)(FOC_2305_Motor->Duty_Cycle >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Duty_Cycle >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Duty_Cycle >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Duty_Cycle);
            break;
        case CAN_PACKET_SET_CURRENT:
            data[0] = (uint8_t)(FOC_2305_Motor->SET_Cueernt >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->SET_Cueernt >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->SET_Cueernt >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->SET_Cueernt);
            break;
        case CAN_PACKET_SET_CURRENT_BRAKE:
            data[0] = (uint8_t)(FOC_2305_Motor->Set_Current_Brake >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Set_Current_Brake >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Set_Current_Brake >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Set_Current_Brake);
            break;
        case CAN_PACKET_SET_RPM:
            data[0] = (uint8_t)(FOC_2305_Motor->Set_RPM >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Set_RPM >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Set_RPM >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Set_RPM);
            break;
        case CAN_PACKET_SET_POS:
            data[0] = (uint8_t)(FOC_2305_Motor->Set_POS >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Set_POS >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Set_POS >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Set_POS);
            break;
        case CAN_PACKET_SET_CURRENT_REL:
            data[0] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current);
            break;
        case CAN_PACKET_SET_CURRENT_BRAKE_REL:
            data[0] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current_Brake >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current_Brake >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current_Brake >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Set_Relative_Current_Brake);
            break;
        case CAN_PACKET_CONF_CURRENT_LIMITS:
            data[0] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit);
            data[4] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit >> 24);
            data[5] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit >> 16);
            data[6] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit >> 8);
            data[7] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit);
            break;
        case CAN_PACKET_CONF_STORE_CURRENT_LIMITS:
            data[0] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Min_Current_Limit);
            data[4] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit >> 24);
            data[5] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit >> 16);
            data[6] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit >> 8);
            data[7] = (uint8_t)(FOC_2305_Motor->Max_Current_Limit);
            break;
        case CAN_PACKET_CONF_CURRENT_LIMITS_IN:
            data[0] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit);
            data[4] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 24);
            data[5] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 16);
            data[6] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 8);
            data[7] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit);
            break;
        case CAN_PACKET_CONF_STORE_CURRENT_LIMITS_IN:
            data[0] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 24);
            data[1] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 16);
            data[2] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 8);
            data[3] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit);
            data[4] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 24);
            data[5] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 16);
            data[6] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit >> 8);
            data[7] = (uint8_t)(FOC_2305_Motor->Min_Input_Current_Limit);
            break;
        default:
            break;
    }

    uint32_t id;
    id = (ctrl_cmd << 8) | (FOC_2305_Motor->ID_Set.Identifier);

    canx_send_ext_data(hcan, id, data, data_len);
}

void FOC_2305_Motor_Info_Update(FOC_2305_Motor_Info_Typedef *FOC_2305_Motor, uint8_t *rx_data, uint32_t data_len, uint32_t ctrl_cmd)
{
    if(ctrl_cmd == STATUS_MESSAGE_1_CMD)
    {
        FOC_2305_Motor->Status_Message1.RPM = (rx_data[0] << 24) | (rx_data[1] << 16) | (rx_data[2] << 8) | (rx_data[3]);
        FOC_2305_Motor->Status_Message1.Current = (rx_data[4] << 8) | (rx_data[5]);
        FOC_2305_Motor->Status_Message1.Duty_Cycle = (rx_data[6] << 8) | (rx_data[7]);
    }
    else if(ctrl_cmd == STATUS_MESSAGE_2_CMD)
    {
        FOC_2305_Motor->Status_Message2.Amp_Hours = (rx_data[0] << 24) | (rx_data[1] << 16) | (rx_data[2] << 8) | (rx_data[3]);
        FOC_2305_Motor->Status_Message2.Amp_Hours_Charged = (rx_data[4] << 24) | (rx_data[5] << 16) | (rx_data[6] << 8) | (rx_data[7]);
    }
    else if(ctrl_cmd == STATUS_MESSAGE_3_CMD)
    {
        FOC_2305_Motor->Status_Message3.Watt_Hours = (rx_data[0] << 24) | (rx_data[1] << 16) | (rx_data[2] << 8) | (rx_data[3]);
        FOC_2305_Motor->Status_Message3.Watt_Hours_Charged= (rx_data[4] << 24) | (rx_data[5] << 16) | (rx_data[6] << 8) | (rx_data[7]);
    }
    else if(ctrl_cmd == STATUS_MESSAGE_4_CMD)
    {
        FOC_2305_Motor->Status_Message4.FET_Temp = (rx_data[0] << 8) | (rx_data[1]);
        FOC_2305_Motor->Status_Message4.Motor_Temp = (rx_data[2] << 8) | (rx_data[3]);
        FOC_2305_Motor->Status_Message4.Toal_Current_In = (rx_data[4] << 8) | (rx_data[5]);
        FOC_2305_Motor->Status_Message4.PID_Pos = (rx_data[6] << 8) | (rx_data[7]);
    }
    else if(ctrl_cmd == STATUS_MESSAGE_5_CMD)
    {
        FOC_2305_Motor->Status_Message5.Tachometer_value = (rx_data[0] << 24) | (rx_data[1] << 16) | (rx_data[2] << 8) | (rx_data[3]);
        FOC_2305_Motor->Status_Message5.Input_Voltage = (rx_data[4] << 8) | (rx_data[5]);
        FOC_2305_Motor->Status_Message5.Reserved = (rx_data[6] << 8) | (rx_data[7]);
    }
   
}