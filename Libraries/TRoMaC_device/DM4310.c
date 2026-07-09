/*
 * DM4310.c
 *
 *  Created on: Jan 3, 2025
 *      Author: 33181
 */

#include "DM4310.h"


DM4310_MIT_CanFrame_Feedback DM4310_MIT_Can_Feedback;

/**
************************************************************************
* @brief:      	float_to_uint: 浮点数等比例转整数
* @param[in]:   x_float:	输入浮点数
* @param[in]:   x_min:		等比例转换的最小值
* @param[in]:   x_max:		等比例转换的最大值
* @param[in]:   bits: 		所占位数
* @retval:     	NULL
* @details:    参数可以根据电机的实际参数进行调整。但发送控制命令时，
			   一定要与设定值保持一致，否则会控制命令会发生等比例缩放。
************************************************************************
**/
int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}
/**
************************************************************************
* @brief:      	uint_to_float: 整数等比例转浮点数
* @param[in]:   x_int:		输入整数
* @param[in]:   x_min:		等比例转换的最小值
* @param[in]:   x_max:		等比例转换的最大值
* @param[in]:   bits: 		所占位数
* @retval:     	NULL
* @details:    参数可以根据电机的实际参数进行调整。但发送控制命令时，
			   一定要与设定值保持一致，否则会控制命令会发生等比例缩放。
************************************************************************
**/
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}


/**
************************************************************************
* @brief:      	mit_ctrl: MIT控制模式发送函数
* @param[in]:   hcan:	  对应的CAN总线
* @param[in]:   motor_id: 电机ID
* @param[in]:   pos:	  位置给定
* @param[in]:   vel:	  速度给定
* @param[in]:   kp:		  位置比例系数
* @param[in]:   kd:		  位置微分系数
* @param[in]:   torq:	  转矩给定值	
* @retval:     	void
* @details:     使用MIT模式，通过输出扭矩控制电机
************************************************************************
**/
void mit_ctrl_4310(CAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel,float kp, float kd, float torq)
{
    CAN_TxHeaderTypeDef can_tx_message;
    uint8_t can_tx_data[8]={0};
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    uint32_t temp=0;

    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.StdId = motor_id + MIT_MODE;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    pos_tmp = float_to_uint(pos,  P_MIN,  P_MAX,  16);
    vel_tmp = float_to_uint(vel,  V_4310_MIN,  V_4310_MAX,  12);
    kp_tmp  = float_to_uint(kp,   KP_MIN, KP_MAX, 12);
    kd_tmp  = float_to_uint(kd,   KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(torq, T_4310_MIN,  T_4310_MAX,  12);

    can_tx_message.TransmitGlobalTime = DISABLE; 

    can_tx_data[0] = (pos_tmp >> 8);
    can_tx_data[1] = pos_tmp & 0xFF;
    can_tx_data[2] = (vel_tmp >> 4);
    can_tx_data[3] = ((vel_tmp & 0xF0) << 4)| (kp_tmp >> 8);
    can_tx_data[4] = kp_tmp & 0xFF;
    can_tx_data[5] = (kd_tmp >> 4);
    can_tx_data[6] = ((kd_tmp & 0xF0) << 4) | (tor_tmp >> 8);
    can_tx_data[7] = tor_tmp & 0xFF;

    HAL_CAN_AddTxMessage(hcan, &can_tx_message, can_tx_data,&temp);
}

/**
************************************************************************
* @brief:      	mit_ctrl: MIT控制模式发送函数
* @param[in]:   hcan:	  对应的CAN总线
* @param[in]:   motor_id: 电机ID
* @param[in]:   pos:	  位置给定
* @param[in]:   vel:	  速度给定
* @param[in]:   kp:		  位置比例系数
* @param[in]:   kd:		  位置微分系数
* @param[in]:   torq:	  转矩给定值	
* @retval:     	void
* @details:     使用MIT模式，通过输出扭矩控制电机
************************************************************************
**/
void mit_ctrl_3507(CAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel,float kp, float kd, float torq)
{
    CAN_TxHeaderTypeDef can_tx_message;
    uint8_t can_tx_data[8]={0};
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    uint32_t temp=0;

    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.StdId = motor_id + MIT_MODE;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    pos_tmp = float_to_uint(pos,  P_MIN,  P_MAX,  16);
    vel_tmp = float_to_uint(vel,  V_3507_MIN,  V_3507_MAX,  12);
    kp_tmp  = float_to_uint(kp,   KP_MIN, KP_MAX, 12);
    kd_tmp  = float_to_uint(kd,   KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(torq, T_3507_MIN,  T_3507_MAX,  12);

    can_tx_message.TransmitGlobalTime = DISABLE; 

    can_tx_data[0] = (pos_tmp >> 8);
    can_tx_data[1] = pos_tmp & 0xFF;
    can_tx_data[2] = (vel_tmp >> 4);
    can_tx_data[3] = ((vel_tmp & 0xF0) << 4)| (kp_tmp >> 8);
    can_tx_data[4] = kp_tmp & 0xFF;
    can_tx_data[5] = (kd_tmp >> 4);
    can_tx_data[6] = ((kd_tmp & 0xF0) << 4) | (tor_tmp >> 8);
    can_tx_data[7] = tor_tmp & 0xFF;

    HAL_CAN_AddTxMessage(hcan, &can_tx_message, can_tx_data,&temp);
}

void diserr_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
     CAN_TxHeaderTypeDef can_tx_message;
     uint8_t can_tx_data[8]={0};
     uint32_t temp=0;

    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.StdId = motor_id + mode_id;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_message.TransmitGlobalTime=DISABLE; 

    can_tx_data[0] = 0xFF;
    can_tx_data[1] = 0xFF;
    can_tx_data[2] = 0xFF;
    can_tx_data[3] = 0xFF;
    can_tx_data[4] = 0xFF;
    can_tx_data[5] = 0xFF;
    can_tx_data[6] = 0xFF;
    can_tx_data[7] = 0xFB;

    HAL_CAN_AddTxMessage(hcan, &can_tx_message, can_tx_data,&temp);
}

void enable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
     CAN_TxHeaderTypeDef can_tx_message;
     uint8_t can_tx_data[8]={0};
     uint32_t temp=0;

    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.StdId = motor_id + mode_id;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_message.TransmitGlobalTime = DISABLE; 

    can_tx_data[0] = 0xFF;
    can_tx_data[1] = 0xFF;
    can_tx_data[2] = 0xFF;
    can_tx_data[3] = 0xFF;
    can_tx_data[4] = 0xFF;
    can_tx_data[5] = 0xFF;
    can_tx_data[6] = 0xFF;
    can_tx_data[7] = 0xFC;

    HAL_CAN_AddTxMessage(hcan, &can_tx_message, can_tx_data,&temp);
}

void disable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
     CAN_TxHeaderTypeDef can_tx_message;
     uint8_t can_tx_data[8]={0};
     uint32_t temp=0;

    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.StdId = motor_id + mode_id;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_message.TransmitGlobalTime=DISABLE; 

    can_tx_data[0] = 0xFF;
    can_tx_data[1] = 0xFF;
    can_tx_data[2] = 0xFF;
    can_tx_data[3] = 0xFF;
    can_tx_data[4] = 0xFF;
    can_tx_data[5] = 0xFF;
    can_tx_data[6] = 0xFF;
    can_tx_data[7] = 0xFD;

    HAL_CAN_AddTxMessage(hcan, &can_tx_message, can_tx_data,&temp);
}
