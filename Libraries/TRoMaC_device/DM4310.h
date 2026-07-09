/*
 * DM4310.h
 *
 *  Created on: Jan 3, 2025
 *      Author: dwy
 */
#ifndef DEVICE_DM4310_H_
#define DEVICE_DM4310_H_

#include"headfiles.h"


#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPEED_MODE			0x200

#define P_MIN 0.5f
#define P_MAX 8191.5f
#define V_4310_MIN -30.0f
#define V_4310_MAX 30.0f

#define V_3507_MIN -50.0f
#define V_3507_MAX 50.0f

#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_4310_MIN -7.0f
#define T_4310_MAX 7.0f

#define T_3507_MIN -5.0f
#define T_3507_MAX 5.0f

#define T_MOS_MAX 64.0f
#define T_Rotor_MAX 64.0f
typedef CAN_HandleTypeDef hcan_t;


typedef struct
{
	uint8_t ID;
	uint8_t ERR;
	float   pos;
	float   vel;
	float   torq;
	float   T_MOS;
	float   T_Rotor;
}DM4310_MIT_CanFrame_Feedback;

extern DM4310_MIT_CanFrame_Feedback DM4310_MIT_Can_Feedback;

typedef union
{
    uint8_t CanData[8];
    DM4310_MIT_CanFrame_Feedback             Feedback;
}DM4310_MIT_CanFrame_union;


#define DM4310_MIT_CanFrameID_Feedback(MST_ID)              (MIT_MODE + MST_ID)

int float_to_uint(float x_float, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
void mit_ctrl_4310(CAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel,float kp, float kd, float torq);
void diserr_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void enable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void disable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void mit_ctrl_3507(CAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel,float kp, float kd, float torq);

#endif 
 

 