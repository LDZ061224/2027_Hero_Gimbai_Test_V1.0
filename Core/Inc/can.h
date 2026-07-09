/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file contains all the function prototypes for
  *          the can.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include "Motor.h"
/* USER CODE END Includes */

extern CAN_HandleTypeDef hcan1;

extern CAN_HandleTypeDef hcan2;

/* USER CODE BEGIN Private defines */

#define Motor_Launch_Fric_Left_ID       0x205
#define Motor_Launch_Fric_Right_ID      0x204
#define Motor_Launch_Fric_Up_ID         0x202
#define Motor_Launch_Fric_Down_ID       0x203
#define Motor_Launch_Push_ID            0x201
#define Motor_Launch_Sight_ID           0x206


#define Motor_Launch_Pick_ID            0x207   //
#define Motor_Gimbal_Pitch_ID           0x206
#define Motor_Gimbal_ImageTrans_ID      0x009
#define Motor_Gimbal_Yaw_ID             0x00B      //   

#define Info_Referee_0x0201             0x1A0
#define Info_Referee_0x0202             0x1A1


typedef union
{
    struct __packed
    {
        uint8_t CtrlWay:2;
        uint8_t SpinSwitch:1;
        uint8_t VisionSwitch:1;
        uint8_t VisionMode:3;
        uint8_t UIreflashFlag:1;
        uint8_t PickStatus:2;
        uint8_t FricStatus:1;
        int16_t Pitch:16;
        int16_t Yaw:16;
        uint8_t SnipeSwitch:1;
        uint8_t ImageTransPosition:2;
        uint8_t VisionDistance:8;
        uint8_t Head_set_RX:1;
        uint8_t SteerReset_flag:1; 
        uint8_t SteerCross:1;
		uint8_t SuperPowerSwitch:1;
		uint8_t High_Choose:1;
		uint8_t lob_shot:2;
		
    }Msg0x100_struct;
    
    uint8_t u8arr[8];
}Msg0x100_union;


typedef union
{
    struct __packed
    {
        int16_t Vx;
        int16_t Vy;
        int16_t Omega;
        int16_t Target_Pitch;
    }Msg0x101_struct;
    
    uint8_t u8arr[8];
}Msg0x101_union;

typedef union
{
    struct __packed
    {
        int16_t Ex_Pitch;
        int16_t Ex_Yaw;
		int16_t picture_delta_x;
		int16_t picture_delta_y;
        
    }Msg0x102_struct;
    
    uint8_t u8arr[8];
}Msg0x102_union;


typedef union
{
    struct __packed
    {
        uint8_t    robot_id;
//        uint8_t    robot_level;
        int16_t    shooter_id1_42mm_cooling_rate;
        int16_t    shooter_id1_42mm_cooling_limit;
        uint8_t    ShooterSpeed;                  // ��������ĵ���
        uint8_t    power_management_shooter_output:1;
        uint8_t    power_management_gimbal_output:1;
        uint8_t    power_management_chassis_output:1;
        uint8_t    SuperPowerSafe:1;              // ���簲ȫ��־
        uint8_t    HighLand_Flag:1;                  // ���黹�Ǽ���
        uint8_t    Radar_Identify_Flag:1;                 // ���յ���ͷ����
    }Msg0x1A0_struct;
    
    uint8_t u8arr[8];
}Msg0x1A0_union;

typedef union
{
    struct __packed
    {
        int16_t shooter_heat_42;
        int16_t bullet_remaining_num_42mm;     // 42mm ʣ�෢����
        int16_t bullet_speed_p100;             // ʵʱ����        
        int16_t Radar_Return_Pitch;            // �״�Pitch
    }Msg0x1A1_struct;
    
    uint8_t u8arr[8];
}Msg0x1A1_union;


/* USER CODE END Private defines */

void MX_CAN1_Init(void);
void MX_CAN2_Init(void);

/* USER CODE BEGIN Prototypes */
void can_filter_init(void);


void CAN_TX_CAN1_0x200(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
void CAN_TX_CAN1_0x1FF(int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8);

void CAN_TX_CAN2_0x200(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
void CAN_TX_CAN2_0x1FF(int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8);
void CAN_TX_CAN2_0x2FF(int16_t morot5, int16_t motor6, int16_t motor7);
void CAN_TX_CAN2_0x1FE(int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8);


void canTX_gimbal(short yaw);
void canTXgmb_chs(int16_t vx,int16_t vy,int16_t w,uint8_t stop,uint8_t set);
void canTX_pitch(short pitch);


void CAN_TX_CAN2_0x100(void);
void CAN_TX_CAN2_0x101(void);
void CAN_TX_CAN2_0x102(void);
void CAN_TX_CAN2_VideoChunk_0x300(uint8_t seq, const uint8_t* payload7);


extern uint16_t Coderflag;

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

