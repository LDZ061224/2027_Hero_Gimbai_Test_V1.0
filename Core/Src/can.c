/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */
//#include "headfiles.h"
//#include "Motor.h"

CAN_TxHeaderTypeDef can_tx_message;
static uint8_t 	can_tx_data[8];

uint16_t Coderflag = 0;
uint8_t yaw_tick = 0;
uint8_t pitch_tick = 0;
/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_2TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_7TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_6TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}
/* CAN2 init function */
void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_9TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

static uint32_t HAL_RCC_CAN1_CLK_ENABLED=0;

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PA11     ------> CAN1_RX
    PA12     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspInit 0 */

  /* USER CODE END CAN2_MspInit 0 */
    /* CAN2 clock enable */
    __HAL_RCC_CAN2_CLK_ENABLE();
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN2 GPIO Configuration
    PB12     ------> CAN2_RX
    PB13     ------> CAN2_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* CAN2 interrupt Init */
    HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
  /* USER CODE BEGIN CAN2_MspInit 1 */

  /* USER CODE END CAN2_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN1 GPIO Configuration
    PA11     ------> CAN1_RX
    PA12     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11|GPIO_PIN_12);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspDeInit 0 */

  /* USER CODE END CAN2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN2_CLK_DISABLE();
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN2 GPIO Configuration
    PB12     ------> CAN2_RX
    PB13     ------> CAN2_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12|GPIO_PIN_13);

    /* CAN2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN2_RX0_IRQn);
  /* USER CODE BEGIN CAN2_MspDeInit 1 */

  /* USER CODE END CAN2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/*
    CAN�˲���ʼ��
*/
void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;
    
    can_filter_st.FilterActivation      = ENABLE;
    can_filter_st.FilterMode            = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale           = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh          = 0x0000;
    can_filter_st.FilterIdLow           = 0x0000;
    can_filter_st.FilterMaskIdHigh      = 0x0000;
    can_filter_st.FilterMaskIdLow       = 0x0000;
    can_filter_st.FilterBank            = 0;
    can_filter_st.FilterFIFOAssignment  = CAN_RX_FIFO0;

    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    
	can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
    
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}

/**
	*@name:		CAN�����жϻص�����
	*@brief:	���յ������
	**/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t	can_rx_data[8];
	uint16_t pos_tmp,vel_tmp,tor_tmp,T_MOS_tmp,T_Rotor_tmp,ID,ERR;
	
    if(hcan==&hcan1)
    {
        HAL_CAN_GetRxMessage(&hcan1,CAN_RX_FIFO0,&rx_header,can_rx_data);
    
        switch(rx_header.StdId)
        {
			 case Motor_Launch_Fric_Left_ID://0x202
            {
                motor_data.Launch_Fric_Left.position     	= (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
					
                motor_data.Launch_Fric_Left.speed 	    	= (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Fric_Left.speed_Filt    	= motor_data.Launch_Fric_Left.speed_Filt * 0.8 + motor_data.Launch_Fric_Left.speed * 0.2;
                
                motor_data.Launch_Fric_Left.current       	= (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Fric_Left.temperature   	= (int16_t)can_rx_data[6];
                Device_Update(DeviceID_Motor_Fric_Left);

				break;
            }
            case Motor_Launch_Fric_Right_ID://0x203
            {
                motor_data.Launch_Fric_Right.position   	= (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                
                motor_data.Launch_Fric_Right.speed 	    	= (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Fric_Right.speed_Filt 	= motor_data.Launch_Fric_Right.speed_Filt * 0.8 + motor_data.Launch_Fric_Right.speed * 0.2;
                
                motor_data.Launch_Fric_Right.current    	= (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Fric_Right.temperature    = (int16_t)can_rx_data[6];
                Device_Update(DeviceID_Motor_Fric_Right);
                break;
            }
            case Motor_Launch_Fric_Up_ID://0x201
            {
                motor_data.Launch_Fric_Up.position   	= (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                
                motor_data.Launch_Fric_Up.speed 	    = (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Fric_Up.speed_Filt 	= motor_data.Launch_Fric_Up.speed_Filt * 0.8 + motor_data.Launch_Fric_Up.speed * 0.2;
                
                motor_data.Launch_Fric_Up.current    	= (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Fric_Up.temperature   = (int16_t)can_rx_data[6];
  //              Device_Update(DeviceID_Motor_Fric_Up);
                break;
            }
            case Motor_Launch_Fric_Down_ID://0x204
            {
                motor_data.Launch_Fric_Down.position          = (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                
                motor_data.Launch_Fric_Down.speed 	        = (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Fric_Down.speed_Filt        = motor_data.Launch_Fric_Down.speed_Filt * 0.8 + motor_data.Launch_Fric_Down.speed * 0.2;
                
                motor_data.Launch_Fric_Down.current           = (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Fric_Down.temperature       = (int16_t)can_rx_data[6];
//                Device_Update(DeviceID_Motor_Fric_Down);
                break;
            }
            case Motor_Launch_Push_ID://0x205
            {
                motor_data.Launch_Push.lastPosition         = motor_data.Launch_Push.position;
                motor_data.Launch_Push.position             = (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                motor_data.Launch_Push.speed 	            = (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Push.current              = (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Push.temperature          = (int16_t)can_rx_data[6];
                
                motor_data.Launch_Push.lastPosition         = (motor_data.Launch_Push.lastPosition == -1) ? motor_data.Launch_Push.position : motor_data.Launch_Push.lastPosition;
                
                motor_data.Launch_Push.turns                = (motor_data.Launch_Push.lastPosition - motor_data.Launch_Push.position) >  (8191 / 2) ? motor_data.Launch_Push.turns + 1 : motor_data.Launch_Push.turns;
                motor_data.Launch_Push.turns                = (motor_data.Launch_Push.lastPosition - motor_data.Launch_Push.position) < -(8191 / 2) ? motor_data.Launch_Push.turns - 1 : motor_data.Launch_Push.turns;
                
                motor_data.Launch_Push.sumPositionLast      = motor_data.Launch_Push.sumPosition;
                motor_data.Launch_Push.sumPosition          = motor_data.Launch_Push.turns * 8192 + motor_data.Launch_Push.position;
                
                Device_Update(DeviceID_Motor_Launch_Push);
                break;
            }
			case Motor_Launch_Sight_ID://0x202
            {
				motor_data.Launch_Sight.lastPosition        = motor_data.Launch_Sight.position;
                
                motor_data.Launch_Sight.position            = (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                motor_data.Launch_Sight.speed 	            = (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Sight.current             = (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Sight.temperature         = (int16_t)can_rx_data[6];
                
                motor_data.Launch_Sight.lastPosition          = (motor_data.Launch_Sight.lastPosition == -1) ? motor_data.Launch_Sight.position : motor_data.Launch_Sight.lastPosition;
                
                motor_data.Launch_Sight.turns               = (motor_data.Launch_Sight.lastPosition - motor_data.Launch_Sight.position) >  (8191 / 2) ? motor_data.Launch_Sight.turns + 1 : motor_data.Launch_Sight.turns;
                motor_data.Launch_Sight.turns               = (motor_data.Launch_Sight.lastPosition - motor_data.Launch_Sight.position) < -(8191 / 2) ? motor_data.Launch_Sight.turns - 1 : motor_data.Launch_Sight.turns;
                
                motor_data.Launch_Sight.sumPositionLast = motor_data.Launch_Sight.sumPosition;
                motor_data.Launch_Sight.sumPosition     = motor_data.Launch_Sight.turns * 8192 + motor_data.Launch_Sight.position;
				
                Device_Update(DeviceID_Motor_Sight);
                
                break;
            }
//            
        }
    }
    
    if(hcan == &hcan2)
    {
        HAL_CAN_GetRxMessage(&hcan2,CAN_RX_FIFO0,&rx_header,can_rx_data);
        
        switch(rx_header.StdId)
        {
            case Motor_Gimbal_ImageTrans_ID://0x009		//ͼ��Pitch
            {
				ERR         = (can_rx_data[0] & 0xF0) >> 4;
				ID          = can_rx_data[0] & 0x0F;
			    pos_tmp     = (( can_rx_data[1] << 8) & 0xFF00) | (  can_rx_data[2] & 0x00FF);
			    vel_tmp     = (( can_rx_data[3] << 4) & 0x0FF0) | (( can_rx_data[4] >> 4) & 0x000F);
			    tor_tmp     = (( can_rx_data[4] << 8) & 0x0F00) | (  can_rx_data[5] & 0x00FF);
			    T_MOS_tmp   = can_rx_data[6] & 0x00FF;
			    T_Rotor_tmp = can_rx_data[7] & 0x00FF;
								
				motor_data.Gimbal_ImageTrans.err					= ERR;
				motor_data.Gimbal_ImageTrans.id						= ID;
				motor_data.Gimbal_ImageTrans.position				= uint_to_float(pos_tmp,  P_MIN,  P_MAX,  16);
				motor_data.Gimbal_ImageTrans.f_speed				= 30 * uint_to_float(vel_tmp,  V_3507_MIN,  V_3507_MAX,  12);
				motor_data.Gimbal_ImageTrans.torque					= uint_to_float(tor_tmp,  T_3507_MIN,  T_3507_MAX,  12);
				motor_data.Gimbal_ImageTrans.temperature_MOS		= uint_to_float(T_MOS_tmp,   0,   T_MOS_MAX,  8);
				motor_data.Gimbal_ImageTrans.temperature			= uint_to_float(T_Rotor_tmp, 0,  T_Rotor_MAX, 8);
							
                Device_Update(DeviceID_Motor_ImageTrans);
                break;
            }
            
            case Motor_Gimbal_Yaw_ID://0x00B
            {
                ERR         = (can_rx_data[0] & 0xF0) >> 4;
				ID          = can_rx_data[0] & 0x0F;
			    pos_tmp     = (( can_rx_data[1] << 8) & 0xFF00) | (  can_rx_data[2] & 0x00FF);
			    vel_tmp     = (( can_rx_data[3] << 4) & 0x0FF0) | (( can_rx_data[4] >> 4) & 0x000F);
			    tor_tmp     = (( can_rx_data[4] << 8) & 0x0F00) | (  can_rx_data[5] & 0x00FF);
			    T_MOS_tmp   = can_rx_data[6] & 0x00FF;
			    T_Rotor_tmp = can_rx_data[7] & 0x00FF;
				
				
				motor_data.Gimbal_Yaw.lastPosition          = motor_data.Gimbal_Yaw.position;
				
				motor_data.Gimbal_Yaw.err					= ERR;
				motor_data.Gimbal_Yaw.id					= ID;
				motor_data.Gimbal_Yaw.position				= uint_to_float(pos_tmp,  P_MIN,  P_MAX,  16);
				motor_data.Gimbal_Yaw.speed					= uint_to_float(vel_tmp,  V_4310_MIN,  V_4310_MAX,  12);
				motor_data.Gimbal_Yaw.torque				= uint_to_float(tor_tmp,  T_4310_MIN,  T_4310_MAX,  12);
				motor_data.Gimbal_Yaw.temperature_MOS		= uint_to_float(T_MOS_tmp,   0,   T_MOS_MAX,  8);
				motor_data.Gimbal_Yaw.temperature			= uint_to_float(T_Rotor_tmp, 0,  T_Rotor_MAX, 8);
 
                motor_data.Gimbal_Yaw.lastPosition          = (motor_data.Gimbal_Yaw.lastPosition == -1) ? motor_data.Gimbal_Yaw.position : motor_data.Gimbal_Yaw.lastPosition;
                
                motor_data.Gimbal_Yaw.turns             	= (motor_data.Gimbal_Yaw.lastPosition - motor_data.Gimbal_Yaw.position) >  (8191 / 2) ? motor_data.Gimbal_Yaw.turns + 1 : motor_data.Gimbal_Yaw.turns;
                motor_data.Gimbal_Yaw.turns             	= (motor_data.Gimbal_Yaw.lastPosition - motor_data.Gimbal_Yaw.position) < -(8191 / 2) ? motor_data.Gimbal_Yaw.turns - 1 : motor_data.Gimbal_Yaw.turns;
				
                motor_data.Gimbal_Yaw.sumPositionLast       = motor_data.Gimbal_Yaw.sumPosition;
				motor_data.Gimbal_Yaw.sumPosition           = motor_data.Gimbal_Yaw.turns * 8192 + motor_data.Gimbal_Yaw.position;

				Device_Update(DeviceID_Motor_Yaw);
                break;
            }
            case Motor_Gimbal_Pitch_ID://0x206
			{
				motor_data.Gimbal_Pitch.lastPosition        = motor_data.Gimbal_Pitch.position;
                
                motor_data.Gimbal_Pitch.position            = (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                motor_data.Gimbal_Pitch.speed 	            = (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Gimbal_Pitch.current             = (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Gimbal_Pitch.temperature         = (int16_t)can_rx_data[6];
                
                motor_data.Gimbal_Pitch.lastPosition        = (motor_data.Gimbal_Pitch.lastPosition == -1) ? motor_data.Gimbal_Pitch.position : motor_data.Gimbal_Pitch.lastPosition;
                
                motor_data.Gimbal_Pitch.turns               = (motor_data.Gimbal_Pitch.lastPosition - motor_data.Gimbal_Pitch.position) >  (8191 / 2) ? motor_data.Gimbal_Pitch.turns + 1 : motor_data.Gimbal_Pitch.turns;
                motor_data.Gimbal_Pitch.turns               = (motor_data.Gimbal_Pitch.lastPosition - motor_data.Gimbal_Pitch.position) < -(8191 / 2) ? motor_data.Gimbal_Pitch.turns - 1 : motor_data.Gimbal_Pitch.turns;
                
                motor_data.Gimbal_Pitch.sumPositionLast 	= motor_data.Gimbal_Pitch.sumPosition;
                motor_data.Gimbal_Pitch.sumPosition     	= motor_data.Gimbal_Pitch.turns * 8192 + motor_data.Gimbal_Pitch.position;
							
                Device_Update(DeviceID_Motor_Pitch);
				break;
			}
			case Motor_Launch_Pick_ID://0x207
            {
                motor_data.Launch_Pick.lastPosition 		= motor_data.Launch_Pick.position;
                motor_data.Launch_Pick.position        		= (int16_t)can_rx_data[0] << 8 | can_rx_data[1];
                motor_data.Launch_Pick.speed 	        	= (int16_t)can_rx_data[2] << 8 | can_rx_data[3];
                motor_data.Launch_Pick.current         		= (int16_t)can_rx_data[4] << 8 | can_rx_data[5];
                motor_data.Launch_Pick.temperature          = (int16_t)can_rx_data[6];
                
                motor_data.Launch_Pick.lastPosition         = (motor_data.Launch_Pick.lastPosition == -1) ? motor_data.Launch_Pick.position : motor_data.Launch_Pick.lastPosition;
                
                motor_data.Launch_Pick.turns       			= (motor_data.Launch_Pick.lastPosition - motor_data.Launch_Pick.position) >  (8191 / 2) ? motor_data.Launch_Pick.turns + 1 : motor_data.Launch_Pick.turns;
                motor_data.Launch_Pick.turns       			= (motor_data.Launch_Pick.lastPosition - motor_data.Launch_Pick.position) < -(8191 / 2) ? motor_data.Launch_Pick.turns - 1 : motor_data.Launch_Pick.turns;
                
                motor_data.Launch_Pick.sumPositionLast 		= motor_data.Launch_Pick.sumPosition;
                motor_data.Launch_Pick.sumPosition 			= motor_data.Launch_Pick.turns * 8192 + motor_data.Launch_Pick.position;
                
                Device_Update(DeviceID_Motor_Launch_Pick);
                break;
            }
            
            case Info_Referee_0x0201://0x1A0
            {
                Msg0x1A0_union Msg0x1A0 = {0};
                
                Msg0x1A0.u8arr[0] = can_rx_data[0];
                Msg0x1A0.u8arr[1] = can_rx_data[1];
                Msg0x1A0.u8arr[2] = can_rx_data[2];
                Msg0x1A0.u8arr[3] = can_rx_data[3];
                Msg0x1A0.u8arr[4] = can_rx_data[4];
                Msg0x1A0.u8arr[5] = can_rx_data[5];
                Msg0x1A0.u8arr[6] = can_rx_data[6];
                Msg0x1A0.u8arr[7] = can_rx_data[7];
                
                hCtrl.RobotID                                       = Msg0x1A0.Msg0x1A0_struct.robot_id;
                LaunchCtrlHandle.shooter_id1_42mm_cooling_limit     = Msg0x1A0.Msg0x1A0_struct.shooter_id1_42mm_cooling_limit;
                LaunchCtrlHandle.shooter_id1_42mm_cooling_rate      = Msg0x1A0.Msg0x1A0_struct.shooter_id1_42mm_cooling_rate;
                hCtrl.SuperPowerSafe                                = Msg0x1A0.Msg0x1A0_struct.SuperPowerSafe;
                
                hCtrl.ShooterSpeed                                  = Msg0x1A0.Msg0x1A0_struct.ShooterSpeed;
                hCtrl.HighLand_Flag									= Msg0x1A0.Msg0x1A0_struct.HighLand_Flag;
				hCtrl.Radar_Identify_Flag							= Msg0x1A0.Msg0x1A0_struct.Radar_Identify_Flag;
				
                LaunchCtrlHandle.power_management_shooter_output    = Msg0x1A0.Msg0x1A0_struct.power_management_shooter_output;
                
                
                ChassisCtrlHandle.power_management_chassis_output_last = ChassisCtrlHandle.power_management_chassis_output;
                ChassisCtrlHandle.power_management_chassis_output   = Msg0x1A0.Msg0x1A0_struct.power_management_chassis_output;
                if((ChassisCtrlHandle.power_management_chassis_output_last == 0 \
                &&  ChassisCtrlHandle.power_management_chassis_output == 1))
                {
                    hCtrl.SpinSwitch = Spin_OFF;
                    hCtrl.ChassisFolow_SetTarget = 1;
                    hCtrl.SteerReset_flag = 1;
                }
                
                GimbalCtrlHandle.power_management_gimbal_output_last= GimbalCtrlHandle.power_management_gimbal_output;
                GimbalCtrlHandle.power_management_gimbal_output     = Msg0x1A0.Msg0x1A0_struct.power_management_gimbal_output;
                if((GimbalCtrlHandle.power_management_gimbal_output_last == 0 \
                &&  GimbalCtrlHandle.power_management_gimbal_output == 1))
                {
                    LaunchCtrlHandle.ReAuto_Sight = 1;
                    LaunchCtrlHandle.AutoHome_Sight = AutoHomeStatus_Default;
                    hCtrl.SpinSwitch = Spin_OFF;
                    hCtrl.ChassisFolow_SetTarget = 1;
                }
               
                
                Device_Update(DeviceID_Chassis);
                break;
            }
            case Info_Referee_0x0202://0x1A1
            {
                Msg0x1A1_union Msg0x1A1 = {0};
                
                Msg0x1A1.u8arr[0] = can_rx_data[0];
                Msg0x1A1.u8arr[1] = can_rx_data[1];
                Msg0x1A1.u8arr[2] = can_rx_data[2];
                Msg0x1A1.u8arr[3] = can_rx_data[3];
                Msg0x1A1.u8arr[4] = can_rx_data[4];
                Msg0x1A1.u8arr[5] = can_rx_data[5];
                Msg0x1A1.u8arr[6] = can_rx_data[6];
                Msg0x1A1.u8arr[7] = can_rx_data[7];
                
                LaunchCtrlHandle.shooter_heat_42_last       = LaunchCtrlHandle.shooter_heat_42;
                LaunchCtrlHandle.shooter_heat_42            = Msg0x1A1.Msg0x1A1_struct.shooter_heat_42;
                LaunchCtrlHandle.bullet_remaining_num_42mm  = Msg0x1A1.Msg0x1A1_struct.bullet_remaining_num_42mm;
                LaunchCtrlHandle.bullet_speed               = 0.01 * Msg0x1A1.Msg0x1A1_struct.bullet_speed_p100;
                    
				GimbalCtrlHandle.Radar_Pitch_AngTarget 		= Msg0x1A1.Msg0x1A1_struct.Radar_Return_Pitch * 0.01;				

                if(LaunchCtrlHandle.shooter_heat_42 - LaunchCtrlHandle.shooter_heat_42_last > 50)
                {
                    LaunchCtrlHandle.shooter_heat_delay_or_not = 0;
                }
                
                //��ǰ�Ĳ����Ƿ����ӳ�
                if(LaunchCtrlHandle.shooter_heat_delay_or_not == 1)
                {
                    //���ӳ�����㳬ǰ��
                    LaunchCtrlHandle.shooter_heat_42_ahead = LaunchCtrlHandle.shooter_heat_42 + 100;
                }
                else
                {
                    LaunchCtrlHandle.shooter_heat_42_ahead = LaunchCtrlHandle.shooter_heat_42;
                }
                
                Device_Update(DeviceID_Chassis);
                break;
            }
        }
    }
}


void CAN_TX_CAN2_0x200(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;

    can_tx_message.StdId = 0x200;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_data[0] = motor1 >> 8;
    can_tx_data[1] = motor1 & 0xFF;
    can_tx_data[2] = motor2 >> 8;
    can_tx_data[3] = motor2 & 0xff;
    can_tx_data[4] = motor3 >> 8;
    can_tx_data[5] = motor3 & 0xFF;
    can_tx_data[6] = motor4 >> 8;
    can_tx_data[7] = motor4 & 0xFF;

    HAL_CAN_AddTxMessage(&hcan2,&can_tx_message,can_tx_data,&send_mail_box);
}    


void CAN_TX_CAN2_0x1FF(int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8)
{
    uint32_t send_mail_box;

    can_tx_message.StdId = 0x1FF;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_data[0] = motor5 >> 8;
    can_tx_data[1] = motor5 & 0xFF;
    can_tx_data[2] = motor6 >> 8;
    can_tx_data[3] = motor6 & 0xff;
    can_tx_data[4] = motor7 >> 8;
    can_tx_data[5] = motor7 & 0xFF;
    can_tx_data[6] = motor8 >> 8;
    can_tx_data[7] = motor8 & 0xFF;

    HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data, &send_mail_box);
}
void CAN_TX_CAN2_0x1FE(int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8)
{
    uint32_t send_mail_box;

    can_tx_message.StdId = 0x1FE;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_data[0] = motor5 >> 8;
    can_tx_data[1] = motor5 & 0xFF;
    can_tx_data[2] = motor6 >> 8;
    can_tx_data[3] = motor6 & 0xff;
    can_tx_data[4] = motor7 >> 8;
    can_tx_data[5] = motor7 & 0xFF;
    can_tx_data[6] = motor8 >> 8;
    can_tx_data[7] = motor8 & 0xFF;

    HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data, &send_mail_box);
}
void CAN_TX_CAN1_0x200(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;

    can_tx_message.StdId = 0x200;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_data[0] = motor1 >> 8;
    can_tx_data[1] = motor1 & 0xFF;
    can_tx_data[2] = motor2 >> 8;
    can_tx_data[3] = motor2 & 0xff;
    can_tx_data[4] = motor3 >> 8;
    can_tx_data[5] = motor3 & 0xFF;
    can_tx_data[6] = motor4 >> 8;
    can_tx_data[7] = motor4 & 0xFF;

    HAL_CAN_AddTxMessage(&hcan1 , &can_tx_message , can_tx_data , &send_mail_box);
}

void CAN_TX_CAN1_0x1FF(int16_t motor5, int16_t motor6, int16_t motor7, int16_t motor8)
{
    uint32_t send_mail_box;

    can_tx_message.StdId = 0x1FF;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;

    can_tx_data[0] = motor5 >> 8;
    can_tx_data[1] = motor5 & 0xFF;
    can_tx_data[2] = motor6 >> 8;
    can_tx_data[3] = motor6 & 0xff;
    can_tx_data[4] = motor7 >> 8;
    can_tx_data[5] = motor7 & 0xFF;
    can_tx_data[6] = motor8 >> 8;
    can_tx_data[7] = motor8 & 0xFF;

    HAL_CAN_AddTxMessage(&hcan1 , &can_tx_message , can_tx_data , &send_mail_box);
}

void CAN_TX_CAN2_0x2FF(int16_t morot5, int16_t motor6, int16_t motor7)
{
    CAN_TxHeaderTypeDef can_tx_message;
	uint8_t can_tx_data[8]={0};
	uint32_t temp=0;
    
    can_tx_message.IDE = CAN_ID_STD;
	can_tx_message.StdId = 0x2FF;
	can_tx_message.RTR = CAN_RTR_DATA;
	can_tx_message.DLC = 0x08;
    
    can_tx_message.TransmitGlobalTime=DISABLE;
	can_tx_data[0] = morot5 >> 8;
	can_tx_data[1] = morot5 & 0xFF;
	can_tx_data[2] = motor6 >> 8;
	can_tx_data[3] = motor6 & 0xFF;
	can_tx_data[4] = motor7 >> 8;
	can_tx_data[5] = motor7 & 0xFF;
	can_tx_data[6] = 0;
	can_tx_data[7] = 0;
    
    HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data, &temp);	
}

/**
  * @name   CAN_TX_CAN2_0x100
  * @brief  ��̨ͨ�����ͨ��(CAN2)����̷��Ϳ���״̬
  * @call   External
  * @param  NULL
  * @RetVal NULL
  */
void CAN_TX_CAN2_0x100(void)
{
    CAN_TxHeaderTypeDef can_tx_message;
	uint8_t can_tx_data[8]={0};
	uint32_t temp=0;
    int32_t liYaw;
    float YawCnt = 0.0;
    
    can_tx_message.IDE   = CAN_ID_STD;
	can_tx_message.StdId = 0x100;
	can_tx_message.RTR   = CAN_RTR_DATA;
	can_tx_message.DLC   = 0x08;
    
    Msg0x100_union Msg0x100 = {0};
    
    Msg0x100.Msg0x100_struct.CtrlWay            = hCtrl.CtrlWay;
    Msg0x100.Msg0x100_struct.SpinSwitch         = hCtrl.SpinSwitch;
    Msg0x100.Msg0x100_struct.VisionSwitch       = hCtrl.VisionSwitch;
    Msg0x100.Msg0x100_struct.VisionMode         = hCtrl.VisionMode;
    Msg0x100.Msg0x100_struct.UIreflashFlag      = hCtrl.UIreflashFLag;
    Msg0x100.Msg0x100_struct.PickStatus         = LaunchCtrlHandle.PickStatus;
    Msg0x100.Msg0x100_struct.Pitch              = (icmData.pitch_mahony * 100);
    Msg0x100.Msg0x100_struct.SnipeSwitch        = hCtrl.SnipeSwitch;
    Msg0x100.Msg0x100_struct.ImageTransPosition = GimbalCtrlHandle.ImageTrans_State;
    Msg0x100.Msg0x100_struct.VisionDistance     = (uint8_t)(VisionData.Distance * 10);
    Msg0x100.Msg0x100_struct.SteerReset_flag    = hCtrl.SteerReset_flag;
    Msg0x100.Msg0x100_struct.SteerCross         = hCtrl.SteerCross;
	Msg0x100.Msg0x100_struct.High_Choose        = hCtrl.Choose;
	Msg0x100.Msg0x100_struct.lob_shot         	= GimbalCtrlHandle.lob_shot;
	
	
    
    Msg0x100.Msg0x100_struct.Yaw                = (icmData.yaw * 100);
    
    if(ABS(motor_data.Launch_Fric_Left.speed) > 2500)
    {
        Msg0x100.Msg0x100_struct.FricStatus = 1;
    }
    else
    {
        Msg0x100.Msg0x100_struct.FricStatus = 0;
    }
    
    if(hCtrl.Head_set_flag == 1)
    {
        Msg0x100.Msg0x100_struct.Head_set_RX = 1;
        GimbalCtrlHandle.Yaw_EncTarget = motor_data.Gimbal_Yaw.position;
        ChassisCtrlHandle.YawAxis_Zero = motor_data.Gimbal_Yaw.position;
        hCtrl.Head_set_flag = 0;
    }   
    else
    {
        Msg0x100.Msg0x100_struct.Head_set_RX = 0;
    }   
    Msg0x100.Msg0x100_struct.SuperPowerSwitch = hCtrl.SuperPowerSwitch;

	
    can_tx_data[0] = Msg0x100.u8arr[0];
	can_tx_data[1] = Msg0x100.u8arr[1];
	can_tx_data[2] = Msg0x100.u8arr[2];
	can_tx_data[3] = Msg0x100.u8arr[3];
	can_tx_data[4] = Msg0x100.u8arr[4];
	can_tx_data[5] = Msg0x100.u8arr[5];
	can_tx_data[6] = Msg0x100.u8arr[6];
	can_tx_data[7] = Msg0x100.u8arr[7];
    
	HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data, &temp);
}




/**
  * @name   CAN_TX_CAN2_0x101
  * @brief  ��̨ͨ�����ͨ��(CAN2)����̷����˶�ָ��
  * @call   External
  * @param  Vx                  X����ٶ�
  * @param  Vy                  Y����ٶ�
  * @param  w                   ���ٶ�
  * @param  SuperPowerSwitch    ���翪�ر�־
  * @RetVal NULL
  */
void CAN_TX_CAN2_0x101(void)
{
    CAN_TxHeaderTypeDef can_tx_message;
	uint8_t can_tx_data[8]={0};
	uint32_t temp=0;
	float PitchTarget = 0;
    
    can_tx_message.IDE   = CAN_ID_STD;
	can_tx_message.StdId = 0x101;
	can_tx_message.RTR   = CAN_RTR_DATA;
	can_tx_message.DLC   = 0x08;
    
    int16_t tmp;
    
    tmp = -ChassisCtrlHandle.Motion_Chassis.Vx;
    can_tx_data[0] = tmp >> 8;
	can_tx_data[1] = tmp & 0xFF;
    
    tmp = -ChassisCtrlHandle.Motion_Chassis.Vy;
	can_tx_data[2] = tmp >> 8;
	can_tx_data[3] = tmp & 0xFF;
    
    tmp = ChassisCtrlHandle.Motion_Chassis.Omega;
	can_tx_data[4] = tmp >> 8;
	can_tx_data[5] = tmp & 0xFF;
   
    if (hCtrl.VisionMode != VisionMode_Base_LED || hCtrl.VisionSwitch == Vision_OFF)
	{
		PitchTarget = 0;
	}
	else
	{
		PitchTarget = VisionData.PitchTarget * 
		100;
	}
	
    tmp = PitchTarget;
	can_tx_data[6] = tmp >> 8;
	can_tx_data[7] = tmp & 0xFF;
    
	HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data,&temp);
}


/**
  * @name   CAN_TX_CAN2_0x102
  * @brief  ��̨ͨ�����ͨ��(CAN2)����̷��Ϳ���״̬
  * @call   External
  * @param  NULL
  * @RetVal NULL
  */
void CAN_TX_CAN2_0x102(void)
{
    CAN_TxHeaderTypeDef can_tx_message;
	uint8_t can_tx_data[8]={0};
	uint32_t temp=0;
    
    can_tx_message.IDE   = CAN_ID_STD;
	can_tx_message.StdId = 0x102;
	can_tx_message.RTR   = CAN_RTR_DATA;
	can_tx_message.DLC   = 0x08;
    
    Msg0x102_union Msg0x102 = {0};
    
    Msg0x102.Msg0x102_struct.Ex_Pitch        = (GimbalCtrlHandle.Pitch_AngTarget * 100);
    Msg0x102.Msg0x102_struct.Ex_Yaw          = (GimbalCtrlHandle.Yaw_AngTarget * 100);
    Msg0x102.Msg0x102_struct.picture_delta_x = VisionData.picture_delta_x * 100;
	Msg0x102.Msg0x102_struct.picture_delta_y = VisionData.picture_delta_y * 100;
	
    can_tx_data[0] = Msg0x102.u8arr[0];
	can_tx_data[1] = Msg0x102.u8arr[1];
	can_tx_data[2] = Msg0x102.u8arr[2];
	can_tx_data[3] = Msg0x102.u8arr[3];
	can_tx_data[4] = Msg0x102.u8arr[4];
	can_tx_data[5] = Msg0x102.u8arr[5];
	can_tx_data[6] = Msg0x102.u8arr[6];
	can_tx_data[7] = Msg0x102.u8arr[7];

	HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data,&temp);
}


/**
  * @name   CAN_TX_CAN2_VideoChunk_0x300
  * @brief  云台 → 底盘视频块分片. 每帧载 1B seq + 7B 视频字节, 43 帧拼一个 300B 块.
  * @param  seq        包内分片序号 (0..42)
  * @param  payload7   7 字节视频数据 (最后一片只用 6B, 高位置 0)
  */
void CAN_TX_CAN2_VideoChunk_0x300(uint8_t seq, const uint8_t* payload7)
{
    CAN_TxHeaderTypeDef can_tx_message;
    uint8_t can_tx_data[8] = {0};
    uint32_t temp = 0;

    can_tx_message.IDE   = CAN_ID_STD;
    can_tx_message.StdId = 0x300;
    can_tx_message.RTR   = CAN_RTR_DATA;
    can_tx_message.DLC   = 0x08;

    can_tx_data[0] = seq;
    can_tx_data[1] = payload7[0];
    can_tx_data[2] = payload7[1];
    can_tx_data[3] = payload7[2];
    can_tx_data[4] = payload7[3];
    can_tx_data[5] = payload7[4];
    can_tx_data[6] = payload7[5];
    can_tx_data[7] = payload7[6];

    // 等到有空闲 mailbox (CAN2 有 3 个 mailbox, 突发 43 帧时需要等)
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0) { ; }
    HAL_CAN_AddTxMessage(&hcan2, &can_tx_message, can_tx_data, &temp);
}


/* USER CODE END 1 */
