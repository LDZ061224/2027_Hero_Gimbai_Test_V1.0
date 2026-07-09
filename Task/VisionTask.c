#include "VisionTask.h"

static void MasterPC_send(UART_HandleTypeDef *huart);
static void VOFA_JustFloat(UART_HandleTypeDef *huart);

void VisionTask(void const * argument)
{
    portTickType currentTime;
	currentTime = xTaskGetTickCount();//当前系统时间

    uint8_t UsartSendCount = 0;
	
    while(1)
    {
		
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
		
       if (UsartSendCount++ % 2 == 0)
	   {
			 // 获取时间
			HAL_RTC_GetTime(&hrtc, &RTCtime, RTC_FORMAT_BIN);
			HAL_RTC_GetDate(&hrtc, &RTCdate, RTC_FORMAT_BIN);
			Vision_Upload();
		
			if(Device_GetState(DeviceID_VisionNUC) == DeviceState_Offline)
			{
				VisionData.PitchTarget        = 0;
				VisionData.AngTarget          = 0;
				VisionData.Distance        = 0;
				VisionData.FireFlag        = 0;
				VisionData.IdentifyFlag    = 0;
			}			
	   }
	   else
	   {
		    VOFA_JustFloat(&huart4);//串口3

	   }
        
        vTaskDelayUntil(&currentTime, 5);
    }
    
}

static void VOFA_JustFloat(UART_HandleTypeDef *huart)
{
    float data[VOFA_JustFloat_index] = {0.0};
    const uint8_t end[4] = {0x00, 0x00, 0x80, 0x7f};
    
	// 发射
//    data[0] = LaunchCtrlHandle.ShootStatus;//motor_pid.Yaw_Omega.set;
//    data[1] = motor_data.Launch_Pick.speedTarget;//motor_pid.Yaw_Omega.pOut;
//    data[2] = LaunchCtrlHandle.PickStatus;//motor_pid.Yaw_Omega.iOut;
//    data[3] = LaunchCtrlHandle.Load_on;//motor_pid.Yaw_Omega.dOut;
//    data[4] = motor_data.Launch_Push.sumPosition;//motor_pid.Yaw_Omega.out;
//    
//    data[5] = LaunchCtrlHandle.TriggerState[0];//icmData.gz;
//    data[6] = motor_pid.Launch_Pick_speed.out;//motor_data.Launch_Push.speedTarget;//icmData.yaw_mahony;
//    
//    data[7] = motor_data.Launch_Pick.sumPositionLast;//motor_pid.Pitch_Angle.set;
//    data[8] = motor_data.Launch_Pick.sumPosition;//tor_pid.Pitch_Angle.pOut;
//    data[9] = motor_data.Launch_Push.positionTarget;//motor_pid.Pitch_Angle.iOut;
	
	
	// 下台阶测试
//    data[0] = (Device_GetState(DeviceID_Motor_ImageTrans) == DeviceState_Online);
//    data[0] = motor_data.Gimbal_ImageTrans.sumPosition;
//    data[1] = motor_data.Gimbal_ImageTrans.position;
//    data[2] = motor_data.Gimbal_ImageTrans.positionTarget;
//    data[3] = GimbalCtrlHandle.ImageTrans_PositionZero;//motor_pid.ImageTrans_position.out;
//    data[4] = motor_pid.ImageTrans_speed.out;
	
	// 绿灯
//	data[0] = GimbalCtrlHandle.Pitch_EncTarget;//VisionData.YawErr;//VisionData.IdentifyFlag;//GimbalCtrlHandle.Radar_Pitch_AngTarget;//GimbalCtrlHandle.Record_First;
//    data[1] = hCtrl.SnipeSwitch;//GimbalCtrlHandle.Record_First;//GimbalCtrlHandle.Pitch_AngTarget;//GimbalCtrlHandle.Yaw_AngTarget;
//    data[2] = motor_data.Gimbal_Pitch.sumPosition;//.Yaw_EncTarget;//hCtrl.VisionMode;//icmData.pitch_mahony;//icmData.yaw;
//    data[3] = VisionData.PitchErr;
//    data[4] = GimbalCtrlHandle.Pitch_AngTarget;//icmData.yaw;
//	data[5] = GimbalCtrlHandle.Yaw_AngTarget;
//    data[6] = hCtrl.Yaw_Err_Truth;//.Pitch_OmeTarget;
//	data[7] = motor_data.Gimbal_Pitch.sumPosition;
	
//	// 角度环的Pitch
//	data[0] = GimbalCtrlHandle.ImageTrans_EncTarget;//GimbalCtrlHandle.Pitch_EncTarget;
//    data[1] = motor_data.Gimbal_ImageTrans.position;
//    data[2] = VisionData.YawErr;
//    data[3] = VisionData.PitchErr;
//	data[4] = GimbalCtrlHandle.Pitch_AngTarget;
//    data[5] = icmData.pitch_mahony;
//    data[6] = GimbalCtrlHandle.Yaw_AngTarget;;
//    data[7] = icmData.yaw;
//    data[8] = GimbalCtrlHandle.Pitch_EncTarget_Zero_Ang;//GimbalCtrlHandle.PitchPidOut;
//	data[9] = GimbalCtrlHandle.Record_Pitch_No_Output;      
	
	// 图传
//	data[0] = motor_data.Gimbal_ImageTrans.sumPosition;
//    data[1] = motor_data.Gimbal_ImageTrans.positionTarget;
//	data[2] = motor_data.Launch_Sight.positionTarget;
//    data[3] = motor_data.Launch_Sight.sumPosition;
//	data[0] = icmData.pitch_mahony;//LaunchCtrlHandle.ShootStatus;//motor_pid.Yaw_Omega.set;
//    data[1] =  motor_data.Launch_Fric_Left.speed;//GimbalCtrlHandle.PitchPidOut; //motor_data.Launch_Fric_Left.speed;//motor_data.Launch_Pick.speedTarget;//motor_pid.Yaw_Omega.pOut;
//    data[2] = motor_data.Launch_Fric_Right.speed;//LaunchCtrlHandle.PickStatus;//motor_pid.Yaw_Omega.iOut;
//    data[3] = motor_data.Launch_Fric_Up.speed;//LaunchCtrlHandle.Load_on;//motor_pid.Yaw_Omega.dOut;
//    data[4] = motor_data.Launch_Fric_Down.speed;//LaunchCtrlHandle.Sight_PidOut;
//	data[5] = motor_data.Gimbal_Pitch.positionTarget;//motor_pid.ImageTrans_speed.out;
	
	
	// 位置环的Pitch Yaw
//	data[0] = motor_data.Gimbal_ImageTrans.sumPosition;
//    data[1] = motor_data.Gimbal_ImageTrans.positionTarget;
//	data[2] = motor_data.Gimbal_ImageTrans.speedTarget;
//    data[3] = motor_data.Gimbal_ImageTrans.speed;
//    data[4] = motor_pid.ImageTrans_speed.out;
//    data[5] = motor_data.Gimbal_Pitch.positionTarget;
//    data[6] = icmData.yaw;
//    data[7] = icmData.pitch_mahony;
	
//    data[13] = motor_pid.Yaw_Angle.iOut;
//    data[14] = motor_pid.Yaw_Angle.dOut;
//    data[15] = motor_pid.Yaw_Angle.out;

//    data[0] = VisionData.PitchErr;
//    data[1] = VisionData.YawErr;
//    data[2] = VisionData.IdentifyFlag;
//    data[3] = VisionData.FireFlag;
//    data[4] = VisionData.IdentifyFlag;
////    
//    data[11] = motor_pid.Yaw_speed.set;
//    data[12] = motor_pid.Yaw_speed.pOut;
//    data[13] = motor_pid.Yaw_speed.iOut;
//    data[14] = motor_pid.Yaw_speed.dOut;
//    data[15] = motor_pid.Yaw_speed.out;

//    data[0] = motor_pid.Yaw_speed.set;
//    data[1] = motor_pid.Yaw_speed.pOut;
//    data[2] = motor_pid.Yaw_speed.iOut;
//    data[3] = motor_pid.Yaw_speed.dOut;
//    data[4] = motor_pid.Yaw_speed.out;
//	
//	data[5] = motor_pid.Yaw_position.set;
//    data[6] = motor_pid.Yaw_position.pOut;
//    data[7] = motor_pid.Yaw_position.iOut;
//    data[8] = motor_pid.Yaw_position.dOut;
//    data[9] = motor_pid.Yaw_position.out;
////    
//    data[10] = motor_data.Gimbal_Yaw.positionTarget;
//    data[11] = motor_data.Gimbal_Yaw.sumPosition;
//	
//	data[12] = GimbalCtrlHandle.Yaw_SpdTarget;
//    data[13] = icmData.gz;

//	data[0] = motor_data.Launch_Push.positionTarget;
//    data[1] = motor_data.Launch_Push.sumPosition;
//    data[2] = LaunchCtrlHandle.Push_PositionEnd;//motor_pid.Launch_Pick_position.out;
//    data[3] = LaunchCtrlHandle.Push_PositionZero;//motor_data.Launch_Pick.speedTarget;
//    data[4] = motor_data.Launch_Pick.speed;
//    data[5] = motor_pid.Launch_Pick_speed.out;
//    data[6] = motor_data.Launch_Fric_Left.speed;
//    data[7] = motor_data.Launch_Fric_Right.speed;

//	data[0] = motor_pid.Yaw_Angle.set;
//    data[1] = motor_pid.Yaw_Angle.pOut;
//    data[2] = motor_pid.Yaw_Angle.iOut;
//    data[3] = motor_pid.Yaw_Angle.dOut;
//    data[4] = motor_pid.Yaw_Angle.out;
//	
//	data[5] = motor_pid.Yaw_Omega.set;
//    data[6] = motor_pid.Yaw_Omega.pOut;
//    data[7] = motor_pid.Yaw_Omega.iOut;
//    data[8] = motor_pid.Yaw_Omega.dOut;
//    data[9] = motor_pid.Yaw_Omega.out;
//    
//    data[10] = GimbalCtrlHandle.Yaw_AngTarget;
//    data[11] = icmData.yaw;

//    data[12] = GimbalCtrlHandle.Yaw_OmeTarget;
//    data[13] = icmData.gz;
//    data[15] = motor_pid.Launch_Push_speed.out;
//    data[0] = motor_pid.Launch_Pick_speed.set;
//    data[1] = motor_pid.Launch_Pick_speed.pOut;
//    data[2] = motor_pid.Launch_Pick_speed.iOut;
//    data[3] = motor_pid.Launch_Pick_speed.dOut;
//    data[4] = motor_pid.Launch_Pick_speed.out;
//    
//    data[11] = motor_pid.Launch_Pick_speed.set;
//    data[12] = motor_pid.Launch_Pick_speed.pOut;
//    data[13] = motor_pid.Launch_Pick_speed.iOut;
//    data[14] = motor_pid.Launch_Pick_speed.dOut;
//    data[15] = motor_pid.Launch_Pick_speed.out;

//      data[0] = LaunchCtrlHandle.shooter_id1_42mm_cooling_limit;
//      data[1] = LaunchCtrlHandle.shooter_id1_42mm_cooling_rate;
//      data[2] = LaunchCtrlHandle.shooter_heat_42;
//      data[3] = LaunchCtrlHandle.ShootStatus;
//      data[4] = motor_pid.Launch_Push_speed.out;
//      data[5] = LaunchCtrlHandle.shooter_heat_delay_or_not;
//      data[6] = LaunchCtrlHandle.shooter_heat_42_ahead;
//      data[7] = LaunchCtrlHandle.shooter_heat_42_last;
//      
//      data[8] = ChassisCtrlHandle.Motion_Gimbal.Vx;
//      data[9] = ChassisCtrlHandle.Motion_Gimbal.Vy;
//      data[10] = ChassisCtrlHandle.Motion_Gimbal.Omega;
//      data[11] = ChassisCtrlHandle.Motion_Chassis.Vx;
//      data[12] = ChassisCtrlHandle.Motion_Chassis.Vy;
//      data[13] = ChassisCtrlHandle.Motion_Chassis.Omega;
    
//    data[5] = motor_data.Gimbal_ImageTrans.sumPosition;
//    data[6] = motor_data.Gimbal_ImageTrans.positionTarget;
//    
//    data[0] = motor_pid.ImageTrans_position.set;
//    data[1] = motor_pid.ImageTrans_position.pOut;
//    data[2] = motor_pid.ImageTrans_position.iOut;
//    data[3] = motor_pid.ImageTrans_position.dOut;
//    data[4] = motor_pid.ImageTrans_position.out;
//    
//    data[11] = motor_pid.ImageTrans_speed.set;
//    data[12] = motor_pid.ImageTrans_speed.pOut;
//    data[13] = motor_pid.ImageTrans_speed.iOut;
//    data[14] = motor_pid.ImageTrans_speed.dOut;
//    data[15] = motor_pid.ImageTrans_speed.out;

//    data[11] = motor_pid.Launch_Push_speed.set;
//    data[12] = motor_pid.Launch_Push_speed.pOut;
//    data[13] = motor_pid.Launch_Push_speed.iOut;
//    data[14] = motor_pid.Launch_Push_speed.dOut;
//    data[15] = motor_pid.Launch_Push_speed.out;
    
//    data[16] = DeviceList[2].HealthValue;
//    data[17] = DeviceList[2].DeviceID;
    
//    data[5] = icmData.gy;
//    data[6] = icmData.pitch_mahony;

//    data[5] = motor_pid.Yaw_Angle.kp;
//    data[6] = GimbalCtrlHandle.YawPidOut;
//    data[7] = icmData.gz;
//    data[8] = icmData.yaw;

//    data[5] = motor_data.Launch_Push.position;
//    data[6] = motor_data.Launch_Push.speed;

//    data[0] = 0;
    
//    data[9] = VisionData.PitchErr;
//    data[10] = VisionData.YawErr;
//    
//    data[9] = motor_data.Gimbal_Yaw.sumPosition;
//    data[10] = motor_data.Gimbal_Yaw.speed;

//    data[5] = motor_data.Launch_Pick.speed;
//    data[6] = plus[1];

//    data[7] = icmData.pitch_mahony;
//    data[8] = icmData.gy;
//    
//    data[9] = LaunchCtrlHandle.ShootStatus;
//    data[10] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);;
//    data[11] = LaunchCtrlHandle.TriggerState[0];
//    data[2[ = 
//    data[2] = icmData.gz;
//    data[3] = GimbalCtrlHandle.Pitch_OmeTarget;
//		
//    data[4] = motor_data.Launch_Fric_Up.speedTarget;
//    data[5] = motor_data.Launch_Fric_Up.speed;
//    data[6] = motor_data.Launch_Fric_Down.speedTarget;
//    data[7] = motor_data.Launch_Fric_Down.speed;
//    
//    data[8] = icmData.gy;
//    
//    data[9] = VisionData.PitchErr;
//    data[10] = VisionData.YawErr;
//    data[11] = VisionData.Distance;
//    data[12] = VisionData.FireFlag;
//    data[13] = VisionData.IdentifyFlag;

//    data[0] = icmData.gz;
//    data[1] = icmData.yaw;
//    data[2] = motor_data.Gimbal_Yaw.speedTarget;
//    data[3] = motor_data.Gimbal_Yaw.speed;
		
//    data[4] = motor_data.Gimbal_Yaw.positionTarget;
//    data[5] = motor_data.Gimbal_Yaw.position;
//    data[6] = motor_pid.Yaw_position.out;
//    data[7] = motor_pid.Yaw_speed.out;
		
//    data[8] = motor_data.Launch_Push.positionTarget;
//    data[9] = motor_data.Launch_Push.sumPosition;
//		
//    data[10] = motor_data.Launch_Push.speedTarget;
//    data[11] = motor_data.Launch_Push.speed;

//    data[16] = LaunchCtrlHandle.shooter_heat_42;
//    data[17] = motor_data.Launch_Push.sumPosition;    

//    data[16] = GimbalCtrlHandle.PitchPidOut;
//    data[16] = ChassisCtrlHandle.ChassisYaw;
//    data[17] = motor_pid.chassis_follow_gimbal.err3[0];
		
			
	// 
    data[0] = motor_data.Launch_Push.speedTarget;
    data[1] = motor_data.Launch_Push.speed;
    data[2] = motor_pid.Launch_Push_speed.out;
//    data[2] = motor_data.Gimbal_ImageTrans.positionTarget;
//    data[3] = GimbalCtrlHandle.ImageTrans_PositionZero;//motor_pid.ImageTrans_position.out;
//    data[4] = motor_pid.ImageTrans_speed.out;
		
    Usart_SendArr(huart, (uint8_t*)data, sizeof(float) * VOFA_JustFloat_index);

    Usart_SendArr(huart, (uint8_t*)end, 4);
}

static void MasterPC_send(UART_HandleTypeDef *huart)
{
    signed int SendData_Temp = 0;
    unsigned char SendData_Temp_High,SendData_Temp_Low;

    Usart_SendByte(huart,0xFF);
    Usart_SendByte(huart,0x00);

    //曲线1
//    SendData_Temp = (signed int)PID_body_Omega.pOut;
    SendData_Temp_High = SendData_Temp >> 8;
    SendData_Temp_Low = SendData_Temp & 0xff;
    Usart_SendByte(huart,SendData_Temp_Low);
    Usart_SendByte(huart,SendData_Temp_High);

    //曲线2
//    SendData_Temp = (signed int)PID_body_Omega.iOut;
    SendData_Temp_High = SendData_Temp >> 8;
    SendData_Temp_Low = SendData_Temp & 0xff;
    Usart_SendByte(huart,SendData_Temp_Low);
    Usart_SendByte(huart,SendData_Temp_High);

    //曲线3
//    SendData_Temp = (signed int)PID_body_Angle.pOut;
    SendData_Temp_High = SendData_Temp >> 8;
    SendData_Temp_Low = SendData_Temp & 0xff;
    Usart_SendByte(huart,SendData_Temp_Low);
    Usart_SendByte(huart,SendData_Temp_High);

    //曲线4
//    SendData_Temp = (signed int)PID_body_Angle.iOut;
    SendData_Temp_High = SendData_Temp >> 8;
    SendData_Temp_Low = SendData_Temp & 0xff;
    Usart_SendByte(huart,SendData_Temp_Low);
    Usart_SendByte(huart,SendData_Temp_High);

    //曲线5
//    SendData_Temp = (signed int)PID_body_Angle.dOut;
    SendData_Temp_High = SendData_Temp >> 8;
    SendData_Temp_Low = SendData_Temp & 0xff;
    Usart_SendByte(huart,SendData_Temp_Low);
    Usart_SendByte(huart,SendData_Temp_High);

    Usart_SendByte(huart,0xAA);
    Usart_SendByte(huart,0x55);
}
