#include "debugTask.h"

float Image_PidOut = 0;
float Yaw_PidOut = 0;



void debugTask(void const * argument)
{
    portTickType currentTime;
	currentTime = xTaskGetTickCount();//当前系统时间
	static uint8_t CanSentCount = 0;

    
    while(1)
    {
		 // ==== can发送 ==== //
        
        // 发送扭矩电流
        
		CAN_TX_CAN1_0x200(LaunchCtrlHandle.PushPidOut, motor_pid.Launch_Fric_Up_speed.out, motor_pid.Launch_Fric_Down_speed.out, 0);//四摩擦轮
//        CAN_TX_CAN1_0x1FF(LaunchCtrlHandle.PushPidOut, LaunchCtrlHandle.Sight_PidOut, 0, 0);//推杆,Pitch       
    

        // 通过板间通信向底盘发送指令
        switch(CanSentCount)
        {
            case 0:
			{
				CAN_TX_CAN2_0x1FF(0, GimbalCtrlHandle.PitchPidOut, LaunchCtrlHandle.PickPidOut, 0);
                CAN_TX_CAN2_0x100();    break;
			}
            case 1:
			{
				CAN_TX_CAN2_0x101();    

				if(GimbalCtrlHandle.DM_ctrl_Yaw == 0)
				{
					disable_motor_mode(&hcan2, 0x00A, 0);//失能
				}
				else if(GimbalCtrlHandle.DM_ctrl_Yaw == 1)
				{
					diserr_motor_mode(&hcan2, 0x00A, 0);//清除错误
					GimbalCtrlHandle.DM_ctrl_Yaw = 2;
				}
				else if(GimbalCtrlHandle.DM_ctrl_Yaw == 2 || motor_data.Gimbal_Yaw.err == 0)
				{
					enable_motor_mode(&hcan2, 0x00A, 0);//使能
					GimbalCtrlHandle.DM_ctrl_Yaw = 3;
				}
				else if(GimbalCtrlHandle.DM_ctrl_Yaw == 3)
				{
					Yaw_PidOut = GimbalCtrlHandle.YawPidOut * 0.0002;
					mit_ctrl_4310(&hcan2, 0x00A, 0, 0, 0, 0, Yaw_PidOut);
				}				
				else
				{
					GimbalCtrlHandle.DM_ctrl_Yaw = 0;
					disable_motor_mode(&hcan2, 0x00A, 0);//失能
				}
				
				break;
			}
			case 2:
                CAN_TX_CAN2_0x102();    break;
        }
		
		for(int i = 0; i <= 20; i++)   //3200->0.5ms
		{
			for(int j = 0; j <= 100; j++)
			{
				;
			}
		}
        
		if(GimbalCtrlHandle.DM_ctrl_Image == 0)
		{
			disable_motor_mode(&hcan2, 0x008, 0);//失能
		}
		else if(GimbalCtrlHandle.DM_ctrl_Image == 1)
		{
			diserr_motor_mode(&hcan2, 0x008, 0);//清除错误
			GimbalCtrlHandle.DM_ctrl_Image = 2;
		}
		else if(GimbalCtrlHandle.DM_ctrl_Image == 2 || motor_data.Gimbal_ImageTrans.err == 0)
		{
			enable_motor_mode(&hcan2, 0x008, 0);//使能
			GimbalCtrlHandle.DM_ctrl_Image = 3;
		}
		else if(GimbalCtrlHandle.DM_ctrl_Image == 3)
		{
			Image_PidOut = GimbalCtrlHandle.ImageTrans_PidOut * 0.0002;
			mit_ctrl_4310(&hcan2, 0x008, 0, 0, 0, 0, Image_PidOut);
		}				
		else
		{
			GimbalCtrlHandle.DM_ctrl_Image = 0;
			disable_motor_mode(&hcan2, 0x008, 0);//失能
		}
		
        CanSentCount += 1;
        
        if(CanSentCount > 2)
        {
            CanSentCount = 0;
        }   
		

             
        vTaskDelayUntil(&currentTime,2);
    }
    
}

