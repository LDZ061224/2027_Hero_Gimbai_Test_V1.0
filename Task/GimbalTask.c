#include "GimbalTask.h"
#include "Launch.h"
#include "rc_SBUS.h"

//#include "Gimbal.h" 
//#include "can.h"
/* ============ 全局变量声明 ============= */

/* ============ 局部变量声明 ============= */
//float Image_PidOut = 0;
//float Yaw_PidOut = 0;
/* ============ 内部函数声明 ============= */


/* ============ 函数定义 ================= */
void GimbalTask(void const * argument)
{
    portTickType currentTime;
	currentTime = xTaskGetTickCount();//当前系统时间
    
    uint8_t CanSentCount = 0;
    uint8_t Pin_C5 = 0,Pin_C5_Last = 0;
// 	static uint16_t Launch_Count = 0;
	
    // 对云台及发射机构进行初始化
    // 先初始化云台
    
//    osDelay(100);
//    GimbalCtrlHandleInit(&GimbalCtrlHandle);
//    Gimbal_AutoHome();
    
    
    // 后初始化发射
    LaunchCtrlHandleInit(&LaunchCtrlHandle);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);  // 启动编码器
	Launch_AutoHome();//推杆标零 和 炮膛清空
    
//    ChassisInit();
    hCtrl.SteerReset_flag = 1;
    
    while(1)
    {
     
        // 云台控制
//        GimbalCtrl();      

// bench-test: original Launch_Shoot() firing path disabled; Launch_TestCtrl() drives push + up/down friction
#if 0
		if (Launch_Count < 801)
		{
			Launch_Count++;
		}
        
        // 判断是否发射
        if(   1    && Launch_Count > 800
           && (   (CtrlWay_RC   == hCtrl.CtrlWay && RC_SW_UP == rc_ctrl.rc.SW_R) 
			   || (CtrlWay_RC == hCtrl.CtrlWay && LaunchCtrlHandle.Load_on == 1 && RC_SW_UP == rc_ctrl.rc.SW_R) \
               || (CtrlWay_MK   == hCtrl.CtrlWay && KeyState_SinglePressed == Key_GetState_KeyID(Mouse_Left)) \								
		       || (CtrlWay_Auto == hCtrl.CtrlWay && ((VisionData.FireFlag == 1 && (hCtrl.VisionMode == VisionMode_Tower || hCtrl.VisionMode == VisionMode_Base_Armor)) || hCtrl.VisionMode == VisionMode_Base_LED) && RC_SW_UP == rc_ctrl.rc.SW_R)  \
               || (CtrlWay_MK   == hCtrl.CtrlWay && hCtrl.VisionSwitch == Vision_ON && VisionData.FireFlag == 1 && KeyState_Pressed == Key_GetRealState_KeyID(Mouse_Left))			// 开瞄开火置一
			   || (CtrlWay_MK   == hCtrl.CtrlWay && hCtrl.SnipeSwitch > 1 
			   && (hCtrl.VisionMode != VisionMode_Tower || (hCtrl.VisionMode == VisionMode_Tower && hCtrl.SnipeSwitch != SnipeSwitch_ON_Vision && VisionData.FireFlag == 1)) && KeyState_Pressed == Key_GetRealState_KeyID(Mouse_Left))
			   || (CtrlWay_Auto == hCtrl.CtrlWay && RC_SW_UP == rc_ctrl.rc.SW_R)//   
              )
          ) 
        {
            if(Launch_Shoot())
            {
				Launch_Count = 0;
                if(GimbalCtrlHandle.Yaw_CtrlMode[0] == CtrlMode_angle)
                {
//                  GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
                    PID_cleardata(&motor_pid.Yaw_Angle);
                    PID_cleardata(&motor_pid.Yaw_Omega);
                }
                else if(GimbalCtrlHandle.Yaw_CtrlMode[0] == CtrlMode_position)
                {
//                  GimbalCtrlHandle.Yaw_EncTarget = motor_data.Gimbal_Yaw.sumPosition;
                    PID_cleardata(&motor_pid.Yaw_position);
                    PID_cleardata(&motor_pid.Yaw_speed);  
                }
            }
        }	
#endif
        ShootLock = ((ShootLock - 1) <= 0) ? 0 : (ShootLock - 1);
        
        // 发射机构控制
        Launch_TestCtrl();
        
        // 瞄准镜控制
//        SightCtrl();
        
        //图传电机的位置控制
//        ImageTrans_Ctrl();
        
        // 底盘控制
//        ChassisCtrl();
        
//      	CAN_TX_CAN2_0x1FF(0, GimbalCtrlHandle.PitchPidOut, LaunchCtrlHandle.PickPidOut, 0);

        vTaskDelayUntil(&currentTime,2);
    }
}/* GimbalTask() */




