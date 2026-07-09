#include "Ctrl.h"

/* ============ 全局变量声明 ============= */
CtrlHandle_TypeDef hCtrl = {0};
int usart_flag = 0;

uint8_t PositionChoose = 0;   //图传位置递进
uint8_t plus_2;

/* ============ 局部变量声明 ============= */


/* ============ 内部函数声明 ============= */



/* ============ 函数定义 ================= */
void CtrlHandle_Init(CtrlHandle_TypeDef *CtrlHandle)
{
    CtrlHandle->RobotID                 = RobotID_Blue_1_Hero;//RobotID_Red_1_Hero;//RobotID_Blue_1_Hero
    CtrlHandle->CtrlWay                 = CtrlWay_Safe;
    
    CtrlHandle->icmReadyFlag            = 0;
    
    CtrlHandle->Launch.Fric_Switch      = 0;
    CtrlHandle->Launch.Fric_Level       = Fric_Level1;
    
    CtrlHandle->UIreflashFLag           = 0;
    
    CtrlHandle->VisionMode              = VisionMode_Tower;
	

	CtrlHandle->Choose 					= 0;
}

void CtrlHandle_Update(CtrlHandle_TypeDef *CtrlHandle)
{
	static uint8_t Timeout = 0;
	
	CtrlHandle->VisionSwitch_Last = CtrlHandle->VisionSwitch;
	CtrlHandle->CtrlWay_Last = CtrlHandle->CtrlWay;
    // 判断控制模式
    switch(rc_ctrl.rc.SW_L)
    {
        case RC_SW_DOWN:
            CtrlHandle->CtrlWay = CtrlWay_Safe;
            break;
        case RC_SW_MID:
            CtrlHandle->CtrlWay = CtrlWay_RC;
            break;
        case RC_SW_UP:
        {
//            if(hCtrl.Debug_mode > 1)
//            {
//                CtrlHandle->CtrlWay = CtrlWay_Auto;
//                CtrlHandle->VisionMode = VisionMode_Tower;
//            }
//            else if(hCtrl.Debug_mode == 1)
//            {
//                CtrlHandle->CtrlWay = CtrlWay_Auto;
//                CtrlHandle->VisionMode = VisionMode_AutoAim;
//            }
//            else
//            {
// 

					CtrlHandle->CtrlWay = CtrlWay_MK;
//              CtrlHandle->CtrlWay = CtrlWay_Auto;
//            
            break;        
		}
        default:
            CtrlHandle->CtrlWay = CtrlWay_Safe;
            break;
    }
    
    // 根据控制模式按照不同的条件改变各个标志位
    switch(CtrlHandle->CtrlWay)
    {
        case CtrlWay_Safe:  /* 安全模式 */
        {
            // Vision
            CtrlHandle->VisionSwitch = Vision_OFF;
            
            CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
            CtrlHandle->SpinSwitch          = Spin_OFF;
            CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
            CtrlHandle->SnipeSwitch         = SnipeSwitch_OFF;
         
            // Launch
            CtrlHandle->Launch.Fric_Enable = 0;
            CtrlHandle->Launch.Fric_Switch = 0;
            
            if(RC_SW_MID == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->Chassis_YawSetZeroDir = 1;
                hCtrl.OLEDreflashFLag = 1;
            }
            else
            {
                CtrlHandle->Chassis_YawSetZeroDir = 0;
                hCtrl.OLEDreflashFLag = 0;
            }
            
            CtrlHandle->Gimbal_ChangeDir = 0;
            
            if(hCtrl.Steer_Ready == 1)
            {
                CtrlHandle->SteerReset_flag = 0;
            }
            if(rc_ctrl.rc.SW_R == RC_SW_MID && rc_ctrl.rc.SW_R_Last == RC_SW_DOWN)// && rc_ctrl.rc.s_last[0] != RC_SW_DOWN
            {
                CtrlHandle->SteerReset_flag = 1;
            }
            else
            {
                CtrlHandle->SteerReset_flag = 0;
            }
            //自瞄辅助吊射切换
			if(rc_ctrl.rc.ch[4] > 600)
			{
				GimbalCtrlHandle.lob_shot = 1;
				CtrlHandle->Launch.Fric_Level = Fric_Level2;
			}
			else if(rc_ctrl.rc.ch[4] < -600)
			{
				GimbalCtrlHandle.lob_shot = 0;
				CtrlHandle->Launch.Fric_Level = Fric_Level1;
			}
            

            break;
        }
		case CtrlWay_Auto:  /* 自瞄模式 */
        {
            // Vision
            CtrlHandle->VisionSwitch = Vision_ON;
            
            CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
         
			if(RC_SW_DOWN == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
                CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
            }
            else if(RC_SW_MID == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
                CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
            }
            else if(RC_SW_UP == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
                
                if(hCtrl.SuperPowerSafe == 1)
                {
                    CtrlHandle->SuperPowerSwitch    = SuperPower_ON;
                }
                else
                {
                    CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
                }
            }
                        
            // 小陀螺
            CtrlHandle->SpinSwitch = Spin_OFF;
            if(rc_ctrl.rc.ch[4] > 600)
            {
                CtrlHandle->SpinSwitch = Spin_ON;
            }
            
			if (Timeout > 0)
			{
				Timeout--;
			}
			if(rc_ctrl.rc.ch[4] < -600 && Timeout == 0)
            {
                CtrlHandle->Choose = 1 - CtrlHandle->Choose;
				Timeout = 50;
            }

            // ==== Launch ====
            CtrlHandle->Launch.Fric_Enable = 1;
            
            if(RC_SW_DOWN == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->Launch.Fric_Switch = 0;
            }
            else
            {
                CtrlHandle->Launch.Fric_Switch = 1;
            }
            
			if(GimbalCtrlHandle.Record_Pitch_No_Output == 1)
            {
                GimbalCtrlHandle.Pitch_No_OutPut = 1;
            }            
			else 
			{
				GimbalCtrlHandle.Pitch_No_OutPut = 0;
			}
			
    
            
            break;
        }
        case CtrlWay_RC:    /* 遥控器模式 */   
        {
            // ==== Vision ====
            CtrlHandle->VisionSwitch = Vision_OFF;
            
            CtrlHandle->SnipeSwitch  = SnipeSwitch_OFF;
            
            // ==== Gimbal ====
            if(RC_SW_DOWN == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
                CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
            }
            else if(RC_SW_MID == rc_ctrl.rc.SW_R)
            {
                if(CtrlHandle->ChassisFollowStatus == ChassisFollow_OFF)
                {
                    CtrlHandle->ChassisFolow_SetTarget = 1;
                }
                
                CtrlHandle->ChassisFollowStatus = ChassisFollow_ON;
                CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
            }
            else if(RC_SW_UP == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_ON;
                
                if(hCtrl.SuperPowerSafe == 1)
                {
                    CtrlHandle->SuperPowerSwitch    = SuperPower_ON;
                }
                else
                {
                    CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
                }
            }
            
            GimbalCtrlHandle.ImageTrans_State = 0;
            LaunchCtrlHandle.Sight_State = SightState_OFF;
            
            // 小陀螺
            if(rc_ctrl.rc.ch[4] > 600)
            {
                CtrlHandle->SpinSwitch = Spin_ON;
            }
            else
            {
                if(CtrlHandle->SpinSwitch == Spin_ON)
                {
                    CtrlHandle->ChassisFolow_SetTarget = 1;
                    CtrlHandle->SpinDirection = 1 - CtrlHandle->SpinDirection;
                }
                
                CtrlHandle->SpinSwitch = Spin_OFF; 
            }
            // 超电 拨轮上
            if(rc_ctrl.rc.ch[4] < -600)
            {
//                if(hCtrl.SuperPowerSafe == 1)
//                {
//                    CtrlHandle->SuperPowerSwitch    = SuperPower_ON;
//                }
//                else
//                {
//                    CtrlHandle->SuperPowerSwitch    = SuperPower_OFF;
//                }
					CtrlHandle->SteerCross = 1;
            }
            else
			{
				CtrlHandle->SteerCross = 0;
			}
            // ==== Launch ====
            CtrlHandle->Launch.Fric_Enable = 1;
            
            if(RC_SW_DOWN == rc_ctrl.rc.SW_R)
            {
                CtrlHandle->Launch.Fric_Switch = 0;
            }
            else
            {
                CtrlHandle->Launch.Fric_Switch = 1;
            }
            
           
            
            break;
        }
        case CtrlWay_MK:    /* 键鼠模式 */
        {
            // ==== Gimbal ====
            // 超电
            CtrlHandle->SuperPowerSwitch = SuperPower_OFF;
            if(Key_GetState_KeyID(Key_Shift) != KeyState_Raised)
            {
                if(hCtrl.SuperPowerSafe == 1)
                {
                    CtrlHandle->SuperPowerSwitch = SuperPower_ON;
                }
            }
            
            
            // 小陀螺更改为按下开启式
            if(Key_GetEvent_KeyID(Key_E) == KeyEvent_RaisedPressed)
            {
                CtrlHandle->SpinSwitch = 1 - CtrlHandle->SpinSwitch;
                
                CtrlHandle->SpinDirection = SpinCounterClockwise;
                
                if(CtrlHandle->SpinSwitch == Spin_OFF)
                {
                    CtrlHandle->ChassisFolow_SetTarget = 1;
                }
            }
            //选择瞄准基地前哨站
            if(Key_GetEvent_KeyID(Key_X) == KeyEvent_RaisedPressed)
            {
				CtrlHandle->VisionMode == VisionMode_Tower;
//				CtrlHandle->Choose = 1 - CtrlHandle->Choose;
            }
            if(KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_C))
            {
				CtrlHandle->VisionMode == VisionMode_Base_LED; 
//                GimbalCtrlHandle.ImageTrans_State++;
//                if(GimbalCtrlHandle.ImageTrans_State > 1)
//                {
//                    GimbalCtrlHandle.ImageTrans_State = 0;
//                }
            }
			//狙击微调开关
			if (CtrlHandle->VisionSwitch == Vision_ON && CtrlHandle->SnipeSwitch == SnipeSwitch_ON)
			{
				if (hCtrl.VisionMode == VisionMode_Tower)
				{
					CtrlHandle->SnipeSwitch = SnipeSwitch_ON_Vision_OK;
				}
				else
				{
					CtrlHandle->SnipeSwitch = SnipeSwitch_ON_Vision;
				}
			}
			else if (CtrlHandle->VisionSwitch == Vision_ON && CtrlHandle->VisionMode == VisionMode_Base_LED && CtrlHandle->SnipeSwitch != SnipeSwitch_ON_Vision_OK)
			{
               CtrlHandle->SnipeSwitch = SnipeSwitch_ON_Vision;
			}
            else if (Key_GetEvent_KeyID(Key_R) == KeyEvent_RaisedPressed && CtrlHandle->VisionSwitch == Vision_OFF)
            {
                CtrlHandle->SnipeSwitch = 1 - CtrlHandle->SnipeSwitch;
            }
			else if (CtrlHandle->SnipeSwitch == SnipeSwitch_OFF && CtrlHandle->VisionSwitch == Vision_ON && Key_GetEvent_KeyID(Key_R) == KeyEvent_RaisedPressed)
			{
                CtrlHandle->SnipeSwitch = SnipeSwitch_ON;
			}
			
			
			
			
			// 开小陀螺自动退出微调
			if (CtrlHandle->SpinSwitch == Spin_ON)
			{
				CtrlHandle->SnipeSwitch = SnipeSwitch_OFF;
			}
			
			// pitch不给输出

//			if((Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed && Key_GetEvent_KeyID(Key_Z) == KeyState_Raised) || Key_GetEvent_KeyID(Key_Z) != KeyState_Raised || GimbalCtrlHandle.Record_Pitch_No_Output == 1)
//			{
//				GimbalCtrlHandle.Pitch_No_OutPut = 1;
//			}						
//			else 
//			{
//				GimbalCtrlHandle.Pitch_No_OutPut = 0;
//			}
            
			
			
			// 自瞄开关
			if (Key_GetState_KeyID(Mouse_Right) != KeyState_Raised)
			{
				 CtrlHandle->VisionSwitch = Vision_ON;
				//辅助吊射或自瞄判断锁底盘
				if(GimbalCtrlHandle.lob_shot == 1)
				{
					CtrlHandle->SteerCross = 1;
				}
				else
				{
					CtrlHandle->SteerCross = 0;
				}

			}
			else
			{
				CtrlHandle->VisionSwitch = Vision_OFF;
				CtrlHandle->SteerCross = 0;
			}
			
			//射击模式切换
            if (KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_V))
            {
				GimbalCtrlHandle.lob_shot = 1 - GimbalCtrlHandle.lob_shot;
				//设置弹速
				if(GimbalCtrlHandle.lob_shot == 0)
				{
				    CtrlHandle->Launch.Fric_Level = Fric_Level1;
				}
				
				else
				{
			        CtrlHandle->Launch.Fric_Level = Fric_Level2;
				}
//                if (CtrlHandle->VisionMode == VisionMode_Base_Armor)
//                {
//					
//                    CtrlHandle->VisionMode = VisionMode_Tower;
//                }
//                else if (CtrlHandle->VisionMode == VisionMode_Tower)
//                {
//                    CtrlHandle->VisionMode = VisionMode_Base_LED;
//                }
//				else if (CtrlHandle->VisionMode == VisionMode_Base_LED)
//                {
//                    CtrlHandle->VisionMode = VisionMode_Base_Armor;
//                }
            }
			//微调模式
			if (KeyState_Raised != Key_GetEvent_KeyID(Key_Z))
			{
				GimbalCtrlHandle.Fine_Tune = 1;
				CtrlHandle->SteerCross = 1;
			}	
			else
			{	
				GimbalCtrlHandle.Fine_Tune = 0;
			}
			//ui变化
//      if (Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_Z))
//			{
//					hCtrl.Ui_Mode = 1;

//			}
//			else if (Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_X))
//			{
//					hCtrl.Ui_Mode = 2;
//			}
//			else if (Key_GetRealState_KeyID(Key_Z) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_X))
//			{
//					hCtrl.Ui_Mode = 3;
//			}
//		  if(Key_GetRealState_KeyID(Key_Z) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_X) && Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
//			{
//					hCtrl.Ui_Mode = 0;
//			}
//			//摩擦轮弹速调整
            if (Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_X))
			{
				Launch_Fric_Speed_16_Left -= 10;
				Launch_Fric_Speed_16_Right += 10;
			}

			if (Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_C))
			{
				Launch_Fric_Speed_16_Left += 10;
				Launch_Fric_Speed_16_Right -= 10;
			}
			//			//摩擦轮弹速调整
            if (Key_GetRealState_KeyID(Key_Ctrl) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_X))
			{
				Launch_Fric_Speed_16_Left2 -= 10;
				Launch_Fric_Speed_16_Right2 += 10;
			}

			if (Key_GetRealState_KeyID(Key_Ctrl) == KeyState_Pressed && KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_C))
			{
				Launch_Fric_Speed_16_Left2 += 10;
				Launch_Fric_Speed_16_Right2 -= 10;
			}

//            // 狙击
//            if (CtrlHandle->SnipeSwitch == SnipeSwitch_ON_Vision && CtrlHandle->VisionSwitch == Vision_OFF)
//            {
//                CtrlHandle->SnipeSwitch = SnipeSwitch_OFF;
//            }
			
			// 自瞄狙击状态下退出自瞄，关闭狙击
			if (CtrlHandle->VisionSwitch_Last == Vision_ON && CtrlHandle->VisionSwitch == Vision_OFF)
			{
				 CtrlHandle->SnipeSwitch = SnipeSwitch_OFF;
				 LaunchCtrlHandle.Sight_State = SightState_OFF;
			}
            
			 if ((CtrlHandle->SnipeSwitch == SnipeSwitch_ON || CtrlHandle->SnipeSwitch == SnipeSwitch_ON_Vision || CtrlHandle->SnipeSwitch == SnipeSwitch_ON_Vision_OK) && CtrlHandle->VisionMode != VisionMode_Base_Armor)
            {
                CtrlHandle->SteerCross = 1;
                CtrlHandle->ChassisFolow_SetTarget = 1;
            }
            else
            {
//                CtrlHandle->SteerCross = 0;
            }
            
            // Q键一键掉头
            if(KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_Q))
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
                CtrlHandle->Gimbal_ChangeDir = 7;  //0111     // 此处置111 Gimbal里进行置1及清零
                
            }  
            
			if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
			{
				if (KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_B))
				{
					CtrlHandle->SteerReset_flag = 1;
				}
				else
				{
					CtrlHandle->SteerReset_flag = 0;
				}
			}
			// 键鼠模式按B推杆重校准
            else if (KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_B))
            {
                LaunchCtrlHandle.ReAuto_Sight = 1;
                LaunchCtrlHandle.AutoHome_Sight = AutoHomeStatus_Default;
				Launch_ReAutoHome();
            }
            else
            {
                CtrlHandle->SteerReset_flag = 0;
            }
			
//			if (GimbalCtrlHandle.ImageTrans_EncTarget == GimbalCtrlHandle.ImageTrans_PositionZero 
//			 && ABS(motor_data.Gimbal_ImageTrans.sumPosition - motor_data.Gimbal_ImageTrans.positionTarget) > 5000)
//			{
//				LaunchCtrlHandle.ReAuto_Sight = 1;
//                LaunchCtrlHandle.AutoHome_Sight = AutoHomeStatus_Default;
//			}
//			
            
            // 底盘跟随 
            if(CtrlHandle->SnipeSwitch == SnipeSwitch_ON || CtrlHandle->SnipeSwitch == SnipeSwitch_ON_Vision)
            {
                CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
            }
            else
            {
                if(CtrlHandle->ChassisFollowStatus == ChassisFollow_OFF)
                {
                    CtrlHandle->ChassisFolow_SetTarget = 1;
                }
                
                if(Key_GetState_KeyID(Key_Ctrl) == KeyState_Raised)
                {
                    CtrlHandle->ChassisFollowStatus = ChassisFollow_OFF;
                }
                else if(GimbalCtrlHandle.lob_shot == 0)
                {
                    CtrlHandle->ChassisFollowStatus = ChassisFollow_ON;//ChassisFollow_OFF;//ChassisFollow_ON;
                }
            }
            
            // UI刷新
            if(Key_GetRealState_KeyID(Key_G) == KeyState_Pressed)
            {
                CtrlHandle->UIreflashFLag = 1;
            }
            else
            {
                CtrlHandle->UIreflashFLag = 0;
            }
           
            // ==== Launch ====
            // 键鼠模式下保持摩擦轮开启
            CtrlHandle->Launch.Fric_Enable = 1;
            CtrlHandle->Launch.Fric_Switch = 1;
            
            // 瞄准镜控制
//            if(KeyEvent_RaisedPressed == Key_GetEvent_KeyID(Key_F))
//            {
//                // 当按下F时切换瞄准镜的状态
//                if(LaunchCtrlHandle.Sight_State == SightState_ON)//按倍镜即可退狙击模式，一键跑路
//                {
//                    LaunchCtrlHandle.Sight_State = SightState_OFF;
//                    hCtrl.SnipeSwitch = SnipeSwitch_OFF;
//                }
//                else
//                {
//                    LaunchCtrlHandle.Sight_State = SightState_ON;
//                }
//            }
            

                        
            
            break;
        }
    }
}

void icmReadyCheck(void)
{
    static uint16_t count = 0;
    static float pitch = 0.0;
    uint8_t IcmFlag = 0;
    if(hCtrl.icmReadyFlag == 0)
    {
        count += 1;
        if((count & 0x200) == 0x200)
        {
            count = 0;
            
            if(ABS(pitch - icmData.pitch_mahony) < 0.02)
            {
                hCtrl.icmReadyFlag = 1;
            }
            pitch = icmData.pitch_mahony;
        }
    }    

}


