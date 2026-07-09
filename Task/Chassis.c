#include "Chassis.h"


/* ============ 全局变量声明 ============= */
ChassisCtrlHandle_Typedef ChassisCtrlHandle;
uint8_t flag_on = 0;


/* ============ 局部变量声明 ============= */
static PID_InitTypeDef  PID_chassis_follow_gimbal_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 5,         
    .ki         = 0.0,     
    .kd         = 12.0,     
    .iOutMax    = 20,
    .outMax     = 120,    
};
/* ============ 内部函数声明 ============= */
static float ChassisCtrl_YawFollow(void);

/* ============ 函数定义 ================= */
void ChassisInit(void)
{
    ChassisCtrlHandle.YawAxis_OneTurnCount = 8192;
    ChassisCtrlHandle.YawAxis_Zero = YAW_FORWARD_CODER;
    
    ChassisCtrlHandle.HeadDir = 0;
    ChassisCtrlHandle.HeadDirFlag = 0;
    
    PID_init(&motor_pid.chassis_follow_gimbal, &PID_chassis_follow_gimbal_init);
}


void ChassisCtrl(void)
{
    int32_t count_tmp = 0;
    float   rad_tmp = 0.0;
    float   SpeedRatio_MK = 2000;//遥控和键鼠的速度比例
    float   SpeedRatio_RC = 6;
    float   XTarget = 0.0, YTarget = 0.0;
    static float SpeedFiltRate = 0.01;
    float SpinMoveFixAngle = 0;
    
    // 首先更新云台坐标系下的运动解算
    switch(hCtrl.CtrlWay)
    {
        case CtrlWay_MK:
        {
//            // 一键掉头
//            if(Key_GetState_KeyID(Key_Ctrl) == KeyState_SinglePressed && ChassisCtrlHandle.HeadDirFlag == 0)
//            {
//                hCtrl.ChassisFollowStatus = ChassisFollow_OFF;
//                
//                ChassisCtrlHandle.HeadDir = 1 - ChassisCtrlHandle.HeadDir;      // 记录标志
//                ChassisCtrlHandle.HeadDirFlag = 1;
//                ChassisCtrlHandle.HeadDirChangeStatus = 1;
//                
//                if(ChassisCtrlHandle.HeadDir)
//                {
//                    GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw - 180;             // 更改云台期望角度
//                }
//                else
//                {
//                    GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw + 180;             // 更改云台期望角度
//                }
//                
//                
//                // 更改底盘的零角度位置
//                ChassisCtrlHandle.YawAxis_Zero = YAW_FORWARD_CODER + ChassisCtrlHandle.HeadDir * 8191;
//                
//                PID_cleardata(&motor_pid.chassis_follow_gimbal);
//            }
//            else if(Key_GetState_KeyID(Key_Ctrl) == KeyState_Raised)
//            {
//                ChassisCtrlHandle.HeadDirFlag = 0;
//            }
            
            
            // 如果鼠标滚轮对应遥控器中的Z轴，是否可以考虑用滚轮控制车子移动的速度
            if(0 == ChassisCtrlHandle.HeadDir)
            {
                XTarget = (Key_GetRealState_KeyID(Key_D) - Key_GetRealState_KeyID(Key_A)) * SpeedRatio_MK;
                YTarget = (Key_GetRealState_KeyID(Key_W) - Key_GetRealState_KeyID(Key_S)) * SpeedRatio_MK;
            }
            else
            {
                XTarget = (Key_GetRealState_KeyID(Key_A) - Key_GetRealState_KeyID(Key_D)) * SpeedRatio_MK;
                YTarget = (Key_GetRealState_KeyID(Key_S) - Key_GetRealState_KeyID(Key_W)) * SpeedRatio_MK;
            }
            
            if(hCtrl.SuperPowerSwitch == 1)
            {
                XTarget *= (6000.0 / SpeedRatio_MK);
                YTarget *= (6000.0 / SpeedRatio_MK);
            }
            else if(hCtrl.SuperPowerSwitch == 0)
            {
                XTarget *= (4500.0 / SpeedRatio_MK);
                YTarget *= (4500.0 / SpeedRatio_MK);
            }

            if(hCtrl.SnipeSwitch == SnipeSwitch_ON || hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision || GimbalCtrlHandle.Fine_Tune == 1 || hCtrl.VisionSwitch == Vision_ON && GimbalCtrlHandle.lob_shot == 1)
            {
                XTarget = 0;
                YTarget = 0;
//                if(hCtrl.SnipeSwitch == SnipeSwitch_ON)
//                {
//                    hCtrl.SteerCross = 1;
//                }
//                else
//                {
//                    hCtrl.SteerCross = 0;
//                }
            }
//            else
//            {
//                hCtrl.SteerCross = 0;
//            }
            
            
            ChassisCtrlHandle.Motion_Gimbal.Vx = XTarget * SpeedFiltRate + ChassisCtrlHandle.Motion_Gimbal.Vx * (1 - SpeedFiltRate);
            ChassisCtrlHandle.Motion_Gimbal.Vy = YTarget * SpeedFiltRate + ChassisCtrlHandle.Motion_Gimbal.Vy * (1 - SpeedFiltRate);
            
            if(XTarget == 0 && YTarget == 0)
            {
                float Victor = 0;
                
                Victor = ChassisCtrlHandle.Motion_Gimbal.Vx * ChassisCtrlHandle.Motion_Gimbal.Vx 
                       + ChassisCtrlHandle.Motion_Gimbal.Vy * ChassisCtrlHandle.Motion_Gimbal.Vy;
                
                if(Victor < 2500)
                {
                    ChassisCtrlHandle.Motion_Gimbal.Vx = 0;
                    ChassisCtrlHandle.Motion_Gimbal.Vy = 0;
                }
            }
            
            break;
        }
        case CtrlWay_RC:
        {
            XTarget = rc_ctrl.rc.ch[0] * SpeedRatio_RC;
            YTarget = rc_ctrl.rc.ch[1] * SpeedRatio_RC;
            
            if(hCtrl.SuperPowerSwitch == SuperPower_ON)
            {
                XTarget *= 1.5;
                YTarget *= 1.5;
            }
            else if(hCtrl.SuperPowerSafe == 0)
            {
                XTarget *= 1.0;
                YTarget *= 1.0;
            }
            
            ChassisCtrlHandle.Motion_Gimbal.Vx = XTarget * SpeedFiltRate + ChassisCtrlHandle.Motion_Gimbal.Vx * (1 - SpeedFiltRate);
            ChassisCtrlHandle.Motion_Gimbal.Vy = YTarget * SpeedFiltRate + ChassisCtrlHandle.Motion_Gimbal.Vy * (1 - SpeedFiltRate);
            
//            ChassisCtrlHandle.Motion_Gimbal.Vx = XTarget;
//            ChassisCtrlHandle.Motion_Gimbal.Vy = YTarget;
            
            
           if(XTarget == 0 && YTarget == 0)
            {   
                float Victor = 0;
                
                Victor = ChassisCtrlHandle.Motion_Gimbal.Vx * ChassisCtrlHandle.Motion_Gimbal.Vx 
                       + ChassisCtrlHandle.Motion_Gimbal.Vy * ChassisCtrlHandle.Motion_Gimbal.Vy;
                
                if(Victor < 2500)
                {
                    ChassisCtrlHandle.Motion_Gimbal.Vx = 0;
                    ChassisCtrlHandle.Motion_Gimbal.Vy = 0;
                }
            }
            
            break;
        }
        case CtrlWay_Safe:
        {
            ChassisCtrlHandle.Motion_Gimbal.Vx = 0;
            ChassisCtrlHandle.Motion_Gimbal.Vy = 0;
            
            if(hCtrl.Chassis_YawSetZeroDir == 1)
            {
                motor_data.Gimbal_Yaw.turns = 0;
                motor_data.Gimbal_Yaw.sumPosition = motor_data.Gimbal_Yaw.position;
            }
            
            break;
        }
        default :
        {
            ChassisCtrlHandle.Motion_Gimbal.Vx = 0;
            ChassisCtrlHandle.Motion_Gimbal.Vy = 0;
            
            if(hCtrl.Chassis_YawSetZeroDir == 1)
            {
                motor_data.Gimbal_Yaw.turns = 0;
                motor_data.Gimbal_Yaw.sumPosition = motor_data.Gimbal_Yaw.position;
            }
            
            break;
        }
    }
    
    
    
    // 计算当前底盘与云台的相对角度 换算至 -180.0~180.0 内
    ChassisCtrlHandle.YawAxis_SumPosition = (motor_data.Gimbal_Yaw.sumPosition - ChassisCtrlHandle.YawAxis_Zero);                   // 计算Yaw轴的总编码器值
    ChassisCtrlHandle.YawAxis_Turns = ChassisCtrlHandle.YawAxis_SumPosition / ChassisCtrlHandle.YawAxis_OneTurnCount;               // 计算Yaw轴转的圈数
    count_tmp = ChassisCtrlHandle.YawAxis_SumPosition - ChassisCtrlHandle.YawAxis_Turns * ChassisCtrlHandle.YawAxis_OneTurnCount;   // 计算当前有效编码器值
    count_tmp = count_tmp - (count_tmp >  ChassisCtrlHandle.YawAxis_OneTurnCount / 2 ? ChassisCtrlHandle.YawAxis_OneTurnCount : 0);  // 优弧和劣弧的处理
    count_tmp = count_tmp + (count_tmp < -ChassisCtrlHandle.YawAxis_OneTurnCount / 2 ? ChassisCtrlHandle.YawAxis_OneTurnCount : 0);  // 优弧和劣弧的处理
    ChassisCtrlHandle.ChassisYaw = -(float)count_tmp * (360.0 / ChassisCtrlHandle.YawAxis_OneTurnCount);                             // 通过有效编码器值算出底盘相对云台的偏航角
    
    //底盘跟随的找最近一边跟随--改变跟随的目标位置
    if(hCtrl.ChassisFolow_SetTarget == 1)
    {
        hCtrl.ChassisFolow_SetTarget = 0;
        
        if(ABS(ChassisCtrlHandle.ChassisYaw - 0.0) < 90.0)
        {
            ChassisCtrlHandle.YawAxis_Target = 0.0;
        }
        else
        {
            ChassisCtrlHandle.YawAxis_Target = 180.0;
        }
    }
    //底盘正方向改变
    if(0x02 == (hCtrl.Gimbal_ChangeDir & 0x02))//0010
    {
        hCtrl.Gimbal_ChangeDir &= ~0x02;
        
        ChassisCtrlHandle.YawAxis_Target = 180.0 - ABS(ChassisCtrlHandle.YawAxis_Target);
    }
    
    //以前是狙击模式不能底盘跟随
    if(//KeyState_Pressed == Key_GetRealState_KeyID(Mouse_Right)
       hCtrl.SnipeSwitch == SnipeSwitch_ON || hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision
       || (0x01 << 0) == (hCtrl.Gimbal_ChangeDir & (0x01 << 0)))
    {
        ChassisCtrlHandle.ChassisYaw = ChassisCtrlHandle.YawAxis_Target;    //关闭底盘跟随
    }
    
    
    // 换算得到底盘坐标系下的Vx Vy
    rad_tmp = Deg2Rad(ChassisCtrlHandle.ChassisYaw);
    
    // 小陀螺修正        造成斜着出去的原因是yaw轴电机的反馈和控制报文的发送之间的延迟
    if(hCtrl.SuperPowerSwitch == SuperPower_OFF)
    {   
        SpinMoveFixAngle = Deg2Rad(16);
    }
    else
    {
        SpinMoveFixAngle = Deg2Rad(23);
    }
    
    if(hCtrl.SpinSwitch == Spin_ON)
    {
        rad_tmp += SignOf(ChassisCtrlHandle.Motion_Chassis.Omega) * SpinMoveFixAngle;
    }
    
    ChassisCtrlHandle.Motion_Chassis.Vx = cosf(rad_tmp) * ChassisCtrlHandle.Motion_Gimbal.Vx + sinf(rad_tmp) * ChassisCtrlHandle.Motion_Gimbal.Vy;
    ChassisCtrlHandle.Motion_Chassis.Vy = cosf(rad_tmp) * ChassisCtrlHandle.Motion_Gimbal.Vy - sinf(rad_tmp) * ChassisCtrlHandle.Motion_Gimbal.Vx;
    
    if(hCtrl.CtrlWay == CtrlWay_Safe)
    {
        ChassisCtrlHandle.Motion_Chassis.Omega = 0;
        
        return;
    }

    if(hCtrl.SpinSwitch == Spin_ON)
    {
//        Yaw_SetCtrlMode(CtrlMode_angle_spin);
        
        // 计较当前与历史控制模式，判断是否是模式切换的临界态
        // 若为临界态则将陀螺仪的当前值值设置为新的期望值
        if(GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
        {
            GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
        }
        
        PID_cleardata(&motor_pid.chassis_follow_gimbal);
        
        if(hCtrl.SpinDirection == SpinCounterClockwise)
        {
            ChassisCtrlHandle.Motion_Chassis.Omega = -120;
        }
        else
        {
            ChassisCtrlHandle.Motion_Chassis.Omega = 120;
        }
        
        if(hCtrl.SuperPowerSwitch == 1)
        {  
            ChassisCtrlHandle.Motion_Chassis.Omega *= 1.5;
        }
        
    }
    else
    {
        ChassisCtrlHandle.Motion_Chassis.Omega = 0;
        
        // 根据标志位判断是否使用底盘跟随
        if(hCtrl.ChassisFollowStatus == ChassisFollow_ON)
        {
            ChassisCtrlHandle.Motion_Chassis.Omega = ChassisCtrl_YawFollow();
            
            if(hCtrl.SuperPowerSafe == 0)
            {
                ChassisCtrlHandle.Motion_Chassis.Omega = Data_Limit(ChassisCtrlHandle.Motion_Chassis.Omega, -motor_pid.chassis_follow_gimbal.outMax / 2, motor_pid.chassis_follow_gimbal.outMax / 2);
            }
        }
    }
}


static float ChassisCtrl_YawFollow(void)
{
    float tmpErr = 0;
    float ErrThreshold = 5;
    
    // 更新偏差
//    motor_pid.chassis_follow_gimbal.set = 0;

    motor_pid.chassis_follow_gimbal.err3[2] = motor_pid.chassis_follow_gimbal.err3[1];
    motor_pid.chassis_follow_gimbal.err3[1] = motor_pid.chassis_follow_gimbal.err3[0];
    
    if(ABS(ChassisCtrlHandle.YawAxis_Target) == 180)
    {
        ChassisCtrlHandle.YawAxis_Target = SignOf(ChassisCtrlHandle.ChassisYaw) * 180.0;
    }
    
    tmpErr = ChassisCtrlHandle.YawAxis_Target - ChassisCtrlHandle.ChassisYaw;
    
    // 偏差死区处理
    if(ABS(tmpErr) <= ErrThreshold)
    {
        tmpErr = 0;
    }
    else
    {
        if(tmpErr > ErrThreshold)
        {
            tmpErr -= ErrThreshold;
        }
        else
        {
            tmpErr += ErrThreshold;
        }
    }
//    
//    // 偏差死区处理
//    if(ABS(tmpErr) <= 15)
//    {
////        tmpErr = 0;
//    }
//    else
//    {
//        if(tmpErr > 15)
//        {
//            tmpErr =  15 + 2 * (tmpErr - 15);
//        }
//        else
//        {
//            tmpErr = -15 + 2 * (tmpErr + 15);
//        }
//    }
    
    motor_pid.chassis_follow_gimbal.err3[0] = tmpErr;

    motor_pid.chassis_follow_gimbal.pOut = motor_pid.chassis_follow_gimbal.kp * motor_pid.chassis_follow_gimbal.err3[0];
    motor_pid.chassis_follow_gimbal.iOut+= (motor_pid.chassis_follow_gimbal.ki * motor_pid.chassis_follow_gimbal.err3[0]);
    motor_pid.chassis_follow_gimbal.dOut = motor_pid.chassis_follow_gimbal.kd * (motor_pid.chassis_follow_gimbal.err3[0] - motor_pid.chassis_follow_gimbal.err3[1]);
    
    if(motor_pid.chassis_follow_gimbal.iOutMax != 0)//使用积分限幅
    {
        motor_pid.chassis_follow_gimbal.iOut = pid_Data_Limit(motor_pid.chassis_follow_gimbal.iOut, -(motor_pid.chassis_follow_gimbal.iOutMax), motor_pid.chassis_follow_gimbal.iOutMax);
    }
    
    motor_pid.chassis_follow_gimbal.out = motor_pid.chassis_follow_gimbal.pOut + motor_pid.chassis_follow_gimbal.iOut + motor_pid.chassis_follow_gimbal.dOut;
    
    if(motor_pid.chassis_follow_gimbal.outMax != 0)//使用输出限幅
    {
        motor_pid.chassis_follow_gimbal.out = pid_Data_Limit(motor_pid.chassis_follow_gimbal.out, -(motor_pid.chassis_follow_gimbal.outMax), motor_pid.chassis_follow_gimbal.outMax);
    }
    
    return motor_pid.chassis_follow_gimbal.out;//-motor_pid.chassis_follow_gimbal.out
}

float adjust_target_yaw_to_same_circle(float current_yaw, float target_yaw)
{
    float diff = target_yaw - current_yaw;

    // 将差值调整到-180到180度范围内
    while (diff > 180.0f) {
        diff -= 360.0f;
    }
    while (diff < -180.0f) {
        diff += 360.0f;
    }

    return current_yaw + diff;
}







