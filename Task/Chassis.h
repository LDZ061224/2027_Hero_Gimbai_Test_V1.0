/*************************************************
Copyright (C), 2016-2023, TYUT JBD TRoMaC
File name: 
Author: 
Version:               
Date: 
Description:  
Others:      
Function List:
History:
<author>    <time>          <version>       <desc>
**************************************************/
#ifndef __Chassis_h
#define __Chassis_h

#include "headfiles.h"


/* =========== 宏定义 ================ */

typedef struct
{
    float ChassisYaw;               // 底盘在云台坐标系下的yaw值 -180~180
    
    int32_t YawAxis_Zero;           // Yaw轴零位
    int32_t YawAxis_OneTurnCount;   // Yaw轴旋转一圈的编码器值    8191*2
    int32_t YawAxis_Turns;          // Yaw轴旋转的圈数
    int32_t YawAxis_SumPosition;    // Yaw轴编码器值
    
    float   YawAxis_Target;         // Yaw轴底盘跟随的目标位置 0 90 -90 180（-180）
    
    uint8_t keylevel[2];
    uint8_t HeadDir;                // 云台方向
    uint8_t HeadDirFlag;            // 掉头标志
    int8_t  HeadDirChangeStatus;    // 掉头阶段标志
    
    uint8_t     power_management_chassis_output;     // 云台电管
    uint8_t     power_management_chassis_output_last;// 云台电管历史值

    
    // 云台坐标系下的运动
    struct 
    {
        float Vx;       // X轴速度分量   左右方向
        float Vy;       // Y轴速度分量   前后方向
        float Omega;    // 角速度        逆时针为正
    }Motion_Gimbal;
    
    struct 
    {
        float Vx;       // X轴速度分量   左右方向
        float Vy;       // Y轴速度分量   前后方向
        float Omega;    // 角速度        逆时针为正
    }Motion_Chassis;
    
}ChassisCtrlHandle_Typedef;

/* =========== 全局变量声明 ========== */
extern ChassisCtrlHandle_Typedef ChassisCtrlHandle;


/* =========== 函数声明 ============== */
void ChassisInit(void);
void ChassisCtrl(void);
#endif /* __Chassis_h */

