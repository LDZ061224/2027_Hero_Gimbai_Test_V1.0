#ifndef __Ctrl_h
#define __Ctrl_h

#include "headfiles.h"

#define RobotID_CampPin_Red         (0u)
#define RobotID_CampPin_Blue        (100u)
typedef enum
{
    // Red
    RobotID_Red_1_Hero              = RobotID_CampPin_Red + 1,
    RobotID_Red_2_Engineer          = RobotID_CampPin_Red + 2,
    RobotID_Red_3_Infantry          = RobotID_CampPin_Red + 3,
    RobotID_Red_4_Infantry          = RobotID_CampPin_Red + 4,
    RobotID_Red_5_Infantry          = RobotID_CampPin_Red + 5,
    RobotID_Red_6_Fly               = RobotID_CampPin_Red + 6,
    RobotID_Red_7_Sentinel          = RobotID_CampPin_Red + 7,
    RobotID_Red_8_Dart              = RobotID_CampPin_Red + 8,
    RobotID_Red_9_Radar             = RobotID_CampPin_Red + 9,

    // Blue
    RobotID_Blue_1_Hero             = RobotID_CampPin_Blue + 1,
    RobotID_Blue_2_Engineer         = RobotID_CampPin_Blue + 2,
    RobotID_Blue_3_Infantry         = RobotID_CampPin_Blue + 3,
    RobotID_Blue_4_Infantry         = RobotID_CampPin_Blue + 4,
    RobotID_Blue_5_Infantry         = RobotID_CampPin_Blue + 5,
    RobotID_Blue_6_Fly              = RobotID_CampPin_Blue + 6,
    RobotID_Blue_7_Sentinel         = RobotID_CampPin_Blue + 7,
    RobotID_Blue_8_Dart             = RobotID_CampPin_Blue + 8,
    RobotID_Blue_9_Radar            = RobotID_CampPin_Blue + 9,
    
}RobotID_enum;

typedef enum    // 控制模式枚举
{
    CtrlWay_Safe        = 0,    // 安全模式
    CtrlWay_RC          ,       // 遥控器模式
    CtrlWay_MK          ,       // 键鼠模式
	CtrlWay_Auto		,		// 自瞄模式
}CtrlWay_enum;

typedef enum    // 弹速等级
{
    Fric_Level1             = 1,    // 一级弹速  12/s
    Fric_Level2             = 2,    // 二级弹速  16.5m/s
    Fric_Level3             = 3,    // 三级弹速  20m
    Fric_Empty              = 4,    // 退弹弹速  尿~
}Fric_Level_enum;

typedef enum
{
    ChassisFollow_ON        = 1,    // 底盘跟随开
    ChassisFollow_OFF       = 0,    // 底盘跟随关
}ChassisFollowSwitch_enum;

typedef enum
{
    Vision_ON               = 1,    // 视觉开
    Vision_OFF              = 0,    // 视觉关
}VisionSwitch_enum;

typedef enum
{
    Spin_ON                 = 1,    // 小陀螺开
    Spin_OFF                = 0,    // 小陀螺关
}SpinSwitch_enum;

typedef enum
{
    SpinClockwise           = 0,    // 小陀螺顺时针旋转
    SpinCounterClockwise    = 1,    // 小陀螺逆时针旋转
}SpinDirection_enum;

typedef enum
{
    SuperPower_ON           = 1,    // 超电开
    SuperPower_OFF          = 0,    // 超电关
}SuperPowerSwitch_enum;

typedef enum
{
    SnipeSwitch_OFF          	 = 0,    // 狙击关
    SnipeSwitch_ON           	 = 1,    // 狙击开【自瞄不开】
	SnipeSwitch_ON_Vision     	 = 2,    // 自瞄狙击模式
	SnipeSwitch_ON_Vision_OK	 = 3,	 // 自瞄狙击模式自瞄到位
}SnipeSwitch_enum;

typedef enum
{
   Icm20602_Safe    =      0,
   Icm20602_Work    =      1,
}Icm20602_StateHandle_enum;

typedef struct
{
    /* ==== Car ==== */
    RobotID_enum                RobotID;
    
    CtrlWay_enum                CtrlWay;
	CtrlWay_enum				CtrlWay_Last;
    
    uint8_t                     UIreflashFLag;
    uint8_t                     OLEDreflashFLag;
    
    /* ==== Vision ==== */
    VisionSwitch_enum           VisionSwitch;
    VisionSwitch_enum           VisionSwitch_Last;
    uint8_t                     VisionMode;
    uint8_t                     Vision_refresh;
    
    /* ==== Chassis ==== */
    uint8_t						Steer_Ready;				// 对舵完成标志位
    uint8_t                     SteerReset_flag;            // 对舵控制位
    uint8_t                     SteerCross;                 // 十字打舵
    ChassisFollowSwitch_enum    ChassisFollowStatus;
    SpinSwitch_enum             SpinSwitch;
    SpinDirection_enum          SpinDirection;
    SuperPowerSwitch_enum       SuperPowerSwitch;
    uint8_t                     SuperPowerSafe;
    uint8_t                     ChassisFolow_SetTarget;     // 在底盘跟随从关闭到开启的临界状态置1，底盘控制部分清零
    uint8_t                     Chassis_YawSetZeroDir;      // 设定yaw轴的正方向
    Icm20602_StateHandle_enum   Icm20602State;
	
	uint8_t						HighLand_Flag;
	uint8_t 					Radar_Identify_Flag;
    
    /* ==== Gimbal ==== */
    SnipeSwitch_enum            SnipeSwitch;        // 狙击模式
    uint8_t                     icmReadyFlag;
    uint8_t                     Gimbal_ChangeDir;           // 一键调头标志，ctrl里置0111，gimbal里清零，
                                                            // 0100负责云台掉头，
                                                            // 0010控制换头过程中的底盘正方向期望的改变，辅助云台换头和底盘换头的时间差
                                                            // 0001控制底盘实际角度的方向改变
    uint8_t 					Choose;
    
    /* ==== Launch ==== */
    struct 
    {
        uint8_t                 Fric_Enable;
        uint8_t                 Fric_Switch;
        
        Fric_Level_enum         Fric_Level;
    }Launch;
    
    /* ==== Keyboard ==== */
    float       ShooterSpeed;       // 弹速m/s
    uint8_t     Debug_mode;         // 键鼠还是自瞄
    float       PitchAdjOffset;     // pitch动态调节偏置
    uint8_t     Head_set_flag;      // 对头标志位
	
	float		Yaw_Err_Truth;
	uint8_t GimbalPowerON;    			//裁判系统
	uint8_t LaunchPowerON;				//裁判系统
      uint8_t Ui_Mode;          //ui  
}CtrlHandle_TypeDef;

extern CtrlHandle_TypeDef hCtrl;
extern uint8_t PositionChoose;
extern int usart_flag;

void CtrlHandle_Init(CtrlHandle_TypeDef *CtrlHandle);
void CtrlHandle_Update(CtrlHandle_TypeDef *CtrlHandle);
void icmReadyCheck(void);

#endif /* __Ctrl_h */

