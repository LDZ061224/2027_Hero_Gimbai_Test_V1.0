#include "Gimbal.h"
#include "rc_SBUS.h"
#include "Fun.h"
//#include "Vision.h"
#include "can.h"

/*------------------------------------------------
	Yaw轴三种控制方式：
			角度控制【陀螺仪】
			位置控制【电机编码器】
			安全
	Yaw轴PID初始化结构体包括：
			Yaw轴 位置-速度 环【键鼠微调和基地自瞄模式】
							--YawPositionCtrl里 有位置-角速度（PID_Yaw_Spine_Omega_init） 位置-速度两套不一样的输出
			Yaw轴 角度-角速度 环 【遥控器和键鼠正常控制模式】
			Yaw轴 角度-角速度 环 【自瞄模式下Vision】 Big Mid Small 三套角度和同一套 角速度
	因为Yaw轴在各个控制模式中，经常需要切换控制方式和PID参数，故建议每个控制模式都重新初始化一下控制方式和PID参数
--------------------------------------------------*/
	
// YAW CW为正
PID_InitTypeDef  PID_Yaw_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 2,//2,//1.2,//0.4,         //3    5
    .ki         = 0,     //0.02     0
    .kd         = 1.2,//0.8,//2.0,     //6      3.5
    .iOutMax    = 20,
    .outMax     = 600,    
};

// YAW CW为正
PID_InitTypeDef  PID_Yaw_speed_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 170,//170,//130//1.6,         //30   45
    .ki         = 0.05,//0.002,        //      0.5
    .kd         = 2,//1.2,         //     10
    .iOutMax    = 5000,//2000,//5000//120,       //     1000
    .outMax     = 25000,    // 25000 
};
// Yaw CCW为正
PID_InitTypeDef  PID_Yaw_Angle_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 13.5,//13.5,//6,         //10
    .ki         = 0,       //0.55
    .kd         = 40,//30,         //30
    .iOutMax    = 0,         //20
    .outMax     = 600,        //600
};

// Yaw CCW为正
PID_InitTypeDef  PID_Yaw_Omega_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 200,//10.5,         //120
    .ki         = 0.8,      //3
    .kd         = 120,//20,          //20
    .iOutMax    = 6500,        //2000
    .outMax     = 25000,     // 25000
};
//辅助吊射
// Yaw CCW为正
PID_InitTypeDef  PID_Yaw_Angle_init_Lob=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 13.5,//13.5,//6,         //10
    .ki         = 0,       //0.55
    .kd         = 40,//30,         //30
    .iOutMax    = 0,         //20
    .outMax     = 600,        //600
};

// Yaw CCW为正
PID_InitTypeDef  PID_Yaw_Omega_init_Lob=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 200,//10.5,         //120
    .ki         = 0.8,      //3
    .kd         = 120,//20,          //20
    .iOutMax    = 6500,        //2000
    .outMax     = 25000,     // 25000
};

//
PID_InitTypeDef  PID_Yaw_Spine_Omega_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 350,//200,//10.5,         //120
    .ki         = 3,//1.5,      //3
    .kd         = 200,//20,          //20
    .iOutMax    = 6000,        //2000
    .outMax     = 25000,     // 25000
};

// Yaw CCW为正
PID_InitTypeDef  PID_Yaw_Angle_Vision_big_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 20,//18,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 12,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 600,       // 200
};

PID_InitTypeDef  PID_Yaw_Angle_Vision_mid_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 15,//10,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 10,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 600,       // 200
};

PID_InitTypeDef  PID_Yaw_Angle_Vision_small_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 11.5,//10,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 8,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 600,       // 200
};

PID_InitTypeDef  PID_Yaw_Omega_Vision_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 200,//10,         //120
    .ki         = 0.8,//1,      //3
    .kd         = 120,//30,          //20
    .iOutMax    = 6500,        //2000
    .outMax     = 25000,     // 25000
};
/*------------------------------------------------
	Pitch轴三种控制方式：
			角度控制【陀螺仪】
			位置控制【电机编码器】
			安全【微调发射和自瞄发射都会进这个控制方式】
	Pitch轴PID初始化结构体包括：
			Pitch轴 位置-速度 环 【键鼠微调和基地自瞄模式】
			Pitch轴 角度-角速度 环 【遥控器和键鼠正常控制模式】
			Pitch轴 角度-角速度 环 【自瞄前哨站和自瞄基地装甲板模式下Vision】 Big Small 两套角度和同一套 角速度
								   【自瞄绿灯基地模式】 阶跃到1°转为位置控制
	因为Pitch轴在各个控制模式中，经常需要切换控制方式和PID参数，故建议每个控制模式都重新初始化一下控制方式和PID参数
--------------------------------------------------*/
// Pitch下降 电机CW 为正
PID_InitTypeDef  PID_Pitch_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.6,         
    .ki         = 0,     
    .kd         = 0,     
    .iOutMax    = 0,
    .outMax     = 600,//400,
};

// Pitch下降 电机CW 为正
PID_InitTypeDef  PID_Pitch_speed_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 10,         
    .ki         = 0.1,     
    .kd         = 12,     
    .iOutMax    = 2000,
    .outMax     = 12000,//8000,
};
//正常pitch
// Pitch向上为正
 PID_InitTypeDef  PID_Pitch_Angle_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 12,//10,//15,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 40,//25,//30,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 250,       // 200
};
// gy Pitch上升为负
 PID_InitTypeDef  PID_Pitch_Omega_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 140,//100,//70,    //80               //55, //70,  //260,          //150
    .ki         = 0.5,//0.08,         //0.2, //0, //0.8,  //0,         //  0.8
    .kd         = 225,//130,//100,          //80,  //20,        //100,         //120
    .iOutMax    = 6000,         //1500, //980,       //0,      //  1500
    .outMax     = 14000,            // 15000
};

//辅助吊射
 PID_InitTypeDef  PID_Pitch_Angle_init_Lob=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 15,//10,//15,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 40,//25,//30,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 250,       // 200
};

 PID_InitTypeDef  PID_Pitch_Omega_init_Lob=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 180,//100,//70,    //80               //55, //70,  //260,          //150
    .ki         = 0.1,//0.08,         //0.2, //0, //0.8,  //0,         //  0.8
    .kd         = 225,//130,//100,          //80,  //20,        //100,         //120
    .iOutMax    = 6000,         //1500, //980,       //0,      //  1500
    .outMax     = 14000,            // 15000
};


// 角度串角速度
// Pitch向上为正
 PID_InitTypeDef  PID_Pitch_Angle_Vision_big_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 35,//18,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 60,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 50,       // 200
};


// Pitch向上为正
 PID_InitTypeDef  PID_Pitch_Angle_Vision_small_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 12,//10,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 45,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 200,       // 200
};
// Pitch向上为正
 PID_InitTypeDef  PID_Pitch_Angle_Vision_near_small_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 12,//8,//10,    //22       //24, //9,      // 8   
    .ki         = 0,               //0.02,     
    .kd         = 40,   //45       //18, //5,     
    .iOutMax    = 8,
    .outMax     = 200,       // 200
};
// Pitch向上为正
 PID_InitTypeDef  PID_Pitch_Angle_Vision_near_big_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 16.5,//12,//10,    //22       //24, //9,      // 8   
    .ki         = 0,//0.25,               //0.02,     
    .kd         = 30,//40,   //45       //18, //5,     
    .iOutMax    = 30,
    .outMax     = 200,       // 200
};
// gy Pitch上升为负
 PID_InitTypeDef  PID_Pitch_Omega_Vision_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 150,//120,    //80               //55, //70,  //260,          //150
    .ki         = 0.25,         //0.2, //0, //0.8,  //0,         //  0.8
    .kd         = 200,          //80,  //20,        //100,         //120
    .iOutMax    = 3500,         //1500, //980,       //0,      //  1500
    .outMax     = 14000,            // 15000
};


//-------------------------图传两套PID--------------------------
PID_InitTypeDef  PID_ImageTrans_Change_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.2,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 0.5,//1,//0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Change_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 70,//100,//80,
    .ki         = 1,//0.6,
    .kd         = 60,//100,//80
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};

PID_InitTypeDef  PID_ImageTrans_Change_OutSide_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.15,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 0.35,//1,//0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Change_OutSide_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 60,//100,//80,
    .ki         = 1,//0.6,
    .kd         = 50,//100,//80,
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};


PID_InitTypeDef  PID_ImageTrans_Base_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.3,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 0.4,//1,//0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Base_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 50,//100,//80,
    .ki         = 0.7,//0.6,
    .kd         = 40,//100,//80,
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};

PID_InitTypeDef  PID_ImageTrans_Static_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.7,////0.8,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 0.35,//0.5,////0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Static_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 100,//80,//80,//100,//80,
    .ki         = 0.8,//1,//2,//0.6,
    .kd         = 80,//60,//80,//100,//80,
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};

PID_InitTypeDef  PID_ImageTrans_Static_OutSide_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.15,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 0.35,//1,//0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Static_OutSide_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 50,//100,//80,
    .ki         = 0.6,//0.6,
    .kd         = 40,//100,//80,
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};


PID_InitTypeDef  PID_ImageTrans_Static_OutSide_Up_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.175,//0.15,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 0.35,//1,//0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Static_OutSide_Up_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 50,//100,//80,
    .ki         = 0.6,//0.6,
    .kd         = 40,//100,//80,
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};


PID_InitTypeDef  PID_ImageTrans_Static_OutSide_Down_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.15,//0.15,//0.65,      // 0.6
    .ki         = 0.0,   // 0.0001                   
    .kd         = 1,//1,//0.5,        // 7
    .iOutMax    = 0,      // 500
    .outMax     = 2000,    // 20000
};

PID_InitTypeDef  PID_ImageTrans_Static_OutSide_Down_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 100,//50,//100,//80,
    .ki         = 0.6,//0.6,
    .kd         = 50,//0,//100,//80,
    .iOutMax    = 5000,
    .outMax     = 13000, //12000
};



static float PitchFeedForwardList[2][10] = {
    { 1500.0, 1500.0, 1200.0, 1500.0, 1200.0, 900.0 ,  800.0, 1300.0,  900.0, 1300.0}, // Up
    {-2200.0,-2400.0,-3000.0,-2300.0,-2100.0,-2200.0,-1400.0,-1600.0,-1800.0,-2200.0}, // Down
};

static float YawFeedForwardList[2][10] = {
    { 4500.0, 5500.0, 6000.0, 6500.0,  7000.0, 7500.0, 8000.0, 8500.0, 9000.0, 9500.0}, // Up
    { 4500.0, 5500.0, 6000.0, 6500.0,  7000.0, 7500.0, 8000.0, 8500.0, 9000.0, 9500.0}, // Down
    
    
};

GimbalCtrlHandle_TypeDef GimbalCtrlHandle = {0};


uint8_t plus_1 = 0;

static float PitchTargetLimit(void);
static void GimbalCtrl_MK(void);
static void GimbalCtrl_RC(void);
static void GimbalCtrl_Vision(void);

static float PitchCtrl_FeedForward(void);
static float PitchCtrl_AngleCtrl(void);
static float PitchCtrl_OmegaCtrl(void);
static float PitchCtrl_PositionCtrl(void);
static float PitchCtrl_SpeedCtrl(void);

static float YawCtrl_FeedForward(void);
static float YawCtrl_AngleCtrl(void);
static float YawCtrl_OmegaCtrl(void);
static float YawCtrl_AngleCtrl_Spin(void);
static float YawCtrl_AngleCtrl_Launch(void);
static float YawCtrl_PositionCtrl(void);
//static float YawCtrl_SpeedCtrl(void);

static float ImageTransCtrl_PositionCtrl(void);
static float ImageTransCtrl_SpeedCtrl(void);

float adjust_target_yaw_to_same_circle(float current_yaw, float target_yaw);
/* ============ 函数定义 ================= */
/**
  * @name   GimbalCtrlHandleInit
  * @brief  云台机构初始化
  * @call   External
  * @param  hGC 要进行初始化的云台机构
  * @RetVal NULL
  */
void GimbalCtrlHandleInit(GimbalCtrlHandle_TypeDef *hGC)
{
    hGC->AutoHomePitch          = AutoHomeStatus_Default;
    hGC->AutoHomeYaw            = AutoHomeStatus_Default;
    hGC->AutoHomeImageTrans     = AutoHomeStatus_Default;
    hGC->ImageTrans_State       = DeviceState_Offline;
    
    Pitch_SetCtrlMode(CtrlMode_safe);
    Yaw_SetCtrlMode(CtrlMode_safe);
    ImageTrans_SetCtrlMode(CtrlMode_safe);
    
    hGC->Pitch_AngTarget        = 0;
    hGC->Yaw_EncTarget          = YAW_FORWARD_CODER;
    hGC->ImageTrans_EncTarget   = motor_data.Gimbal_ImageTrans.sumPosition;
    
    hGC->PitchAngPerEnc         = (Pitch_AngLimit_Up - Pitch_AngLimit_Down) / 289712.0;//每1编码器对应多少的
}


/**
  * @name   Gimbal_AutoHome
  * @brief  云台机构归零
  * @call   External
  * @param  NULL
  * @RetVal NULL
  */
void Gimbal_AutoHome(void)
{
	
    uint16_t count = 0;
    while(hCtrl.icmReadyFlag == 0)
    {
        osDelay(1);
    }
    
    GimbalCtrlHandle.Pitch_AngTarget = 0;
    PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_init);
    PID_init(&motor_pid.Pitch_Omega, &PID_Pitch_Omega_init);
    
	while(GimbalCtrlHandle.AutoHomePitch != AutoHomeStatus_Ready)
    {
        static uint8_t count = 0;
        Pitch_SetCtrlMode(CtrlMode_angle);
        
        GimbalCtrlHandle.PitchPidOut = PitchCtrl_FeedForward() + PitchCtrl_AngleCtrl();
//        GimbalCtrlHandle.PitchPidOut = PitchCtrl_AngleCtrl();
        
        if(ABS(motor_pid.Pitch_Angle.err3[0]) < 1)
        {
            if(count > 10)
            {
                 GimbalCtrlHandle.AutoHomePitch = AutoHomeStatus_Ready;
            }          
            
            // 根据当前的编码器位置计算Pitch轴编码器限幅范围
            motor_data.Gimbal_Pitch.turns = 0;
            motor_data.Gimbal_Pitch.sumPosition = motor_data.Gimbal_Pitch.position;
			
            GimbalCtrlHandle.Pitch_EncTarget_Zero = motor_data.Gimbal_Pitch.sumPosition - (icmData.pitch_mahony * 13096) ;
            
            GimbalCtrlHandle.Pitch_EncLimit_Up = motor_data.Gimbal_Pitch.sumPosition - 255331;//258226;   //- 379759
            GimbalCtrlHandle.Pitch_EncLimit_Down = motor_data.Gimbal_Pitch.sumPosition + 34381; //+ 120424
            
            GimbalCtrlHandle.PitchPidOut = 0;
            
            count++;
        }
        CAN_TX_CAN2_0x1FF(0, GimbalCtrlHandle.PitchPidOut, 0, 0);
        osDelay(2);
    }
    
    motor_data.Gimbal_Yaw.turns = 0;
    motor_data.Gimbal_Yaw.sumPosition = motor_data.Gimbal_Yaw.position;
    GimbalCtrlHandle.Yaw_EncTarget = YAW_FORWARD_CODER;
    
	GimbalCtrlHandle.ImageTrans_PositionZero = 2886;//5963;
	GimbalCtrlHandle.ImageTrans_PositionMid = 4386;//6372;
	GimbalCtrlHandle.ImageTrans_PositionEnd = 4386;//6572;
	
    PID_init(&motor_pid.Yaw_position, &PID_Yaw_position_init);
    PID_init(&motor_pid.Yaw_speed, &PID_Yaw_speed_init);
	 
    PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_init);
    PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_init);
    
    PID_init(&motor_pid.Pitch_position, &PID_Pitch_position_init);
    PID_init(&motor_pid.Pitch_speed, &PID_Pitch_speed_init);
   
	PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Static_position_init);
    PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Static_speed_init);
	
	
}/* Gimbal_AutoHome() */

/**
  * @name   GimbalCtrl
  * @brief  Yaw轴控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
void GimbalCtrl(void)
{
    /* =========== 判断部分 =========== */
    switch(hCtrl.CtrlWay)
    {
        case CtrlWay_MK:   // 键鼠模式 
        {
            GimbalCtrl_MK();
//						GimbalCtrlHandle.Yaw_AngTarget_Agree = 0;
//					GimbalCtrlHandle.Yaw_AngTarget_Stop = 0;
            break;
        }
        case CtrlWay_RC:    // 遥控器模式
        {
            GimbalCtrl_RC();
			GimbalCtrlHandle.Yaw_AngTarget_Agree = 0;
			GimbalCtrlHandle.Yaw_AngTarget_Stop = 0;
			
            break;
        }
		case CtrlWay_Auto:
		{
            GimbalCtrl_Vision();
			break;
		}
        case CtrlWay_Safe:  // 安全模式
        {
			GimbalCtrlHandle.Yaw_AngTarget_Agree = 0;
			GimbalCtrlHandle.Yaw_AngTarget_Stop = 0;
			GimbalCtrlHandle.Record_First = 0;
			GimbalCtrlHandle.Pitch_First = 0;
            Pitch_SetCtrlMode(CtrlMode_safe);
            Yaw_SetCtrlMode(CtrlMode_safe);
            ImageTrans_SetCtrlMode(CtrlMode_safe);
            
            PID_cleardata(&motor_pid.Pitch_Buff_position);
            PID_cleardata(&motor_pid.Pitch_Buff_speed);
            PID_cleardata(&motor_pid.Pitch_Angle);
            PID_cleardata(&motor_pid.Pitch_Omega);
            PID_cleardata(&motor_pid.Pitch_position);
            PID_cleardata(&motor_pid.Pitch_speed);
            
            PID_cleardata(&motor_pid.Yaw_Buff_position);
            PID_cleardata(&motor_pid.Yaw_Buff_speed);
            PID_cleardata(&motor_pid.Yaw_Angle);
            PID_cleardata(&motor_pid.Yaw_Omega);
            PID_cleardata(&motor_pid.Yaw_position);
            PID_cleardata(&motor_pid.Yaw_speed);
            
            PID_cleardata(&motor_pid.ImageTrans_position);
            PID_cleardata(&motor_pid.ImageTrans_speed);
            
            GimbalCtrlHandle.PitchPidOut = 0;
            GimbalCtrlHandle.YawPidOut = 0;
            GimbalCtrlHandle.ImageTrans_PidOut = 0;
            
            break;
        }
        default:
        {
            Pitch_SetCtrlMode(CtrlMode_safe);
            Yaw_SetCtrlMode(CtrlMode_safe);
            ImageTrans_SetCtrlMode(CtrlMode_safe);
            
            PID_cleardata(&motor_pid.Pitch_Buff_position);
            PID_cleardata(&motor_pid.Pitch_Buff_speed);
            PID_cleardata(&motor_pid.Pitch_Angle);
            PID_cleardata(&motor_pid.Pitch_Omega);
            PID_cleardata(&motor_pid.Pitch_position);
            PID_cleardata(&motor_pid.Pitch_speed);
            
            PID_cleardata(&motor_pid.Yaw_Buff_position);
            PID_cleardata(&motor_pid.Yaw_Buff_speed);
            PID_cleardata(&motor_pid.Yaw_Angle);
            PID_cleardata(&motor_pid.Yaw_Omega);
            PID_cleardata(&motor_pid.Yaw_position);
            PID_cleardata(&motor_pid.Yaw_speed);
            
            PID_cleardata(&motor_pid.ImageTrans_position);
            PID_cleardata(&motor_pid.ImageTrans_speed);
            
            GimbalCtrlHandle.PitchPidOut = 0;
            GimbalCtrlHandle.YawPidOut = 0;
            GimbalCtrlHandle.ImageTrans_PidOut = 0;
            
            break;
        }
    }/* switch(hCtrl.CtrlWay) */
    
    
    /* =========== 控制部分 =========== */
    switch(GimbalCtrlHandle.Pitch_CtrlMode[0])
    {
        case CtrlMode_speed:
        {
            GimbalCtrlHandle.PitchPidOut = PitchCtrl_SpeedCtrl();
            break;
        }
        case CtrlMode_position:
        {
            GimbalCtrlHandle.PitchPidOut = PitchCtrl_PositionCtrl();
            break;
        }
        case CtrlMode_omega:
        {
            GimbalCtrlHandle.PitchPidOut = PitchCtrl_OmegaCtrl();
            break;
        }
        case CtrlMode_angle:
        {
            GimbalCtrlHandle.PitchPidOut =  PitchCtrl_AngleCtrl();//PitchCtrl_FeedForward() +
//            GimbalCtrlHandle.PitchPidOut = PitchCtrl_AngleCtrl();
            break;
        }
        case CtrlMode_safe:
        {
            GimbalCtrlHandle.PitchPidOut = 0;
            break;
        }
        default:
        {
            GimbalCtrlHandle.PitchPidOut = 0;
            break;
        }
    }/* Pitch */
    GimbalCtrlHandle.Yaw_AngTarget = adjust_target_yaw_to_same_circle(icmData.yaw,GimbalCtrlHandle.Yaw_AngTarget);
    switch(GimbalCtrlHandle.Yaw_CtrlMode[0])
    {
        case CtrlMode_speed:
        {
			if(GimbalCtrlHandle.DM_ctrl_Yaw == 0)
			{
				GimbalCtrlHandle.DM_ctrl_Yaw = 1;
			}
            GimbalCtrlHandle.YawPidOut = YawCtrl_SpeedCtrl();
            break;
        }
        case CtrlMode_position:
        {
			if(GimbalCtrlHandle.DM_ctrl_Yaw == 0)
			{
				GimbalCtrlHandle.DM_ctrl_Yaw = 1;
			}
            GimbalCtrlHandle.YawPidOut = YawCtrl_PositionCtrl();
            break;
        }
        case CtrlMode_omega:
        {
			if(GimbalCtrlHandle.DM_ctrl_Yaw == 0)
			{
				GimbalCtrlHandle.DM_ctrl_Yaw = 1;
			}
            GimbalCtrlHandle.YawPidOut = YawCtrl_OmegaCtrl();
            break;
        }
        case CtrlMode_angle:
        {
			if(GimbalCtrlHandle.DM_ctrl_Yaw == 0)
			{
				GimbalCtrlHandle.DM_ctrl_Yaw = 1;
			}
            GimbalCtrlHandle.YawPidOut = YawCtrl_AngleCtrl();// + YawCtrl_FeedForward();
//            GimbalCtrlHandle.YawPidOut = Data_Limit(GimbalCtrlHandle.YawPidOut,-motor_pid.Yaw_Omega.outMax,motor_pid.Yaw_Omega.outMax);
            break;
        }
        case CtrlMode_safe:
        {
			GimbalCtrlHandle.DM_ctrl_Yaw = 0;
            GimbalCtrlHandle.YawPidOut = 0;
            break;
        }
        default:
        {
			GimbalCtrlHandle.DM_ctrl_Yaw = 0;
            GimbalCtrlHandle.YawPidOut = 0;
            break;
        }
    }/* Yaw */
    
    switch(GimbalCtrlHandle.ImageTrans_CtrlMode[0])
    {
        case CtrlMode_position:
        {
			if(GimbalCtrlHandle.DM_ctrl_Image == 0)
			{
				GimbalCtrlHandle.DM_ctrl_Image = 1;
			}
			GimbalCtrlHandle.ImageTrans_PidOut = ImageTransCtrl_PositionCtrl();
            break;
        }
        case CtrlMode_speed:
        {
			if(GimbalCtrlHandle.DM_ctrl_Image == 0)
			{
				GimbalCtrlHandle.DM_ctrl_Image = 1;
			}
            GimbalCtrlHandle.ImageTrans_PidOut = ImageTransCtrl_SpeedCtrl();
            break;
        }
        case CtrlMode_safe:
        {
			GimbalCtrlHandle.DM_ctrl_Image = 0;
            GimbalCtrlHandle.ImageTrans_PidOut = 0;
            break;
        }
        default:
        {
			GimbalCtrlHandle.DM_ctrl_Image = 0;
            GimbalCtrlHandle.ImageTrans_PidOut = 0;
            break;
        }
    }  
	
	if (GimbalCtrlHandle.Pitch_No_OutPut == 1 && (hCtrl.CtrlWay == CtrlWay_MK || hCtrl.CtrlWay == CtrlWay_Auto))
	{
		GimbalCtrlHandle.PitchPidOut = 0;
	}
}/* GimbalCtrl() */


/**
  * @name   PitchTargetLimit
  * @brief  对Ptich轴的期望进行限幅
  * @call   Internal
  * @param  void
  * @RetVal 经过限幅后的期望角度
  */
static float PitchTargetLimit(void)
{
    static double AngleLimit_Up = 0, AngleLimit_Down = 0;
    float  TargetAngle = 0;

    // 先通过编码器值来计算出当前状态下的有效范围
    AngleLimit_Up = (motor_data.Gimbal_Pitch.sumPosition - GimbalCtrlHandle.Pitch_EncLimit_Up) * GimbalCtrlHandle.PitchAngPerEnc \
                    + icmData.pitch_mahony;
    
    AngleLimit_Down =(motor_data.Gimbal_Pitch.sumPosition - GimbalCtrlHandle.Pitch_EncLimit_Down) * GimbalCtrlHandle.PitchAngPerEnc \
                    + icmData.pitch_mahony; //18
    
    
    TargetAngle = Data_Limit(GimbalCtrlHandle.Pitch_AngTarget, AngleLimit_Down, AngleLimit_Up);
    
    return TargetAngle;
}


/**
  * @name   GimbalCtrl_MK
  * @brief  键鼠模式下的云台控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static void GimbalCtrl_MK(void)
{ 
//	// 狙击自瞄模式
//	if (hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision)
//	{
//		GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//		GimbalCtrl_Vision();
//	}
//    // 狙击模式
//    else if (hCtrl.SnipeSwitch == SnipeSwitch_ON || hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision_OK)
//    {
//        /* ==== 狙击模式说明 ====
//         * 本模式下云台通过电机编码器实现闭环，Pitch和Yaw可以通过鼠标移动和WASD微调
//         */
//		
//        // 设置控制模式
//        Pitch_SetCtrlMode(CtrlMode_position);
//        Yaw_SetCtrlMode(CtrlMode_position);
//        
//        // 计较当前与历史控制模式，判断是否是模式切换的临界态
//        // 若为临界态则将电机的编码器值设置为新的期望值
//        if(GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1])
//        {
//            GimbalCtrlHandle.Pitch_EncTarget = motor_data.Gimbal_Pitch.sumPosition;
//        }
//        if(GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
//        {
//            GimbalCtrlHandle.Yaw_EncTarget = motor_data.Gimbal_Yaw.sumPosition;
//        }
//          
//		GimbalCtrlHandle.Record_Pitch_No_Output = 1;
//		
//        // Pitch轴控制
//        // 单击
//        if(Key_GetState_KeyID(Key_W) == KeyState_SinglePressed || Key_GetState_KeyID(Key_W) == KeyState_SinglePressedLong || Key_GetState_KeyID(Key_W) == KeyState_DoublePressed)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Pitch_EncTarget -= 5;
//        }
//        else if(Key_GetState_KeyID(Key_W) == KeyState_DoublePressedLong)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Pitch_EncTarget -= 20;
//        }
//        // 长按
//        if(Key_GetState_KeyID(Key_S) == KeyState_SinglePressed || Key_GetState_KeyID(Key_S) == KeyState_SinglePressedLong || Key_GetState_KeyID(Key_S) == KeyState_DoublePressed)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Pitch_EncTarget += 5;
//        }
//        else if(Key_GetState_KeyID(Key_S) == KeyState_DoublePressedLong)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Pitch_EncTarget += 20;
//        }        
//        // Yaw轴控制
//        // 单击
//        if(Key_GetState_KeyID(Key_A) == KeyState_SinglePressed || Key_GetState_KeyID(Key_A) == KeyState_SinglePressedLong || Key_GetState_KeyID(Key_A) == KeyState_DoublePressed)
//        {
//						GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Yaw_EncTarget += 0.03;
//        }
//        else if(Key_GetState_KeyID(Key_A) == KeyState_DoublePressedLong)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Yaw_EncTarget += 0.2;
//        }
//        // 长按
//        if(Key_GetState_KeyID(Ke y_D) == KeyState_SinglePressed || Key_GetState_KeyID(Key_D) == KeyState_SinglePressedLong || Key_GetState_KeyID(Key_D) == KeyState_DoublePressed)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Yaw_EncTarget -= 0.03;
//        }
//        else if(Key_GetState_KeyID(Key_D) == KeyState_DoublePressedLong)
//        {
//			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
//            GimbalCtrlHandle.Yaw_EncTarget -= 0.2;
//        }
//        GimbalCtrlHandle.Pitch_EncTarget = Data_Limit(GimbalCtrlHandle.Pitch_EncTarget, GimbalCtrlHandle.Pitch_EncLimit_Up, GimbalCtrlHandle.Pitch_EncLimit_Down);
//    
//		GimbalCtrlHandle.Record_First = 0;
//		GimbalCtrlHandle.Pitch_First = 0;
//		GimbalCtrlHandle.Pitch_End = 0;

//	}
    // 自瞄模式
    if (hCtrl.VisionSwitch == Vision_ON)
    {       
		PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_init_Lob);
		PID_init(&motor_pid.Pitch_Omega, &PID_Pitch_Omega_init_Lob);
		PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_init);
		PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_init);
		GimbalCtrlHandle.Record_Pitch_No_Output = 0;		
        GimbalCtrl_Vision();
    }
	//微调模式
	else if(GimbalCtrlHandle.Fine_Tune == 1)
	{
		Pitch_SetCtrlMode(CtrlMode_position);
		Yaw_SetCtrlMode(CtrlMode_position);
		
		if(GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1])
        {
            GimbalCtrlHandle.Pitch_EncTarget = motor_data.Gimbal_Pitch.sumPosition;
        }
        if(GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
        {
            GimbalCtrlHandle.Yaw_EncTarget = motor_data.Gimbal_Yaw.sumPosition;
        }
		//锁住后细调
		if (Key_GetRealState_KeyID(Key_W) == KeyState_Pressed)
		{
			GimbalCtrlHandle.Pitch_EncTarget -= 10;
			if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
			{
				GimbalCtrlHandle.Pitch_EncTarget -= 50;
			}
		}
		if (Key_GetRealState_KeyID(Key_S) == KeyState_Pressed)
		{
			GimbalCtrlHandle.Pitch_EncTarget += 10;
			if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
			{
				GimbalCtrlHandle.Pitch_EncTarget += 50;
			}
		}
		if (Key_GetRealState_KeyID(Key_A) == KeyState_Pressed)
		{
			GimbalCtrlHandle.Yaw_EncTarget += 0.1;
			if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
			{
				GimbalCtrlHandle.Yaw_EncTarget += 0.5;
			}
		}
		if (Key_GetRealState_KeyID(Key_D) == KeyState_Pressed)
		{
			GimbalCtrlHandle.Yaw_EncTarget -= 0.1;
			if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
			{
				GimbalCtrlHandle.Yaw_EncTarget -= 0.5;
			}
		}
		
	}
    // 正常模式
    else 
    {

		// 设置控制模式
		Pitch_SetCtrlMode(CtrlMode_angle);

		Yaw_SetCtrlMode(CtrlMode_angle);
		GimbalCtrlHandle.Yaw_AngTarget_Stop = 0;
		GimbalCtrlHandle.Yaw_AngTarget_Agree = 0;
		GimbalCtrlHandle.Yaw_Out_Record = 0;
		PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_init);
		PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_init);
		PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_init);
		PID_init(&motor_pid.Pitch_Omega, &PID_Pitch_Omega_init);
		
		GimbalCtrlHandle.Record_Pitch_No_Output = 0;
		GimbalCtrlHandle.Record_First = 0;		
		GimbalCtrlHandle.Pitch_First = 0;
		GimbalCtrlHandle.Pitch_End = 0;

        
        // 计较当前与历史控制模式，判断是否是模式切换的临界态
        // 若为临界态则将陀螺仪的当前值值设置为新的期望值
        if(GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1])
        {
            GimbalCtrlHandle.Pitch_AngTarget = icmData.pitch_mahony;
        }
        if(GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
        {
            GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
        }
        
        if(0x04 == (hCtrl.Gimbal_ChangeDir & 0x04))//0100
        {
            hCtrl.Gimbal_ChangeDir &= ~0x04;//清除0100
            
            GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw + 180; // 加减速等动作可能会导致yaw积分多一点
        }
        else if(0x01 == (hCtrl.Gimbal_ChangeDir & 0x01))//0001
        {
            if(ABS(GimbalCtrlHandle.Yaw_AngTarget - icmData.yaw) < 5.0)
            {
                hCtrl.Gimbal_ChangeDir = 0;
            }
        }
        
        // Pitch轴控制
        GimbalCtrlHandle.Pitch_AngTarget += (rc_ctrl.mouse.y * 0.25 + rc_ctrl.mouse.y_last * 0.75) * 0.0010;
        
        // Yaw轴控制
        GimbalCtrlHandle.Yaw_AngTarget   -= (rc_ctrl.mouse.x * 0.25 + rc_ctrl.mouse.x_last * 0.75) * 0.0016;
               
//        // 根据绝对角度进行限幅 无法处理底盘倾斜的情况
//        GimbalCtrlHandle.Pitch_AngTarget = Data_Limit(GimbalCtrlHandle.Pitch_AngTarget, Pitch_AngLimit_Down, Pitch_AngLimit_Up);
        
        // 根据编码器值计算当前情况下的欧拉角范围
        GimbalCtrlHandle.Pitch_AngTarget = PitchTargetLimit();
    }
}/* GimbalCtrl_MK() */

/**
  * @name   GimbalCtrl_RC
  * @brief  遥控器模式下的云台控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static void GimbalCtrl_RC(void)
{
    
    // 设置控制模式
    Pitch_SetCtrlMode(CtrlMode_angle);
    Yaw_SetCtrlMode(CtrlMode_angle);
	
	PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_init);
	PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_init);
	PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_init);
	PID_init(&motor_pid.Pitch_Omega, &PID_Pitch_Omega_init);
    
    GimbalCtrlHandle.Record_First = 0;
	GimbalCtrlHandle.Pitch_First = 0;
	GimbalCtrlHandle.Record_Pitch_No_Output = 0;
	GimbalCtrlHandle.Pitch_End = 0;

    // 计较当前与历史控制模式，判断是否是模式切换的临界态
    // 若为临界态则将陀螺仪的当前值值设置为新的期望值
    if(GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1] || hCtrl.CtrlWay != hCtrl.CtrlWay_Last)
    {
        GimbalCtrlHandle.Pitch_AngTarget = icmData.pitch_mahony;
    }
    if(GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1] || hCtrl.CtrlWay != hCtrl.CtrlWay_Last)
    {
        GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
    }
    

	
    // Pitch轴控制
    if(ABS(rc_ctrl.rc.ch[3]) > 30)
    {
        GimbalCtrlHandle.Pitch_AngTarget += (float)rc_ctrl.rc.ch[3] / 2400.0;   // 2400.0
    }
    
    // Yaw轴控制
    if(ABS(rc_ctrl.rc.ch[2]) > 30)
	{
        GimbalCtrlHandle.Yaw_AngTarget   -= (float)rc_ctrl.rc.ch[2] / 2000.0;
    }
    
    if(0x04 == (hCtrl.Gimbal_ChangeDir & 0x04))//0100
    {
        hCtrl.Gimbal_ChangeDir &= ~0x04;
        
        GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw + 180; // 加减速等动作可能会导致yaw积分多一点
    }
    else if(0x01 == (hCtrl.Gimbal_ChangeDir & 0x01))//0001
    {
        if(ABS(GimbalCtrlHandle.Yaw_AngTarget - icmData.yaw) < 5.0)
        {
            hCtrl.Gimbal_ChangeDir = 0;
        }
    }
    
//    // 根据绝对角度进行限幅 无法处理底盘倾斜的情况
//    GimbalCtrlHandle.Pitch_AngTarget = Data_Limit(GimbalCtrlHandle.Pitch_AngTarget, Pitch_AngLimit_Down, Pitch_AngLimit_Up);
    
    // 根据编码器值计算当前情况下的欧拉角范围
    GimbalCtrlHandle.Pitch_AngTarget = PitchTargetLimit();
    
}/* GimbalCtrl_RC() */

/**
  * @name   PitchCtrl_FeedForward
  * @brief  Pitch轴前馈控制
  * @call   Internal
  * @param  NULL
  * @RetVal Pitch轴前馈输出值
  */
static float PitchCtrl_FeedForward(void)
{ 
    float deadline = 0.00;
    float RetVal = 0;
    int32_t stepA = 0;
    float stepB = 0;
    
    
    stepA = (icmData.pitch_mahony - Pitch_AngLimit_Down) / (Pitch_AngLimit_Up - Pitch_AngLimit_Down) * 10;
    stepB = (icmData.pitch_mahony - Pitch_AngLimit_Down) / (Pitch_AngLimit_Up - Pitch_AngLimit_Down) * 10.0;
    
    stepA = Data_Limit(stepA, 0, 9);
    stepB = Data_Limit(stepB, 0, 9);
    
    stepB = stepB - stepA;
    
    if(motor_pid.Pitch_Angle.err3[0] > 0.05)       // Down
    {
		RetVal = -3000;//-4600;//-2000;
//        RetVal = PitchFeedForwardList[1][stepA] + (PitchFeedForwardList[1][Data_Limit(stepA + 1, 0, 9)] - PitchFeedForwardList[1][stepA]) * stepB;
    }
    else if(motor_pid.Pitch_Angle.err3[0] < -0.05)  // Up
    {
		RetVal = 1600;//3000;//1300;
//        RetVal = PitchFeedForwardList[0][stepA] + (PitchFeedForwardList[0][Data_Limit(stepA - 1, 0, 9)] - PitchFeedForwardList[0][stepA]) * stepB;
    }
	
    return RetVal * 0.8;

}

/**
  * @name   YawCtrl_FeedForward
  * @brief  Yaw轴前馈控制
  * @call   Internal
  * @param  NULL
  * @RetVal Yaw轴前馈输出值
  */
static float YawCtrl_FeedForward(void)
{ 
    float deadline = 0;
    float RetVal = 0;
    int32_t stepA = 0;
    float stepB = 0;
    
    deadline = 10;
    
    stepA = motor_pid.Yaw_Omega.set / motor_pid.Yaw_Angle.outMax * 10;
    stepB = motor_pid.Yaw_Omega.set / motor_pid.Yaw_Angle.outMax * 10.0;
    
    stepA = Data_Limit(stepA, -9, 9);
    stepB = Data_Limit(stepB, -9, 9);
    
    stepB = ABS(stepB - stepA);
    stepA = ABS(stepA);
    
    if(motor_pid.Yaw_Omega.set > deadline)       // +
    {
        RetVal = YawFeedForwardList[1][stepA] + (YawFeedForwardList[1][Data_Limit(stepA + 1, 0, 9)] - YawFeedForwardList[1][stepA]) * stepB;
    }
    else if(motor_pid.Yaw_Omega.set < -deadline)  // -
    {
        RetVal = -YawFeedForwardList[0][stepA] - (YawFeedForwardList[0][Data_Limit(stepA + 1, 0, 9)] - YawFeedForwardList[0][stepA]) * stepB;
    }
    
    return RetVal;
}

/**
  * @name   PitchCtrl_AngleCtrl
  * @brief  Pitch轴的角度控制
  * @call   Internal
  * @param  NULL
  * @RetVal Pitch轴角度控制输出值
  */
static float PitchCtrl_AngleCtrl(void)
{
    static uint8_t LoopCount = 0;
    if(LoopCount++ % 2 == 0)
    {
        PID_calc(&motor_pid.Pitch_Angle, GimbalCtrlHandle.Pitch_AngTarget, icmData.pitch_mahony);
        GimbalCtrlHandle.Pitch_OmeTarget = -motor_pid.Pitch_Angle.out;
    }
    
    PID_calc(&motor_pid.Pitch_Omega, GimbalCtrlHandle.Pitch_OmeTarget, icmData.gy);
    
    return motor_pid.Pitch_Omega.out;
}

/**
  * @name   PitchCtrl_OmegaCtrl
  * @brief  Pitch轴的角速度控制
  * @call   Internal
  * @param  NULL
  * @RetVal Pitch轴角速度控制输出值
  */
static float PitchCtrl_OmegaCtrl(void)
{
    PID_calc(&motor_pid.Pitch_Omega, GimbalCtrlHandle.Pitch_OmeTarget, -icmData.gy);
    
    return -motor_pid.Pitch_Omega.out;
}

/**
  * @name   PitchCtrl_PositionCtrl
  * @brief  Pitch轴的位置控制
  * @call   Internal
  * @param  NULL
  * @RetVal Pitch轴电机位置控制输出值
  */
static float PitchCtrl_PositionCtrl(void)
{
    static uint8_t LoopCount = 0;
    
    if(LoopCount++ % 2 == 0)
    {
        motor_data.Gimbal_Pitch.positionTarget = GimbalCtrlHandle.Pitch_EncTarget;
        PID_calc(&motor_pid.Pitch_position, motor_data.Gimbal_Pitch.positionTarget, motor_data.Gimbal_Pitch.sumPosition);
        
        GimbalCtrlHandle.Pitch_SpdTarget = motor_pid.Pitch_position.out;
        motor_data.Gimbal_Pitch.speedTarget = motor_pid.Pitch_position.out;
    }
    
    PID_calc(&motor_pid.Pitch_speed, motor_data.Gimbal_Pitch.speedTarget, motor_data.Gimbal_Pitch.speed);
    
    return motor_pid.Pitch_speed.out;
}

/**
  * @name   PitchCtrl_SpeedCtrl
  * @brief  Pitch轴的速度控制
  * @call   Internal
  * @param  NULL
  * @RetVal Pitch轴电机速度控制输出值
  */
static float PitchCtrl_SpeedCtrl(void)
{
    motor_data.Gimbal_Pitch.speedTarget = GimbalCtrlHandle.Pitch_SpdTarget;//
    PID_calc(&motor_pid.Pitch_speed, motor_data.Gimbal_Pitch.speedTarget, motor_data.Gimbal_Pitch.speed);
    
    return motor_pid.Pitch_speed.out;    
}


/**
  * @name   YawCtrl_AngleCtrl
  * @brief  Yaw轴的角度控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static float YawCtrl_AngleCtrl(void)
{
    static uint8_t LoopCount = 0;
    if(LoopCount++ % 2 == 0)
    {
        PID_calc(&motor_pid.Yaw_Angle, GimbalCtrlHandle.Yaw_AngTarget, icmData.yaw);
        GimbalCtrlHandle.Yaw_OmeTarget = motor_pid.Yaw_Angle.out;
    }
	
//    PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_init);
    PID_calc(&motor_pid.Yaw_Omega, GimbalCtrlHandle.Yaw_OmeTarget, icmData.gz);
    
    return motor_pid.Yaw_Omega.out;
}


/**
  * @name   YawCtrl_OmegaCtrl
  * @brief  Yaw轴的角速度控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static float YawCtrl_OmegaCtrl(void)
{
	PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_init);

    PID_calc(&motor_pid.Yaw_Omega, GimbalCtrlHandle.Yaw_OmeTarget, icmData.gz);
    
    return motor_pid.Yaw_Omega.out;
}
/**
  * @name   YawCtrl_OmegaCtrl_Spin
  * @brief  Yaw轴的角速度控制(小陀螺)
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static float YawCtrl_OmegaCtrl_Spin(void)
{

    PID_calc(&motor_pid.Yaw_Omega_spin, GimbalCtrlHandle.Yaw_OmeTarget, icmData.gz);
    
    return -motor_pid.Yaw_Omega_spin.out;
}

/**
  * @name   YawCtrl_PositionCtrl
  * @brief  Yaw轴的位置控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static float YawCtrl_PositionCtrl(void)
{
    static uint8_t LoopCount = 0;
    
	if (GimbalCtrlHandle.lob_shot == 1 || hCtrl.CtrlWay == CtrlWay_Auto)//GimbalCtrlHandle.lob_shot == 1 ||////(hCtrl.SnipeSwitch == SnipeSwitch_ON || hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision_OK || hCtrl.CtrlWay == CtrlWay_Auto)
	{
		motor_data.Gimbal_Yaw.positionTarget = floor(GimbalCtrlHandle.Yaw_EncTarget);
		PID_calc(&motor_pid.Yaw_position, motor_data.Gimbal_Yaw.positionTarget, motor_data.Gimbal_Yaw.sumPosition);
		
		GimbalCtrlHandle.Yaw_SpdTarget = motor_pid.Yaw_position.out;
		PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Spine_Omega_init);
		PID_calc(&motor_pid.Yaw_Omega, GimbalCtrlHandle.Yaw_SpdTarget, icmData.gz);

		return motor_pid.Yaw_Omega.out;
	}
	else
	{
		if(LoopCount++ % 2 == 0)
		{
			motor_data.Gimbal_Yaw.positionTarget = floor(GimbalCtrlHandle.Yaw_EncTarget);//GimbalCtrlHandle.Yaw_EncTarget
			PID_calc(&motor_pid.Yaw_position, motor_data.Gimbal_Yaw.positionTarget, motor_data.Gimbal_Yaw.sumPosition);
			
			GimbalCtrlHandle.Yaw_SpdTarget = motor_pid.Yaw_position.out;
			motor_data.Gimbal_Yaw.speedTarget = motor_pid.Yaw_position.out;
		}
		
		PID_calc(&motor_pid.Yaw_speed, motor_data.Gimbal_Yaw.speedTarget, motor_data.Gimbal_Yaw.speed);
		    
		return motor_pid.Yaw_speed.out;
    }
	
}

/**
  * @name   YawCtrl_SpeedCtrl
  * @brief  Yaw轴的速度控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
float YawCtrl_SpeedCtrl(void)
{
    motor_data.Gimbal_Yaw.speedTarget = GimbalCtrlHandle.Yaw_SpdTarget;
    PID_calc(&motor_pid.Yaw_speed, motor_data.Gimbal_Yaw.speedTarget, motor_data.Gimbal_Yaw.speed);
    
    return motor_pid.Yaw_speed.out;    
}

/**
  * @name   ImageTransCtrl_PositionCtrl
  * @brief  图传Pitch轴的位置控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static float ImageTransCtrl_PositionCtrl(void)
{
    static uint8_t LoopCount = 0;

//	if (hCtrl.VisionMode == VisionMode_Base_LED && hCtrl.VisionSwitch == Vision_ON)
//	{
//		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Base_speed_init);
//		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Base_position_init);		
//	}
//	else if (ABS(motor_data.Gimbal_ImageTrans.positionTarget - motor_data.Gimbal_ImageTrans.position) > 10)
//	{
//		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Change_speed_init);
//		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Change_position_init);
//	}
//	else
//	{
//		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Base_speed_init);
//		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Base_position_init);		
//	}
	
	if (hCtrl.VisionMode == VisionMode_Base_LED && hCtrl.VisionSwitch == Vision_ON)
	{
		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Base_speed_init);
		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Base_position_init);                
	}
	else if (ABS(motor_data.Gimbal_ImageTrans.positionTarget - motor_data.Gimbal_ImageTrans.position) > 10 
			&& LaunchCtrlHandle.Sight_EncTarget == LaunchCtrlHandle.Sight_PositionZero)
	{
		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Change_speed_init);
		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Change_position_init);
	}
	else if (GimbalCtrlHandle.ImageTrans_EncTarget == GimbalCtrlHandle.ImageTrans_PositionMid)
	{
		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Static_OutSide_Up_speed_init);
		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Static_OutSide_Up_position_init);                
	}
	else if (ABS(motor_data.Gimbal_ImageTrans.positionTarget - motor_data.Gimbal_ImageTrans.position) > 10 
			&& LaunchCtrlHandle.Sight_EncTarget == LaunchCtrlHandle.Sight_PositionEnd)
	{
		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Change_OutSide_speed_init);
		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Change_OutSide_position_init);
	}
	else if (GimbalCtrlHandle.ImageTrans_EncTarget == GimbalCtrlHandle.ImageTrans_PositionZero)
	{
		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Static_OutSide_Down_speed_init);
		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Static_OutSide_Down_position_init);                
	}
	else
	{
		PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Base_speed_init);
		PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Base_position_init);        
	}
	
    if(LoopCount++ % 2 == 0)
    {
        motor_data.Gimbal_ImageTrans.positionTarget = GimbalCtrlHandle.ImageTrans_EncTarget;
        PID_calc(&motor_pid.ImageTrans_position, motor_data.Gimbal_ImageTrans.positionTarget, motor_data.Gimbal_ImageTrans.position);
        
        GimbalCtrlHandle.ImageTrans_SpdTarget = motor_pid.ImageTrans_position.out;
        motor_data.Gimbal_ImageTrans.speedTarget = motor_pid.ImageTrans_position.out;
    }
    
    PID_calc(&motor_pid.ImageTrans_speed, motor_data.Gimbal_ImageTrans.speedTarget, motor_data.Gimbal_ImageTrans.f_speed);
	
	if (LaunchCtrlHandle.Sight_EncTarget == LaunchCtrlHandle.Sight_PositionZero)
	{
		if (motor_data.Gimbal_ImageTrans.positionTarget - motor_data.Gimbal_ImageTrans.position >= 1)
		{
			motor_pid.ImageTrans_speed.out += 50;
		}
		else if (motor_data.Gimbal_ImageTrans.positionTarget - motor_data.Gimbal_ImageTrans.position <= -1)
		{
			motor_pid.ImageTrans_speed.out -= 50;
		}
	}
    
    return motor_pid.ImageTrans_speed.out;
}

/**
  * @name   ImageTransCtrl_SpeedCtrl
  * @brief  图传Pitch轴的速度控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static float ImageTransCtrl_SpeedCtrl(void)
{
    motor_data.Gimbal_ImageTrans.speedTarget = GimbalCtrlHandle.ImageTrans_SpdTarget;
    PID_calc(&motor_pid.ImageTrans_speed, motor_data.Gimbal_ImageTrans.speedTarget, motor_data.Gimbal_ImageTrans.f_speed);
    
    return motor_pid.ImageTrans_speed.out;    
}

/**
  * @name   ImageTrans_Ctrl
  * @brief  图传的控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
void ImageTrans_Ctrl(void)
{
	static uint8_t Image_First = 0;
	static int16_t Image_EncTarget = 0;
    ImageTrans_SetCtrlMode(CtrlMode_position);
    
    if (GimbalCtrlHandle.ImageTrans_CtrlMode[0] == CtrlMode_safe || hCtrl.CtrlWay == CtrlWay_Safe)
    {
        PID_cleardata(&motor_pid.ImageTrans_position);
        PID_cleardata(&motor_pid.ImageTrans_speed);
        GimbalCtrlHandle.ImageTrans_PidOut = 0;
        
        return;
    }
    
    if (GimbalCtrlHandle.ImageTrans_State == ImageTransState_Start)
    {
        GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionZero;
    }
    if (GimbalCtrlHandle.ImageTrans_State == ImageTransState_Mid)
    {
        GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionMid;
    }
	if (GimbalCtrlHandle.ImageTrans_State == ImageTransState_End)
    {
        GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionEnd;
    }

    
	// 自瞄基地 
	if (hCtrl.VisionMode == VisionMode_Base_LED 
		&& hCtrl.VisionSwitch == Vision_ON 
		&& (GimbalCtrlHandle.Record_First == 1 || VisionData.IdentifyFlag == 1)
		&& (hCtrl.SnipeSwitch != SnipeSwitch_ON && hCtrl.SnipeSwitch != SnipeSwitch_ON_Vision_OK))
	{
		Image_First = 0;
		GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionZero + icmData.pitch_mahony * 22;
		
		GimbalCtrlHandle.ImageTrans_EncTarget = Data_Limit(GimbalCtrlHandle.ImageTrans_EncTarget, GimbalCtrlHandle.ImageTrans_PositionZero, GimbalCtrlHandle.ImageTrans_PositionEnd);
	}
	else if (hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision_OK && Image_First == 0 && hCtrl.VisionMode == VisionMode_Base_LED)
	{
		Image_First = 1;
		Image_EncTarget = GimbalCtrlHandle.ImageTrans_PositionZero + icmData.pitch_mahony * 22;
		GimbalCtrlHandle.ImageTrans_EncTarget = Data_Limit(GimbalCtrlHandle.ImageTrans_EncTarget, GimbalCtrlHandle.ImageTrans_PositionZero, GimbalCtrlHandle.ImageTrans_PositionEnd);
	}
	else if (hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision_OK && Image_First == 1)
	{
		GimbalCtrlHandle.ImageTrans_EncTarget = Image_EncTarget;
		GimbalCtrlHandle.ImageTrans_EncTarget = Data_Limit(GimbalCtrlHandle.ImageTrans_EncTarget, GimbalCtrlHandle.ImageTrans_PositionZero, GimbalCtrlHandle.ImageTrans_PositionEnd);		
	}
    
	if (hCtrl.SnipeSwitch != SnipeSwitch_ON_Vision_OK)
	{
		Image_EncTarget = 0;
		Image_First = 0;
	}
	
    if(GimbalCtrlHandle.ImageTrans_CtrlMode[0] == CtrlMode_position)     // 位置
    {
        GimbalCtrlHandle.ImageTrans_PidOut = ImageTransCtrl_PositionCtrl();
    }
    else if(GimbalCtrlHandle.ImageTrans_CtrlMode[0] == CtrlMode_speed)
    {
        GimbalCtrlHandle.ImageTrans_PidOut = ImageTransCtrl_SpeedCtrl();
    }
}

/**
  * @name   ImageTrans_Ctrl
  * @brief  图传的校准
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
void ImageTrans_AutoHome(void)
{
    static uint8_t LockCount;
    int16_t flag;
    
    GimbalCtrlHandle.ImageTrans_State = Device_GetState(DeviceID_Motor_ImageTrans);
    GimbalCtrlHandle.ConflictImage = 0;
    
//    GimbalCtrlHandle.ImageTrans_State = Device_GetState(DeviceID_Motor_ImageTrans);
    while(GimbalCtrlHandle.ImageTrans_State !=  DeviceState_Online)
    {
        GimbalCtrlHandle.AutoHomeImageTrans = AutoHomeStatus_Default;
        GimbalCtrlHandle.ImageTrans_State = DeviceState_Offline;
        GimbalCtrlHandle.ImageTrans_State = Device_GetState(DeviceID_Motor_ImageTrans);
        
        osDelay(2);
    }
    

    while(GimbalCtrlHandle.AutoHomeImageTrans != AutoHomeStatus_Ready)
    {
        if(GimbalCtrlHandle.AutoHomeImageTrans == AutoHomeStatus_Default)
        {
            PID_cleardata(&motor_pid.Sight_speed);

            // 设置校准过程中要使用的PID参数
            motor_pid.ImageTrans_speed.mode     = PID_MODE_POSITION;
            motor_pid.ImageTrans_speed.kp       = 10.0;
            motor_pid.ImageTrans_speed.ki       = 0.009;
            motor_pid.ImageTrans_speed.kd       = 5;
            motor_pid.ImageTrans_speed.iOutMax  = 2000;// 2000
            motor_pid.ImageTrans_speed.outMax   = 5000;// 7000

            // 设置找零过程中的速度
            GimbalCtrlHandle.ImageTrans_SpdTarget = -1200;
            // 设为速度控制模式
            ImageTrans_SetCtrlMode(CtrlMode_speed);
            
            LockCount = 0;
            GimbalCtrlHandle.AutoHomeImageTrans = AutoHomeStatus_Phase_1;
        }
        
        if(GimbalCtrlHandle.AutoHomeImageTrans == AutoHomeStatus_Phase_1)
        {
            if(ABS(motor_pid.ImageTrans_speed.iOut) >= motor_pid.ImageTrans_speed.iOutMax)
            {
                LockCount++;
            }
            if(LockCount > 10)
            {
              
                // 将当前位置设为图传零点并得出图传的不同位置需要
                motor_data.Gimbal_ImageTrans.turns = 0;
                motor_data.Gimbal_ImageTrans.sumPosition = motor_data.Gimbal_ImageTrans.position;
//                GimbalCtrlHandle.ImageTrans_PositionZero = motor_data.Gimbal_ImageTrans.position - 30000;
//                GimbalCtrlHandle.ImageTrans_PositionMid  = GimbalCtrlHandle.ImageTrans_PositionZero - 1249000;
//                GimbalCtrlHandle.ImageTrans_PositionEnd  = GimbalCtrlHandle.ImageTrans_PositionZero - 3320000;
                GimbalCtrlHandle.ImageTrans_PositionZero = motor_data.Gimbal_ImageTrans.position + 18559;
                GimbalCtrlHandle.ImageTrans_PositionMid  = GimbalCtrlHandle.ImageTrans_PositionZero + 9500;// 1249000;
                GimbalCtrlHandle.ImageTrans_PositionEnd  = GimbalCtrlHandle.ImageTrans_PositionZero + 18400;//18011;
                GimbalCtrlHandle.ImageTrans_PositionEndEnd = GimbalCtrlHandle.ImageTrans_PositionZero + 37000;
                //给电机卸力
                PID_cleardata(&motor_pid.ImageTrans_speed);
                GimbalCtrlHandle.ImageTrans_SpdTarget = 0;
//                motor_data.Gimbal_ImageTrans.speedTarget = 0;
                //转为位置控制
                ImageTrans_SetCtrlMode(CtrlMode_position);
                
//                GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionMid;   
                GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionZero;
                
                GimbalCtrlHandle.AutoHomeImageTrans = AutoHomeStatus_Ready;
                GimbalCtrlHandle.ConflictImage = 1;
            }
        }
        
        switch(GimbalCtrlHandle.ImageTrans_CtrlMode[0])
        {
            case CtrlMode_speed:
            {
                GimbalCtrlHandle.ImageTrans_PidOut = ImageTransCtrl_SpeedCtrl();
                break;
            }
            case CtrlMode_position:
            {
                GimbalCtrlHandle.ImageTrans_PidOut = ImageTransCtrl_PositionCtrl();
                break;
            }
            case CtrlMode_safe:
            {
                GimbalCtrlHandle.ImageTrans_PidOut = 0;
                break;
            }
            default:
            {
                GimbalCtrlHandle.ImageTrans_PidOut = 0;
                break;
            }
        }
        CAN_TX_CAN2_0x1FF(0, 0, 0, GimbalCtrlHandle.ImageTrans_PidOut);
        osDelay(2);
    }
    
    //对图传使用真正的参数
    PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Static_speed_init);
    PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Static_position_init);
}

/**
  * @name   ImageTrans_ReAutoHome
  * @brief  图传的校准
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
void ImageTrans_ReAutoHome(void)
{
    static uint8_t LockCount;
    
    
    if(GimbalCtrlHandle.AutoHomeImageTrans == AutoHomeStatus_Default)
    {
        PID_cleardata(&motor_pid.Sight_speed);
     
        LockCount = 0;
        
        ImageTrans_SetCtrlMode(CtrlMode_speed);
        if(Device_GetState(DeviceID_Motor_ImageTrans) == DeviceState_Online)
        {
            GimbalCtrlHandle.AutoHomeImageTrans = AutoHomeStatus_Phase_1;
        }
    }
    
    if(GimbalCtrlHandle.AutoHomeImageTrans == AutoHomeStatus_Phase_1)
    {
        // 设置校准过程中要使用的PID参数
        motor_pid.ImageTrans_speed.mode     = PID_MODE_POSITION;
        motor_pid.ImageTrans_speed.kp       = 10.0;
        motor_pid.ImageTrans_speed.ki       = 0.009;
        motor_pid.ImageTrans_speed.kd       = 5;
        motor_pid.ImageTrans_speed.iOutMax  = 2000;// 2000
        motor_pid.ImageTrans_speed.outMax   = 10000;// 7000

        // 设置找零过程中的速度
        GimbalCtrlHandle.ImageTrans_SpdTarget = -1800;
        // 设为速度控制模式
        ImageTrans_SetCtrlMode(CtrlMode_speed);
        
        if(ABS(motor_pid.ImageTrans_speed.iOut) >= motor_pid.ImageTrans_speed.iOutMax)
        {
            LockCount++;
        }
        if(LockCount > 100)
        {
          
            // 将当前位置设为图传零点并得出图传的不同位置需要
            motor_data.Gimbal_ImageTrans.turns = 0;
            motor_data.Gimbal_ImageTrans.sumPosition = motor_data.Gimbal_ImageTrans.position;
            GimbalCtrlHandle.ImageTrans_PositionZero = motor_data.Gimbal_ImageTrans.position + 18559;
			GimbalCtrlHandle.ImageTrans_PositionMid  = GimbalCtrlHandle.ImageTrans_PositionZero + 15702;// 1249000;
			GimbalCtrlHandle.ImageTrans_PositionEnd  = GimbalCtrlHandle.ImageTrans_PositionZero + 18400;//18011;
			GimbalCtrlHandle.ImageTrans_PositionEndEnd = GimbalCtrlHandle.ImageTrans_PositionZero + 37000;
            //转为位置控制
            ImageTrans_SetCtrlMode(CtrlMode_position); 
            GimbalCtrlHandle.ImageTrans_EncTarget = GimbalCtrlHandle.ImageTrans_PositionZero;
            
            GimbalCtrlHandle.AutoHomeImageTrans = AutoHomeStatus_Ready;
            GimbalCtrlHandle.ConflictImage = 1;
            GimbalCtrlHandle.ReAutoImage = 0;
            
            //对图传使用真正的参数
            PID_init(&motor_pid.ImageTrans_speed, &PID_ImageTrans_Static_speed_init);
            PID_init(&motor_pid.ImageTrans_position, &PID_ImageTrans_Static_position_init);
        }
    }
}

/**
  * @name   GimbalCtrl_Vision
  * @brief  自瞄模式下的云台控制
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static void GimbalCtrl_Vision(void)
{
	static float Record_Yaw_Position = 0.0;
	static float Record_Pitch_Position = 0.0;
	static float Record_Pitch_Angle = 0.0;
	
	static float Record_Pitch_delta = 0.0;
	static float Record_Yaw_delta = 0.0;
	
	static uint8_t Pitch_count = 0;
	static float Max_Pitch = 0.0;
	static uint8_t Max_Flag = 0;
	static uint16_t Pitch_Num = 0;
	static uint8_t Count = 0;
	static uint8_t Count_lob = 0;
	static uint8_t Pitch_Out_Record = 0;

	
	if(GimbalCtrlHandle.Yaw_AngTarget_Agree == 1 && ABS(icmData.yaw - GimbalCtrlHandle.Yaw_AngTarget) < 0.03 && ABS(icmData.pitch_mahony - GimbalCtrlHandle.Pitch_AngTarget) <= 0.3 || GimbalCtrlHandle.Yaw_AngTarget_Stop == 1)
	{
		if(GimbalCtrlHandle.Yaw_AngTarget_Stop == 0)
		{
			Count_lob ++;
		}
		if(Count_lob >= 5)
		{
			GimbalCtrlHandle.Yaw_AngTarget_Stop = 1;
			Count_lob = 0;
		}
		
		if(GimbalCtrlHandle.Yaw_AngTarget_Stop == 1)
		{
			
			// 设置Yaw控制模式为位置控制
			Yaw_SetCtrlMode(CtrlMode_position);
			// 切换到位置控制模式进行精细调整
			//Yaw
			if (GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])  // 控制模式刚切换
			{
				// 记录当前位置为目标位置
				GimbalCtrlHandle.Yaw_EncTarget = motor_data.Gimbal_Yaw.sumPosition;
				Record_Yaw_Position = motor_data.Gimbal_Yaw.sumPosition;
			}
			else if(GimbalCtrlHandle.Yaw_Out_Record == 1)
			{
				// 维持记录的位置目标
				GimbalCtrlHandle.Yaw_EncTarget = Record_Yaw_Position + Record_Yaw_delta;
			}
			//Pitch
			if (GimbalCtrlHandle.Pitch_CtrlMode[0] == CtrlMode_safe && GimbalCtrlHandle.Pitch_CtrlMode[1] == CtrlMode_angle)  // 控制模式刚切换
			{
				// 记录当前位置为目标位置
				GimbalCtrlHandle.Pitch_EncTarget = motor_data.Gimbal_Pitch.sumPosition + Record_Pitch_delta;
				Record_Pitch_Position = motor_data.Gimbal_Pitch.sumPosition;
			}	
			//锁住后细调
			if (Key_GetRealState_KeyID(Key_W) == KeyState_Pressed)
			{
				Record_Pitch_delta -= 10;
				if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
				{
					Record_Pitch_delta -= 100;
				}
				GimbalCtrlHandle.Pitch_EncTarget = Record_Pitch_Position + Record_Pitch_delta;
				Pitch_Out_Record = 1;
			}
			if (Key_GetRealState_KeyID(Key_S) == KeyState_Pressed)
			{
				Record_Pitch_delta += 10;
				if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
				{
					Record_Pitch_delta += 100;
				}
				GimbalCtrlHandle.Pitch_EncTarget = Record_Pitch_Position + Record_Pitch_delta;
				Pitch_Out_Record = 1;
			}
			if (Key_GetRealState_KeyID(Key_A) == KeyState_Pressed)
			{
				Record_Yaw_delta += 0.1;
				if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
				{
					Record_Yaw_delta += 1;
				}
			}
			if (Key_GetRealState_KeyID(Key_D) == KeyState_Pressed)
			{
				Record_Yaw_delta -= 0.1;
				if(Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
				{
					Record_Yaw_delta -= 1;
				}
			}
			//
			if(Key_GetRealState_KeyID(Key_X) == KeyState_Pressed && Key_GetRealState_KeyID(Key_Shift) == KeyState_Pressed)
			{
				Record_Pitch_delta = 0;
				Record_Yaw_delta = 0;
			}
			else if(Key_GetRealState_KeyID(Key_X) == KeyState_Pressed)
			{
				Pitch_Out_Record = 1;
				GimbalCtrlHandle.Yaw_Out_Record = 1;
			}
			if(Pitch_Out_Record == 1)
			{
				Pitch_SetCtrlMode(CtrlMode_position);
				if(ABS(GimbalCtrlHandle.Pitch_EncTarget - motor_data.Gimbal_Pitch.sumPosition) <= 100)
				{
					Pitch_Out_Record = 0;
				}
			}
			//机械锁pitch
			if(Pitch_Out_Record == 0)
			{
				Pitch_SetCtrlMode(CtrlMode_safe);
			}
		}
	}
	else
	{
	
		// 计较当前与历史控制模式，判断是否是模式切换的临界态
		// 若为临界态则将陀螺仪的当前值值设置为新的期望值
		if (GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1])
		{
			GimbalCtrlHandle.Pitch_AngTarget = icmData.pitch_mahony;
		}
		if (GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
		{
			GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
		}
		
		if (GimbalCtrlHandle.Record_First == 0)
		{
			Record_Yaw_Position = 0;
		}
		
		// Yaw轴PID参数初始化
		if(ABS(motor_pid.Yaw_Angle.err3[0]) < 0.3)
		{
			PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_Vision_big_init);
		}
		else if(ABS(motor_pid.Yaw_Angle.err3[0]) < 1.0)
		{
			PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_Vision_mid_init);
		}
		else
		{
			PID_init(&motor_pid.Yaw_Angle, &PID_Yaw_Angle_Vision_small_init);
		}
		PID_init(&motor_pid.Yaw_Omega, &PID_Yaw_Omega_Vision_init);

//		// Pitch轴PID参数初始化
//		if(VisionData.Distance <= 7.5)
//		{
//			if(ABS(motor_pid.Pitch_Angle.err3[0]) < 0.3)
//			{
//				PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_Vision_near_big_init);
//			}
//			else
//			{
//				PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_Vision_near_small_init);
//			}
//		}
//		else if(ABS(motor_pid.Pitch_Angle.err3[0]) < 1.0)
//		{
//				PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_Vision_big_init);
//		}
//		else
//		{
//				PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_Vision_small_init);
//		}
//		PID_init(&motor_pid.Pitch_Omega, &PID_Pitch_Omega_Vision_init);
//		
			
		
		// 自瞄基地模式
//		if (hCtrl.VisionMode == VisionMode_Base_LED && (VisionData.IdentifyFlag == 1 || GimbalCtrlHandle.Record_First == 1))
//		{
//			if (GimbalCtrlHandle.Record_First == 1)
//			{
//				// 设置Yaw控制模式
//				Yaw_SetCtrlMode(CtrlMode_position);
//				
//				if (GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
//				{
//					GimbalCtrlHandle.Yaw_EncTarget = motor_data.Gimbal_Yaw.sumPosition;
//					Record_Yaw_Position = motor_data.Gimbal_Yaw.sumPosition;
//				}
//				else
//				{
//					GimbalCtrlHandle.Yaw_EncTarget = Record_Yaw_Position;
//				}
//			}
//			else if (ABS(icmData.yaw - VisionData.AngTarget) < 0.03)
//			{
//				// 设置Yaw控制模式
//				Yaw_SetCtrlMode(CtrlMode_angle);
//				
//				GimbalCtrlHandle.Record_First = 1;
//				GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
//			}
//			else
//			{
//				// 设置Yaw控制模式
//				Yaw_SetCtrlMode(CtrlMode_angle);

//				if(GimbalCtrlHandle.Yaw_AngTarget_Agree == 0 && GimbalCtrlHandle.lob_shot == 1)
//				{
//					GimbalCtrlHandle.Yaw_AngTarget_Agree = 1;
//					GimbalCtrlHandle.Yaw_AngTarget = VisionData.ballistic_yaw;           					//icmData.yaw - VisionData.YawErr; 
//				}
//				else if(GimbalCtrlHandle.lob_shot == 0)
//				{
//					GimbalCtrlHandle.Yaw_AngTarget = VisionData.AngTarget;           					//icmData.yaw - VisionData.YawErr; 
//				}
//				
//			}
//			if (GimbalCtrlHandle.Record_First == 1 && GimbalCtrlHandle.Pitch_First == 0)
//			{
//				// 设置Pitch控制模式			
//				Pitch_SetCtrlMode(CtrlMode_angle);
//				
//				Record_Pitch_Angle = VisionData.ballistic_pitch;
//				
//				GimbalCtrlHandle.Pitch_First = 1;
//				GimbalCtrlHandle.Pitch_AngTarget = Record_Pitch_Angle;
//			}
//			else if (GimbalCtrlHandle.Pitch_First == 1)
//			{			
//				GimbalCtrlHandle.Pitch_AngTarget = Record_Pitch_Angle;

//				if(fabs(GimbalCtrlHandle.Pitch_AngTarget - icmData.pitch_mahony) < 1.0)
//				{
//					// 设置Pitch控制模式
//					Pitch_SetCtrlMode(CtrlMode_position);
//					
//					if (icmData.pitch_mahony >= Max_Pitch)
//					{
//						Max_Pitch = icmData.pitch_mahony > Max_Pitch ? icmData.pitch_mahony : Max_Pitch;
//					}
//					else if (icmData.pitch_mahony < Max_Pitch && Max_Flag == 0)
//					{
//						Max_Flag = 1;
//						if ((icmData.pitch_mahony - GimbalCtrlHandle.Pitch_AngTarget) > 0.07)
//						{
//							GimbalCtrlHandle.Pitch_EncTarget = motor_data.Gimbal_Pitch.sumPosition + 10000;
//						}
//						else if ((icmData.pitch_mahony - GimbalCtrlHandle.Pitch_AngTarget) > 0.15)
//						{
//							GimbalCtrlHandle.Pitch_EncTarget = motor_data.Gimbal_Pitch.sumPosition + 20000;
//						}
//					}
//					
//					if (GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1])
//					{
//						GimbalCtrlHandle.Pitch_EncTarget = motor_data.Gimbal_Pitch.sumPosition;
//					}
//					
//					if ((GimbalCtrlHandle.Pitch_AngTarget - icmData.pitch_mahony) > 0.1)
//					{
//						GimbalCtrlHandle.Pitch_EncTarget -= 30;
//					}
//					else if ((GimbalCtrlHandle.Pitch_AngTarget - icmData.pitch_mahony) < -0.1)
//					{
//						GimbalCtrlHandle.Pitch_End = 0;
//						GimbalCtrlHandle.Pitch_EncTarget += 30;
//					}
//					else
//					{
//						Pitch_Num++;
//					}
//					
//					if (Pitch_Num > 200)
//					{
//						Pitch_Num = 0;
//						GimbalCtrlHandle.Pitch_End = 1;
//					}
//				}
//				else
//				{
//					// 设置Pitch控制模式	
//					Pitch_SetCtrlMode(CtrlMode_angle);
//					PID_init(&motor_pid.Pitch_Angle, &PID_Pitch_Angle_Vision_small_init);
//					
//					Max_Flag = 0; 
//					Max_Pitch = 0;
//				}
//				
//			}
//			else
//			{
//				// 设置Pitch控制模式			
//				Pitch_SetCtrlMode(CtrlMode_angle);
//				GimbalCtrlHandle.Pitch_AngTarget = icmData.pitch_mahony;
//			}
//			
//			GimbalCtrlHandle.Pitch_AngTarget = PitchTargetLimit();
//		}
		// 自瞄基地模式					// 自瞄前哨站 自瞄前哨站微调
//		if (hCtrl.VisionMode != VisionMode_Tower || (hCtrl.VisionMode == VisionMode_Tower && hCtrl.SnipeSwitch != SnipeSwitch_ON_Vision))   // 数据有效
//		{
			// 设置控制模式
			Yaw_SetCtrlMode(CtrlMode_angle);
			Pitch_SetCtrlMode(CtrlMode_angle);
			
			GimbalCtrlHandle.Pitch_First = 0;
			GimbalCtrlHandle.Record_First = 0;
			GimbalCtrlHandle.Pitch_End = 0;

			// Pitch轴控制
			if(GimbalCtrlHandle.Yaw_AngTarget_Agree == 0 && GimbalCtrlHandle.lob_shot == 1)
			{
				GimbalCtrlHandle.Pitch_AngTarget = VisionData.ballistic_pitch;											//icmData.pitch_mahony + VisionData.PitchErr;
			}
			else if(GimbalCtrlHandle.lob_shot == 0)
			{
				GimbalCtrlHandle.Pitch_AngTarget = VisionData.PitchTarget;											//icmData.pitch_mahony + VisionData.PitchErr;
			}
			
			GimbalCtrlHandle.Pitch_AngTarget = PitchTargetLimit();
		
			// Yaw轴控制
			if(GimbalCtrlHandle.Yaw_AngTarget_Agree == 0 && GimbalCtrlHandle.lob_shot == 1)
			{
				GimbalCtrlHandle.Yaw_AngTarget_Agree = 1;
				GimbalCtrlHandle.Yaw_AngTarget = VisionData.ballistic_yaw;           					//icmData.yaw - VisionData.YawErr; 
			}
			else if(GimbalCtrlHandle.lob_shot == 0)
			{
				GimbalCtrlHandle.Yaw_AngTarget = VisionData.AngTarget;           					//icmData.yaw - VisionData.YawErr; 
			}
//		}
//		else
//		{
//			// 设置控制模式
//			Pitch_SetCtrlMode(CtrlMode_angle);
//			Yaw_SetCtrlMode(CtrlMode_angle);
//			
//			GimbalCtrlHandle.Pitch_First = 0;
//			GimbalCtrlHandle.Record_First = 0;
//			GimbalCtrlHandle.Pitch_End = 0;
//				
//			// 计较当前与历史控制模式，判断是否是模式切换的临界态
//			// 若为临界态则将陀螺仪的当前值值设置为新的期望值
//			if(GimbalCtrlHandle.Pitch_CtrlMode[0] != GimbalCtrlHandle.Pitch_CtrlMode[1])
//			{
//					GimbalCtrlHandle.Pitch_AngTarget = icmData.pitch_mahony;
//			}
//			if(GimbalCtrlHandle.Yaw_CtrlMode[0] != GimbalCtrlHandle.Yaw_CtrlMode[1])
//			{
//					GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw;
//			}
//			
//			if(0x04 == (hCtrl.Gimbal_ChangeDir & 0x04))//0100
//			{
//					hCtrl.Gimbal_ChangeDir &= ~0x04;//清除0100
//					
//					GimbalCtrlHandle.Yaw_AngTarget = icmData.yaw + 180; // 加减速等动作可能会导致yaw积分多一点
//			}
//			else if(0x01 == (hCtrl.Gimbal_ChangeDir & 0x01))//0001
//			{
//					if(ABS(GimbalCtrlHandle.Yaw_AngTarget - icmData.yaw) < 5.0)
//					{
//							hCtrl.Gimbal_ChangeDir = 0;
//					}
//			}
//			
//			// Pitch轴控制
//			GimbalCtrlHandle.Pitch_AngTarget += (rc_ctrl.mouse.y * 0.25 + rc_ctrl.mouse.y_last * 0.75) * 0.0010;
//			
//			// Yaw轴控制
//			GimbalCtrlHandle.Yaw_AngTarget   -= (rc_ctrl.mouse.x * 0.25 + rc_ctrl.mouse.x_last * 0.75) * 0.0016;
//								 
//			// 根据编码器值计算当前情况下的欧拉角范围
//			GimbalCtrlHandle.Pitch_AngTarget = PitchTargetLimit();
//		}
		// 自瞄狙击→手动狙击
		if (ABS(GimbalCtrlHandle.Pitch_AngTarget - icmData.pitch_mahony) < 0.1 
			&& GimbalCtrlHandle.Pitch_End == 1 
			&& GimbalCtrlHandle.Record_First == 1 
			&& GimbalCtrlHandle.Pitch_First == 1 
			&& ABS(GimbalCtrlHandle.Yaw_AngTarget - icmData.yaw) < 0.1 
			&& hCtrl.SnipeSwitch == SnipeSwitch_ON_Vision)
		{
			hCtrl.SnipeSwitch = SnipeSwitch_ON_Vision_OK;
		}
		
		
		// 自瞄前哨站期望在0.3°以内，Pitch轴不输出
		// 自瞄绿灯基地 期望在0.1°内 Pitch轴不输出
		if ((ABS(motor_pid.Pitch_Angle.err3[0]) < 0.3 && (hCtrl.VisionMode == VisionMode_Tower || hCtrl.VisionMode == VisionMode_Base_Armor))
			|| (ABS( GimbalCtrlHandle.Pitch_AngTarget - icmData.pitch_mahony) < 0.1 && hCtrl.VisionMode == VisionMode_Base_LED))
		{
			GimbalCtrlHandle.Record_Pitch_No_Output = 1;
		}
		else
		{
			GimbalCtrlHandle.Record_Pitch_No_Output = 0;
		}
	}
}
