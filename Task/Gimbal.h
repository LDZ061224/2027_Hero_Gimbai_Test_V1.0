#ifndef __Gimbal_h
#define __Gimbal_h

#include "headfiles.h"
#include "math.h"
#include "stdint.h"

#define YAW_FORWARD_CODER 	     1807  //1927

// 限幅
#define Pitch_AngLimit_Up        38.0 //  51.0
#define Pitch_AngLimit_Down     -6.0 // -20.0

typedef struct
{
	int16_t     vx;     // 底盘x轴分速度
	int16_t     vy;     // 底盘y轴分速度
	int16_t     w;      // 底盘自旋角速度
	uint8_t     rc_stop; 
	
}Chassis_Move;

extern Chassis_Move chassis_move;

typedef enum
{
    ImageTransState_Start      = 0,
    ImageTransState_Mid        = 1,
    ImageTransState_End        = 2,
    ImageTransState_EndEnd     = 3
}ImageTransState_enum;

typedef struct
{
    uint8_t AutoHomePitch;              // 云台Pitch轴校准标志
    uint8_t AutoHomeYaw;                // 云台Yaw轴校准标志
    uint8_t AutoHomeImageTrans;         // 图传
    
    uint8_t Pitch_CtrlMode[2];          // Pitch控制方式    [0]当前   [1]上一次
    uint8_t Yaw_CtrlMode[2];            // Yaw控制方式      [0]当前   [1]上一次
    uint8_t ImageTrans_CtrlMode[2];     // 图传Pitch电机控制方式    [0]当前   [1]上一次
    
    float   Pitch_OmeTarget;            // Pitch轴期望角速度
    float   Yaw_OmeTarget;              // Yaw轴期望角速度
    
    float   Pitch_AngTarget;            // Pitch轴期望角度
    float   Yaw_AngTarget;              // Yaw轴期望角度
	float   Radar_Pitch_AngTarget;		// 雷达Pitch轴期望角度

    float   Pitch_SpdTarget;            // Pitch轴期望编码器值
    float   Yaw_SpdTarget;              // Yaw轴期望编码器值
    float   ImageTrans_SpdTarget;       // 图传Pitch轴电机速度期望
    
    float   Pitch_EncTarget;            // Pitch轴期望编码器值
    float   Yaw_EncTarget;              // Yaw轴期望编码器值
    float   ImageTrans_EncTarget;       // 图传Pitch轴电机位置期望
	
	float   Pitch_EncTarget_Zero;            // Pitch轴期望编码器值
	float   Pitch_EncTarget_Zero_Ang;            // Pitch轴期望编码器值
    
    float   PitchPidOut;                // Pitch轴输出
    float   YawPidOut;                  // Yaw轴输出
    float   ImageTrans_PidOut;          // 图传Pitch轴电机输出值
    
    double   PitchAngPerEnc;            // Pitch轴电机每个编码器值对应的角度
    double   YawAngPerEnc;              // Yaw轴电机每个编码器值对应的角度
    
    uint8_t ImageTrans_State;           //图传状态
    
    int32_t Pitch_EncLimit_Up;          // Pitch轴编码器限幅_上限
    int32_t Pitch_EncLimit_Down;        // Pitch轴编码器限幅_下限
    
    int32_t ImageTrans_PositionZero;    // 图传Pitch轴电机行程零点
    int32_t ImageTrans_PositionMid;     // 图传Pitch轴电机行程中点
    int32_t ImageTrans_PositionEnd;     // 图传Pitch轴电机行程终点
    int32_t ImageTrans_PositionEndEnd;  // 图传Pitch轴电机行程终点
    
    uint8_t power_management_gimbal_output;     // 云台电管
    uint8_t power_management_gimbal_output_last;// 云台电管历史值
    uint8_t ReAutoImage;                         // 重校准标志位
    uint8_t ConflictImage;                       // 校准冲突处理
	
	uint8_t Pitch_No_OutPut;			// pitch轴不给输出
    
    struct 
    {
        int32_t AttentionTimeout;       // 关注超时
        uint8_t mode[2];                // 模式
    }AutoPatrol;

	uint8_t Record_First;				// 绿灯自瞄第一次标志位
	uint8_t Record_Pitch_No_Output;		// 进微调Pitch自动使能标志
	uint8_t Pitch_First;
	uint8_t Pitch_End;
	
	uint8_t DM_ctrl_Yaw;				// Yaw轴控制模式
	uint8_t DM_ctrl_Image;				// 图传控制模式

	uint8_t Yaw_AngTarget_Agree;     //允许读取yaw预期
	uint8_t Yaw_AngTarget_Stop;
	uint8_t lob_shot;					//吊射标志位
	uint8_t Yaw_Out_Record;			//Yaw自锁开启
	uint8_t Fine_Tune;				//微调模式开关
}GimbalCtrlHandle_TypeDef;


/* =========== 全局变量声明 ========== */
extern GimbalCtrlHandle_TypeDef GimbalCtrlHandle;

/* =========== 函数声明 ============== */
#define Pitch_SetCtrlMode(mode)     {   \
                                        GimbalCtrlHandle.Pitch_CtrlMode[1] = GimbalCtrlHandle.Pitch_CtrlMode[0];  \
                                        GimbalCtrlHandle.Pitch_CtrlMode[0] = mode;   \
                                    }  

#define Yaw_SetCtrlMode(mode)       {   \
                                        GimbalCtrlHandle.Yaw_CtrlMode[1] = GimbalCtrlHandle.Yaw_CtrlMode[0];  \
                                        GimbalCtrlHandle.Yaw_CtrlMode[0] = mode;   \
                                    }  

#define ImageTrans_SetCtrlMode(mode)    {   \
                                            GimbalCtrlHandle.ImageTrans_CtrlMode[1] = GimbalCtrlHandle.ImageTrans_CtrlMode[0];  \
                                            GimbalCtrlHandle.ImageTrans_CtrlMode[0] = mode;   \
                                        }  

void GimbalCtrlHandleInit(GimbalCtrlHandle_TypeDef *hGC);
void Gimbal_AutoHome(void);
void GimbalCtrl(void);
float YawCtrl_SpeedCtrl(void);


void ImageTrans_Ctrl(void);
void ImageTrans_AutoHome(void);
void ImageTrans_ReAutoHome(void);
                                        
#endif

