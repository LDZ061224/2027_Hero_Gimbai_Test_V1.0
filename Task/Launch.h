/*************************************************
Copyright (C), 2016-2023, TYUT JBD TRoMaC
File name:  Launch.h
Author:     Li_Jiang
Version:    v0.0     
Date:       2023��3��22��
Description:    GimbalTask �ڵ��õ��йط���Ĳ���
Others:     
Function List:
History:
<author>    <time>          <version>      <desc>
Li_Jiang    2023��3��22��   v0.0           ��������غ�����GimbalTask �ļ����Ƴ�
**************************************************/
#ifndef __Launch_h
#define __Launch_h

#include "headfiles.h"

/* =========== �궨�� ================ */
    

//// 10m
//#define Launch_Fric_Left_Level1      3000
//#define Launch_Fric_Right_Level1    -3000

// 16m
//#define Launch_Fric_Speed_16_Left           3500//3950 3700 3350
//#define Launch_Fric_Speed_16_Right         -3500//3950 3700 3350
//#define Launch_Fric_Speed_16_Up            -2100//2500 2100 1700
//#define Launch_Fric_Speed_16_Down           2100//2500 2100 1700


// �˵�
#define Launch_Fric_Speed_Empty_Left       -2000
#define Launch_Fric_Speed_Empty_Right      2000
#define Launch_Fric_Speed_Empty_Up         -2000
#define Launch_Fric_Speed_Empty_Down        2000


#define Launch_Fric_Left_Level2_Mid       1800//2150       2400          ��
#define Launch_Fric_Right_Level2_Mid     -2500//-2550       -1800        ��

#define Launch_Fric_Left_Level2_Mid_F      -4500//3700               ��
#define Launch_Fric_Right_Level2_Mid_F     4000 //��

#define Launch_Fric_Left_Level2_High      4550
#define Launch_Fric_Right_Level2_High    -4554

// �˵�
//#define Launch_Fric_Left_Empty       1000
//#define Launch_Fric_Right_Empty     -1000

//��׼������
#define Sight_Speed_Back             800
#define Sight_UP                     htim9.Instance->CCR1 = 924
#define Sight_DOWN                   htim9.Instance->CCR1 = 350
#define Sight_OFF                    htim9.Instance->CCR1 = 0

typedef enum
{
    AutoHomeStatus_Default          = 0,      //0x00
    AutoHomeStatus_Phase_1          ,
    AutoHomeStatus_Phase_2          ,
    AutoHomeStatus_Phase_3          ,
    
    AutoHomeStatus_WaitForReDone    = 0x20,   //0x20			// ��У׼
    AutoHomeStatus_Re_Phase_1       ,         
    AutoHomeStatus_Re_Phase_2       ,         
    AutoHomeStatus_Re_Phase_3       ,             
    
    AutoHomeStatus_ReAfterLaunch    = 0x30,   //0x20 + 0x10
    
    AutoHomeStatus_Re               = 0x40,   //0x40
    
    AutoHomeStatus_TimeOut          = 0xDD,   //0x80 + 0x40 + 0x10 + 0x0D
    
    AutoHomeStatus_Err0             = 0xE0,     // �ڹ��н����ŵ���
    AutoHomeStatus_Err1             ,           // �ڹ��н���һ�ŵ���
    AutoHomeStatus_Err1_Phase_1     ,           // �ڹܽ���һ�ŵ���Ĵ����׶�1
    AutoHomeStatus_Err1_Phase_2     ,           // �ڹܽ���һ�ŵ���Ĵ����׶�2
    
    
    AutoHomeStatus_Ready            = 0xFF,
}AutoHomeStatus_enum;

typedef enum
{
    CtrlMode_safe   = 0,        // ����ģʽ-��ȫ      ����ر����
    CtrlMode_speed,             // ����ģʽ-�ٶ�      ���ٶȻ�����
    CtrlMode_position,          // ����ģʽ-λ��      λ���ٶȴ�������
    CtrlMode_omega,             // ����ģʽ-���ٶ�    ���ǶȻ�����
    CtrlMode_angle,             // ����ģʽ-�Ƕ�      �ǶȽ��ٶȴ�������
}CtrlMode_enum;

typedef enum
{
    // ���״̬
    TriggerState_Reset      = 0x00,
    TriggerState_Set        = 0x01,
    
    // �������
    TriggerState_KeepFree   = 0x10,
    TriggerState_KeepDown   = 0x20,
    TriggerState_Free       = 0x30,
    TriggerState_Down       = 0x40,
    
}TriggerState_enum;


typedef enum
{
    ShootStatus_Standby     = 0,        // ����
    ShootStatus_Load,                   // װ��
    ShootStatus_Launch,                 // ����
    ShootStatus_Homeing,                // ��λ
    ShootStatus_Load_Vision,            // ���������װ�װ���Ժ���������
    // ��λ��������Ϊ����״̬
    
    ShootStatus_Stuck       = 0xEE,     // ��ת
}ShootStatus_enum;

typedef enum
{
    // ��������²�����������״̬���л�
    PickStatus_Standby      = 0,        // ����
    PickStatus_Loading      = 1,        // ����װ���ת�У�
    
    // �������
    PickStatus_Timeout      = 2,        // װ�ʱ
    PickStatus_Stuck        = 3,        // ����
    
    PickStatus_Lock         = 4,        // ������ס
}PickStatus_enum;

typedef enum
{
    Low_Speed         = 1,
    Mid_Speed         = 2,
    High_Speed        = 3,
}FricSpeed_enum;

typedef enum
{
    can_choose            = 1,
    cannot_choose         = 0,
}FricSpeedChoose_enum;

typedef enum
{
    SightState_OFF      = 0,
    SightState_ON       = 1,
}SightState_enum;

typedef struct
{
    uint8_t AutoHome_Push;      // �Ƹ�У׼��־
    uint8_t AutoPush_Flag;      // �Ƹ�У׼��־��������
    int32_t LockCount;          // ��������еĶ�ת����  
    int32_t StartPosition;      // �Ƹ˻ص��뵯λ��ʱ����ʼλ��
    int32_t PositionTimeout;    // �Ƹ˻ص��뵯״̬�ĳ�ʱ����ʱ��ر��Ƹ����
    uint8_t AutoHome_Pick;      // ����У׼��־
    uint8_t AutoHome_Sight;     // ��׼��У׼��־
    
    uint8_t Push_CtrlMode[2];   // �Ƹ˿��Ʒ�ʽ   [0]��ǰ   [1]��һ��
    uint8_t Pick_CtrlMode[2];   // ���̿��Ʒ�ʽ   [0]��ǰ   [1]��һ��
    uint8_t Sight_CtrlMode[2];  // ��׼�����Ʒ�ʽ [0]��ǰ   [1]��һ��
    
    uint8_t Push_OnlineCheck;   // �Ƹ˵��������״̬
    int32_t Push_ResetEncChange;// �Ƹ˵���ϵ��ڼ�Ĺ�դ�������仯��  // ��һ�����ͨ���ڼ�⵽���ߵ�ʱ�̰Ѽ�����������ֱ�ӵõ�
    int32_t Push_Position_before;// �Ƹ˵���ϵ�ǰ�ı�����ֵ
    int32_t Push_ResetOffset;   // �Ƹ˵���ϵ�ǰ���ƫ��ֵ������������ı�Push_PositionZero �� Push_PositionEnd
    
    int32_t Push_PositionZero;  // �Ƹ����
    int32_t Pick_PositionZero;  // �������
    int32_t Push_PositionEnd;   // �Ƹ��յ�
    
    int32_t Push_EncoderRaw;    // �Ƹ˹�դԭʼֵ
    int32_t Push_EncoderRawLast;    // �Ƹ˹�դԭʼֵ��ʷֵ
    uint8_t Push_EncoderDir;    // �Ƹ˹�դ����
//    int32_t Push_EncoderTurn;   // �Ƹ˹�դ��Ȧ
    int32_t Push_EncoderSum;    // �Ƹ˹�դ�ܱ�����ֵ
    
    uint8_t PickStatus;         // ����״̬
    uint16_t PickLoadTimeout[2];// ����װ�ʱ   [0]��ʱֵ  [1]��ʱ��װ��ֵ
    uint16_t PickStuckTimeout[2];//���̶�ת��ʱ  [0]��ʱֵ  [1]��ʱ��װ��ֵ
    uint16_t PickLockTimeout[2];// ������ס��ʱ  [0]��ʱֵ  [1]��ʱ��װ��ֵ
    
    
    float   PushPidOut;         // �Ƹ����ֵ
    float   PickPidOut;         // �������ֵ
    float   FricPidOut_Left;    // ��Ħ�������ֵ
    float   FricPidOut_Right;   // ��Ħ�������ֵ
    float   FricPidOut_Up;      // ��Ħ�������ֵ
    float   FricPidOut_Down;    // ��Ħ�������ֵ
			
    float   Sight_PidOut;       // ��׼�����ֵ
		
    float   FricSpeed_Left;    // ��ǰĦ���������ٶ�
    float   FricSpeed_Right;    // ��ǰĦ���������ٶ�
    float   FricSpeed_Up;    // ���Ħ���������ٶ�
    float   FricSpeed_Down;    // �Һ�Ħ���������ٶ�
		
    float   PushSpeed;          // �Ƹ������ٶ�
    float   PushStopPosition;   // �Ƹ�ǰ�Ƶ�ֹͣλ��
    float   Sight_EncTarget;    // ��׼�����λ������
    float   Sight_SpdTarget;    // ��׼������ٶ�����
    
    float   TriggerState[3];    // ���״̬ [0]���״̬[1]�����ǰ��ƽ[2]�����һ�εĵ�ƽ
    uint8_t ShootStatus;        // ����״̬
    
    uint8_t FricSwitch;         // Ħ���ֿ���
    uint8_t FricEnable;         // Ħ����ʹ��
    
    uint8_t FricSpeedLevel;     // Ħ����ת�ٵȼ�
    uint8_t FricLevel;          //
    uint8_t FricSpeedChoose;    // �Ƿ����ѡ��ת��
    uint8_t ReAuto_Sight;       // ����У׼��׼��
	uint8_t FirstAuto_Sight;	// ��һ��У׼��׼��
    
    uint16_t    shooter_id1_42mm_cooling_rate;      // ������ 42mm ǹ��ÿ����ȴֵ
    uint16_t    shooter_id1_42mm_cooling_limit;     // ������ 42mm ǹ����������
    uint16_t    shooter_id1_42mm_speed_limit;       // ������ 42mm ǹ�������ٶ� ��λ m/s
    uint16_t    shooter_heat_42;                    // 42mm ǹ������
    uint16_t    shooter_heat_42_last;               // ��һ�ε�42mm ǹ������
    uint16_t    shooter_heat_42_ahead;              // ��ǰԤ���42mm ǹ������
    uint8_t     shooter_heat_delay_or_not;          // ����ϵͳ������ǰ�Ƿ��ӳ�
    uint16_t    bullet_remaining_num_42mm;          // 42mm ʣ�෢����
    float       bullet_speed;                       // ʵʱ����
    uint8_t     power_management_shooter_output;     // ��̨���
    uint8_t     power_management_shooter_output_last;// ��̨�����ʷֵ
    uint8_t     ReAutoPush;                         // ��У׼��־λ
    uint8_t     ConflictPush;                       // У׼��ͻ����
    
    uint8_t    Load_on;
    
    uint8_t Sight_State;        // ��׼��״̬        0 ̧�� 1 ����
    int32_t Sight_PositionZero; // ��׼���г����
    int32_t Sight_PositionEnd;  // ��׼���г��յ�
//    float   Sight_EncTarget;    // ��׼��λ������
//    float   Sight_SpdTarget;    // ��׼���ٶ�����
//    float   Sight_PidOut;       // ��׼��������ֵ

	uint8_t GimbalPowerON;	 //����ϵͳ
    uint8_t LaunchPowerON;   //����ϵͳ
}LaunchCtrlHandle_TypeDef;



/* =========== ȫ�ֱ������� ========== */
extern LaunchCtrlHandle_TypeDef LaunchCtrlHandle;
extern int16_t ShootLock;
extern float Launch_Fric_Speed_16_Left;
extern float Launch_Fric_Speed_16_Right;
extern float Launch_Fric_Speed_16_Up;  
extern float Launch_Fric_Speed_16_Down;
extern float Launch_Fric_Speed_16_Left2;
extern float Launch_Fric_Speed_16_Right2;
extern float Launch_Fric_Speed_16_Up2;  
extern float Launch_Fric_Speed_16_Down2;
/* =========== �������� ============== */
#define Push_SetCtrlMode(mode)      {   \
                                        LaunchCtrlHandle.Push_CtrlMode[1] = LaunchCtrlHandle.Push_CtrlMode[0];  \
                                        LaunchCtrlHandle.Push_CtrlMode[0] = mode;   \
                                    }   
#define Pick_SetCtrlMode(mode)      {   \
                                        LaunchCtrlHandle.Pick_CtrlMode[1] = LaunchCtrlHandle.Pick_CtrlMode[0];  \
                                        LaunchCtrlHandle.Pick_CtrlMode[0] = mode;   \
                                    }  
   
#define Sight_SetCtrlMode(mode)     {   \
                                        LaunchCtrlHandle.Sight_CtrlMode[1] = LaunchCtrlHandle.Sight_CtrlMode[0];  \
                                        LaunchCtrlHandle.Sight_CtrlMode[0] = mode;   \
                                    }  

void LaunchCtrlHandleInit(LaunchCtrlHandle_TypeDef *hLC);
void Launch_ctrl(void);
void Launch_TestCtrl(void);
void Launch_AutoHome(void);
void Launch_ReAutoHome(void);
uint8_t Launch_Shoot(void);
                                    
void SightCtrl(void);
void Sight_ReAutoHome(void);
                                    
extern float PushCtrl_PositionCtrl(void);
extern float PushCtrl_SpeedCtrl(void);
extern float PickCtrl_PositionCtrl(void);
extern float PickCtrl_SpeedCtrl(void);
extern int plus[3];
extern uint8_t flag;
																		
//static void LaunchCtrlHandleInit(LaunchCtrlHandle_TypeDef *hLC);

//static void Launch_ctrl(void);
//static void Launch_AutoHome(void);

#endif /* __Launch_h */









