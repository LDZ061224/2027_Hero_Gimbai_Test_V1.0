#ifndef __Vision_h
#define __Vision_h

#include "headfiles.h"


#define VISION_FRAME_LENGTH_RX      (sizeof(VisionFrameRX_structTypedef))
// NUC 同一根线发两种长度: 35B 控制 + 300B 视频. buffer 必须容纳最大值
#define VISION_VIDEO_CHUNK_LENGTH   (300)
#define VISION_BUFFER_LENGTH_RX     (320)
#define VISION_FRAME_LENGTH_TX      (sizeof(VisionFrameTX_structTypedef))
#define VISION_BUFFER_LENGTH_TX     (VISION_FRAME_LENGTH_TX)




typedef enum
{
    VisionMode_None         = 0,    // ��
    VisionMode_AutoAim      = 1,    // ����ģʽ
    VisionMode_NormalBuff   = 2,    // С��ģʽ
    VisionMode_HugeBuff     = 3,    // ���ģʽ
    VisionMode_Spin         = 4,    // ��С����ģʽ我  
    VisionMode_Tower        = 5,    // ǰ��սģʽ 
	VisionMode_Base_LED		= 6,	// �����̵�ģʽ	
	VisionMode_Base_Armor	= 7,	// ����װ�װ�ģʽ
}VisionMode_enum;

/* ==== ��̨����֡�ṹ��&������ ==== */
typedef struct __packed
{   
    float       Pitch;              // ��̨Pitch��
    float       Yaw;                // ��̨Yaw��
    uint8_t     RobotID;            // ������ID
    uint8_t     VisionMode;         // �Ӿ�ģʽ
    uint8_t     Exposure;           // Ԥ�������ع��һ���ֽ�
//	float		bullet_speed;		// ʵʩ����
    float       TimeStamp;          // 
//	float  		pitchVel;  
//    float		YawVel;
//    float		PitchAcc;   
//    float		YawAcc;  
//	float       HeroToBase;			// Ӣ�۾�����صľ���
//	uint8_t     HighLand_Flag:1;                  // ���黹�Ǽ���
//	uint8_t     Radar_Identify_Flag:1;                 // ���յ���ͷ����
//	uint8_t		Choose:1;
}VisionFrameTX_structTypedef;   

typedef union
{
    VisionFrameTX_structTypedef     VisionFrameTX;
    uint8_t                         u8arr[sizeof(VisionFrameTX_structTypedef)];
}VisionFrameTX_unionTypeDef;

/* ==== ��̨����֡�ṹ��&������ ==== */
typedef struct __packed
{   
    float       PitchTarget;            // �������ϵPitch��ƫ��																PitchErr;               // �������ϵPitch��ƫ��
    float       AngTarget;				// �������ϵYaw������					YawErr;                 // �������ϵYaw��ƫ��
    float       Distance;               // �������ϵDistance
    uint8_t     FireFlag:1;             // �����־
    uint8_t     IdentifyFlag:1;         // ʶ��״̬
	float  		pitchVel;  
    float		YawVel;
    float		PitchAcc;   
    float		YawAcc;  
	uint8_t     light_indentify;
	float       picture_delta_x;
	float       picture_delta_y ;
	float       ballistic_pitch;
	float       ballistic_yaw;
}VisionFrameRX_structTypedef;   


typedef union
{
    VisionFrameRX_structTypedef     VisionFrameRX;
    uint8_t                         u8arr[sizeof(VisionFrameRX_structTypedef)];
}VisionFrameRX_unionTypeDef;





//typedef struct __packed
//{
//    float           PitchErr;      // ����ƫ��
//    float           YawErr;        // ��תƫ��
//    float           Distance;   // ����
//}VisionData_TypeDef;

typedef struct
{
	uint8_t* Start_ADDR;
    uint8_t* End_ADDR;	
}VisionData_ADDR;

typedef union
{
	float f;
	unsigned char c[4];
} float2uchar;

extern VisionFrameRX_structTypedef  VisionData;
extern VisionFrameTX_unionTypeDef TXFrame;
//uint16_t vision_pause_flag;
void Vision_Init(void);
void Vision_Upload(void);
void Vision_Clear(void);
void VisionRx_callback(void);

#endif /* __Vision_h */

