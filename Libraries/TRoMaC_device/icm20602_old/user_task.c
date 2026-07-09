/**
  ****************************TRoMaC 2021 Victory!****************************
  * @file       user_task.c/h
  * @brief      获取姿态角
  * @note       
  * @history
  *
  *业精于勤荒于嬉, 行成于思毁于随
  ==============================================================================
  ****************************TRoMaC 2021 Victory!****************************
  */

#include "User_Task.h"
#include "icm20602.h"

float gfAngleSpeed_I[3] = {0};
float gfAngle[3] = {0};

float complementary_filter(float Fusion_Acc,float Fusion_Gyro,float *gfAngle,float *gfAngleSpeed_I);


void MPU_Filter_Update(float gx,float gy,float gz,float ax,float ay,float az)
{
	static char Angle_Fusion_Start = 0;
	
	if(Angle_Fusion_Start == 0)
	{
		gfAngle[0] = ax;
		
		gfAngle[1] = ay;
		
		gfAngle[2] = az;
		
		Angle_Fusion_Start = 1;
	} 
	
	icmData.pitch = complementary_filter(ax,gy,&gfAngle[1],&gfAngleSpeed_I[1]); //Yaw
	
	icmData.roll  = complementary_filter(ax,gy,&gfAngle[0],&gfAngleSpeed_I[0]); //Pitch
		
}



/**
  * @brief :互补滤波
  * @note  :void
  * @param :AngleFusionGyro
  *			AngleFusionAcc
  *			两者为互补滤波参数，理论应相加等于1，但实际可以小于1
  * @date  :2021/1/13
  * @design:XYX
  **/
float complementary_filter(float Fusion_Acc,float Fusion_Gyro,float *gfAngle,float *gfAngleSpeed_I)
{
	float lfDeltaValue = 0;
	float AngleFusionAngleAcc = 0;
	float AngleFusionAngleSpeed = 0;
	AngleFusionAngleAcc = (Fusion_Acc - 128) * 180.0 / ((16384) - (-16384));
	//2300
	AngleFusionAngleSpeed = Fusion_Gyro * AngleFusionGyro;

	lfDeltaValue = (AngleFusionAngleAcc - *gfAngle) * AngleFusionAcc;
	
	*gfAngleSpeed_I -= (-AngleFusionAngleSpeed - lfDeltaValue) * 0.02;

	*gfAngle = *gfAngleSpeed_I;
         
	return (*gfAngle);
	
}


